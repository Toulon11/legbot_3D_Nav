"""Lazy, local observer geometry independent of robot and completion state."""
import math
import weakref
import time
from collections import OrderedDict
import numpy as np
from scipy.ndimage import distance_transform_edt


def observation_effort(distance, gain):
    """Bound the credit for a large cluster; every visit has a fixed cost."""
    return (1.+distance)/math.sqrt(max(1,min(gain,64)))


class FrontierObservers:
    def __init__(self, index):
        self._index = weakref.ref(index)
        self.cache = {}
        self.dependencies = {}
        self.built = 0
        self.invalidated = 0
        self.last_unreachable = 0
        self.searches=OrderedDict()
        self.pending=False
        self.geometry_ms=self.visibility_ms=0.
        self.phase_ms={}
        self.unknown_blockers=[]

    def drop(self, key):
        entry = self.cache.pop(key, None)
        if entry is None:
            return
        for dependency in entry['dependencies']:
            users = self.dependencies[dependency]
            users.remove(key)
            if not users:
                del self.dependencies[dependency]
        self.invalidated += 1
        for search in list(self.searches):
            if key in self.searches[search]['groups']:
                del self.searches[search]

    def discard_search(self, members):
        for signature in tuple(self.searches):
            if signature[0]==members:
                del self.searches[signature]

    def prune(self):
        fragments = self._index().components.fragments
        for key in list(self.cache):
            if key[0] not in fragments:
                self.drop(key)

    def invalidate_frontiers(self, changed):
        index = self._index()
        for key in changed:
            fid = index.components.node_fragment.get(key)
            if fid is not None:
                self.drop((fid, key[0]))

    def invalidate_surfaces(self, changed):
        """Only cached candidates on the changed cut and within source radius."""
        index = self._index()
        s = index.map.settings
        b = s.block_size
        touched = {}
        for k, x, y, h in changed:
            for key in self.dependencies.get((k, x // b, y // b), ()):
                touched.setdefault(key, []).append((x, y, h))
        for key, cells in touched.items():
            entry = self.cache[key]
            values = np.asarray(cells)
            lo, hi = entry['bounds']
            distance = np.linalg.norm(np.maximum(np.maximum(lo-values[:, :2], values[:, :2]-hi), 0), axis=1)
            clearance=max(s.robot_radius+s.safety_margin,s.ground_lidar_min_range)+.15
            if ((distance <= (index.radius+clearance)/s.resolution + 1e-6) &
                (values[:, 2] >= entry['heights'][0]-s.step_max-1e-5) &
                (values[:, 2] <= entry['heights'][1]+s.step_max+1e-5)).any():
                self.drop(key)

    @staticmethod
    def distances(points, seeds, step):
        nearest = np.full(len(points), np.inf)
        for offset in range(0, len(seeds), 64):
            group = seeds[offset:offset+64]
            d = np.linalg.norm(points[:, None, :2]-group[None, :, :2], axis=2)
            d[abs(points[:, None, 2]-group[None, :, 2]) > step+1e-5] = np.inf
            nearest = np.minimum(nearest, d.min(axis=1))
        return nearest

    def candidates(self, fid, k, members):
        index = self._index()
        m = index.map
        s = m.settings
        b = s.block_size
        key = fid, k
        if key not in self.cache:
            sources = sorted(n for n in index.components.fragments[fid] if n[0] == k)
            data = np.asarray([(n[1], n[2], index.nodes[n].height) for n in sources])
            lo, hi = data[:, :2].min(0), data[:, :2].max(0)
            seeds = data.copy()
            seeds[:, :2] = seeds[:, :2]*s.resolution+[s.origin_x, s.origin_y]
            half = index.radius / s.resolution
            low = np.floor((lo-half)/b).astype(int)
            high = np.floor((hi+half)/b).astype(int)
            dependencies = set()
            choices = []
            clearance_radius=max(s.robot_radius+s.safety_margin,s.ground_lidar_min_range)+.15
            halo=math.ceil(clearance_radius/s.resolution)+1
            from .map_costs import gather
            lower=data[:,2].min()-s.step_max-1e-5
            upper=data[:,2].max()+s.step_max+1e-5
            # Absent owner addresses are dependencies too: a newly confirmed
            # station in this G band must reopen the cache.
            for alias in range(math.floor((lower-s.origin_z)/s.slice_dh),
                               math.floor((upper-s.origin_z)/s.slice_dh)+3):
                dependencies.update((alias,bx,by) for bx in range(low[0]-1,high[0]+2)
                                    for by in range(low[1]-1,high[1]+2))
            masks=m.support_blocks(low*b,(high+1)*b-1,lower,upper)
            for dependency,selected in sorted(masks.items()):
                layer,bx,by=dependency
                dependencies.add(dependency)
                block=m.blocks[dependency]
                valid=m.traversable_block(dependency,block)&selected
                ii,jj=np.nonzero(valid)
                if not len(ii):continue
                points=np.column_stack(((bx*b+ii)*s.resolution+s.origin_x,
                    (by*b+jj)*s.resolution+s.origin_y,block['G'][ii,jj]))
                costs=block['inflated_terrain_cost'][ii,jj]
                known=(gather(m,dependency,halo,'measured',False)&
                    ~gather(m,dependency,halo,'unknown',True)&
                    ~gather(m,dependency,halo,'solid',True))
                clearance=distance_transform_edt(known)[halo:halo+b,halo:halo+b]*s.resolution
                margins=clearance[ii,jj]
                for dx in (-1,0,1):
                    for dy in (-1,0,1):
                        dependencies.update((alias,bx+dx,by+dy) for alias in (layer-1,layer,layer+1))
                for offset in range(0,len(points),256):
                    batch=points[offset:offset+256]
                    nearest=self.distances(batch,seeds,s.step_max)
                    keep=nearest<=index.radius+1e-8
                    if keep.any():
                        choices.append(np.column_stack((batch[keep],nearest[keep],
                            costs[offset:offset+256][keep],margins[offset:offset+256][keep],
                            np.full(int(keep.sum()),layer))))
            values=np.vstack(choices) if choices else np.empty((0,7))
            if len(values):
                order=np.lexsort((-values[:,5],values[:,4],values[:,2],values[:,1],values[:,0]))
                values=values[order]
                unique=np.r_[True,(values[1:,:3]!=values[:-1,:3]).any(axis=1)]
                values=values[unique]
            layers=values[:,6].astype(int)
            values=values[:,:6].copy()
            cells=np.floor((values[:,:2]-[s.origin_x,s.origin_y])/s.resolution+.5).astype(int)
            cost_rows=[]
            tiles=np.column_stack((layers,cells//b))
            for tile in {tuple(v) for v in tiles}:
                at=np.flatnonzero((tiles==tile).all(axis=1))
                local=cells[at]%b
                cost_rows.append((tile,at,local[:,0],local[:,1]))
            self.cache[key] = dict(values=values, sources=set(sources), dependencies=dependencies,cost_rows=cost_rows,
                                   bounds=(lo, hi), heights=(data[:, 2].min(), data[:, 2].max()))
            for dependency in dependencies:
                self.dependencies.setdefault(dependency, set()).add(key)
            self.built += 1
        entry = self.cache[key]
        values = entry['values']
        # Geometry stays valid across soft cost drift. Read live costs in
        # batches rather than rebuilding distances or retaining stale scores.
        for tile,at,ii,jj in entry['cost_rows']:
            values[at,4]=m.blocks[tile]['inflated_terrain_cost'][ii,jj]
        if members != entry['sources'] and len(values):
            # A 3-D query can clip through a tile. Reuse safe map candidates,
            # but only credit frontiers actually inside that query's window.
            seeds = np.asarray([(s.origin_x+n[1]*s.resolution, s.origin_y+n[2]*s.resolution,
                                 index.nodes[n].height) for n in sorted(members)])
            values = values.copy()
            values[:, 3] = self.distances(values[:, :3], seeds, s.step_max)
            values = values[values[:, 3] <= index.radius+1e-8]
        return values

    def groups(self, members):
        index = self._index()
        groups = {}
        for n in members:
            groups.setdefault((index.components.node_fragment[n], n[0]), set()).add(n)
        return groups

    def reachable_mask(self, xyz, valid, connectivity, component):
        m = self._index().map
        b = m.settings.block_size
        s = m.settings
        cells = np.floor((xyz[:, :2]-[s.origin_x,s.origin_y])/s.resolution+.5).astype(int)
        tiles = cells // b
        reachable = np.zeros(len(xyz), dtype=bool)
        for tile in {tuple(v) for v in tiles[valid]}:
            at = valid & (tiles == tile).all(axis=1)
            local = cells[at] % b
            reachable[at] = connectivity.mask(tile, component)[local[:, 0], local[:, 1]]
        return reachable

    def disconnected(self, members, connectivity, component, floor):
        # Prove separation using the full geometric pose set. The local
        # window, minimum travel and prior viewpoints are scheduling filters.
        has_station = False
        for (fid, k), group in self.groups(members).items():
            xyz = self.candidates(fid, k, group)[:, :3]
            valid = abs(xyz[:, 2]-floor[0]) <= floor[1]
            if valid.any():
                if self.reachable_mask(xyz, valid, connectivity, component).any():
                    return False
                has_station = True
        return has_station

    def station_cells(self, members, floor):
        m=self._index().map
        cells=set()
        for (fid,k),group in self.groups(members).items():
            xyz=self.candidates(fid,k,group)[:,:3]
            cells.update(tuple(m.indices(p)) for p in xyz if abs(p[2]-floor[0])<=floor[1]+1e-7)
        return sorted(cells)

    def _current_stance(self, members, base, completed, floor, physical, admission, rejected, deadline, minimum_gain):
        """Try the actual XY before proposing another movement. Same full
        parking, blind-area, visibility and measured occlusion policy as a
        newly reached station; this does not bypass an unknown footprint.
        """
        index=self._index();s=index.map.settings
        pose=tuple(map(float,base))
        if index.failed_floor_stance(members,pose):return []
        if pose in rejected or abs(pose[2]-floor[0])>floor[1]+1e-7:return []
        if any(len(p)==3 and math.dist(p[:2],pose[:2])<=s.observation_revisit_radius and
               abs(p[2]-pose[2])<=s.step_max for p in completed):return []
        seeds=np.asarray([p for p,_ in physical] if physical is not None else
            sorted({(s.origin_x+k[1]*s.resolution,s.origin_y+k[2]*s.resolution,index.nodes[k].height)
                    for k in members})).reshape(-1,3)
        tolerance=admission[2]
        radius=max(0.,index.radius-tolerance-s.resolution/math.sqrt(2.))
        near=(np.linalg.norm(seeds[:,:2]-pose[:2],axis=1)<=radius)&(abs(seeds[:,2]-pose[2])<=s.step_max)
        if not near.any():return []
        done=[p for p in completed if len(p)<5 or any(k in members for k,_ in index.completed_views.get(p,()))]
        signature=('stationary',frozenset((k,index.nodes[k]) for k in members),frozenset(done),floor,tolerance,minimum_gain)
        search=self.searches.setdefault(signature,dict(groups=set(self.groups(members)),tested=set(),
            visible={},rays={},scores={},pose_rays={}))
        self.searches.move_to_end(signature)
        while len(self.searches)>64:self.searches.popitem(last=False)
        return self._safe_views([pose],{pose:0.},seeds,done,search,admission,rejected,minimum_gain,
            deadline,base,time.monotonic(),lambda p:(False,0.,p),None,False)

    def select(self, members, base=None, minimum_distance=0., completed=(), component=None,
               window=None, deadline=None, continuation=None, floor=None, minimum_gain=1, physical=None,
               connectivity=None, admission=None, rejected=(), ascent_limits=None,
               direction_search=None, direction_deadline=None):
        began=time.monotonic()
        self.pending=False;self.geometry_ms=self.visibility_ms=0.
        self.phase_ms={}
        self.ray_dependencies={}
        self.unknown_blockers=[]
        index = self._index()
        s = index.map.settings
        self.last_views={};self.last_unreachable=0
        if (base is not None and minimum_distance>0 and floor is not None and
                continuation is None and ascent_limits is None and admission is not None):
            # Checking the current stance is useful once, but retrying full
            # footprint/blind-zone tests at every submillimetre odom pose can
            # consume each work slice before the saved station cursor runs.
            probe=True
            if direction_search is not None and direction_search.band_search:
                witness=index.floor_observer_evidence(direction_search)[:2]
                moved=(direction_search.stationary_base is None or
                       math.dist(base[:2],direction_search.stationary_base[:2])>=admission[2])
                probe=moved or direction_search.stationary_probe!=witness
                if probe:
                    direction_search.stationary_probe=witness
                    direction_search.stationary_base=tuple(base)
            current=(self._current_stance(members,base,completed,floor,physical,admission,rejected,deadline,minimum_gain)
                     if probe else [])
            if current:
                self.geometry_ms=1000*(time.monotonic()-began)-self.visibility_ms
                self.geometry_ms=max(0.,self.geometry_ms)
                self.phase_ms['stationary_prepare_ms']=self.geometry_ms
                return current
            self.pending=False
        groups = self.groups(members)
        connectivity = connectivity if connectivity is not None else index.map.connectivity
        choices = {}
        terrain = {}
        band_data = {}
        self.last_views = {}
        unreachable = set()
        for (fid, k), group in sorted(groups.items()):
            if direction_deadline is not None and time.monotonic()>=direction_deadline:
                self.pending=True
                self.geometry_ms=1000*(time.monotonic()-began)
                return []
            data = self.candidates(fid, k, group)
            if not len(data):
                continue
            xyz = data[:, :3]
            valid = np.ones(len(data), dtype=bool)
            if window is not None:
                valid &= ((xyz >= window[0]-1e-8) & (xyz <= window[1]+1e-8)).all(axis=1)
            if floor is not None:
                valid &= abs(xyz[:, 2]-floor[0]) <= floor[1]
            reserve=(admission[2] if admission is not None else .15)+s.resolution/math.sqrt(2.)
            valid &= data[:,3]<=max(0.,index.radius-reserve)+1e-8
            if base is not None:
                valid &= np.linalg.norm(xyz[:, :2]-base[:2], axis=1) >= minimum_distance
                if continuation is not None and ascent_limits is None:
                    valid &= xyz[:,2]>=continuation[1]
                if ascent_limits is not None:
                    max_step,min_rise=ascent_limits
                    # 16 cm constrains native route edges, not total target
                    # rise. A lower observation pose may view an upper frontier.
                    valid &= xyz[:,2]>=base[2]-s.surface_noise_tolerance
            for done in completed:
                if len(done)>3:continue
                valid &= (np.linalg.norm(xyz[:, :2]-done[:2], axis=1) > s.observation_revisit_radius) | \
                         (abs(xyz[:, 2]-done[2]) > s.step_max)
            if component is not None:
                before = valid.copy()
                valid = self.reachable_mask(xyz, valid, connectivity, component)
                unreachable.update(tuple(p) for p in xyz[before & ~valid])
            rank = abs(data[:, 3]-1.5)+.01*data[:, 4]
            if base is not None:
                rank += np.linalg.norm(xyz-base, axis=1)
            for n in np.flatnonzero(valid):
                point = tuple(map(float, xyz[n]))
                if point in rejected:
                    continue
                if direction_search is not None:
                    selected=direction_search.direction_poses
                    if not direction_search.band_search and selected is not None and point not in selected:
                        continue
                    if direction_search.band_search:
                        band_data[point]=data[n].copy()
                    else:
                        margin=min(float(data[n,5]),max(s.robot_radius+s.safety_margin,s.ground_lidar_min_range)+.15)
                        range_reserve=(admission[2] if admission is not None else .15)+s.resolution/math.sqrt(2.)
                        radial=math.sqrt(max(0.,(s.ground_lidar_min_range+range_reserve)**2-
                            (s.observer_reference_height+s.ground_lidar_z)**2))+s.ground_lidar_x
                        score=(float(data[n,3])<radial,-margin,float(data[n,4]))
                        terrain[point]=min(terrain.get(point,(True,math.inf,math.inf)),score)
                choices[point] = min(choices.get(point, math.inf), float(rank[n]))
        def order(p):
            level=ascent_limits is not None and p[2]-base[2]<ascent_limits[1]
            return level,choices[p],p

        if direction_search is not None and direction_search.band_search:
            from .pct_observation_bands import observation_bands
            tolerance=admission[2] if admission is not None else .15
            signature=(frozenset((key,index.nodes[key]) for key in members),frozenset(band_data),s,
                       None if base is None else tuple(np.round(np.asarray(base)/s.resolution).astype(int)))
            if signature!=direction_search.band_signature:
                direction_search.band_refined_poses.clear()
                points,scores,diagnostics=observation_bands(index,members,
                    np.asarray(list(band_data.values())).reshape(-1,6),base,tolerance)
                direction_search.direction_poses=tuple(points)
                direction_search.band_scores=scores
                direction_search.band_diagnostics=diagnostics
                direction_search.band_signature=signature
            ordered=[pose for pose in direction_search.direction_poses
                     if (pose in choices or pose in direction_search.band_refined_poses) and pose not in rejected]
            # The station cost is local center distance, not the old 1.5 m
            # preferred radius or gain/travel mixture. Native routes rank later.
            choices={pose:direction_search.band_scores[pose][1] for pose in ordered}
        elif direction_search is not None and direction_search.direction_poses is None:
            cx,cy=direction_search.direction_center
            sectors={}
            # A direction is spent on an actual parking-qualified stance,
            # not on the first approximate EDT representative of that sector.
            engine=index.observation_model.pose_search
            tolerance=admission[2] if admission is not None else .15
            parking=direction_search.parking_results
            for pose in sorted(choices,key=lambda p:(order(p)[0],terrain[p],order(p))):
                sector=int(pose[0]>=cx)+2*int(pose[1]>=cy)
                if sector in sectors:continue
                if pose not in parking:
                    if deadline is not None and time.monotonic()>=deadline:
                        self.pending=True
                        self.geometry_ms=1000*(time.monotonic()-began)
                        return []
                    body=tuple(np.asarray(pose)+[0.,0.,s.observer_reference_height])
                    check=engine._arrival_area(body,tolerance,None)
                    parking[pose]=check['ready']
                    if not check['ready'] and check.get('unknown_blockers'):
                        self.unknown_blockers=index.map.merge_unknown_blockers(
                            self.unknown_blockers+check['unknown_blockers'],base if base is not None else pose)
                if parking[pose]:sectors[sector]=pose
            ranked=sorted(sectors.values(),key=order)
            if direction_search.pose_limit is not None:
                # Prefer a different direction, then another station in a
                # previously used direction when all quadrants were tried.
                preferred=[pose for pose in direction_search.resume_poses if pose in choices]
                remaining=sorted((p for p in choices if parking.get(p)),key=order)
                ranked=list(dict.fromkeys(preferred+ranked+remaining))[:direction_search.pose_limit]
            direction_search.direction_poses=tuple(ranked)
            choices={pose:choices[pose] for pose in direction_search.direction_poses}
        if direction_search is None or not direction_search.band_search:
            ordered = sorted(choices,key=order)
        failed_stations=index.failed_floor_stations(members)
        if failed_stations:
            ordered=[p for p in ordered if not index.failed_floor_stance(members,p,failed_stations)]
        self.last_unreachable = len(unreachable)
        self.geometry_ms=1000*(time.monotonic()-began)
        if not ordered:
            return []
        visibility_started=time.monotonic()
        seeds=np.asarray([point for point,_ in physical]) if physical is not None else np.asarray(sorted({
            (s.origin_x+n[1]*s.resolution,s.origin_y+n[2]*s.resolution,index.nodes[n].height) for n in members}))
        done=[p for p in completed if len(p)<5 or any(k in members for k,_ in index.completed_views.get(p,()))]
        # Candidate visibility is a property of that pose and target set.
        # Base position, travel limit and connected component only filter/rank
        # poses above; changing them must not discard valid per-pose rays.
        signature=(frozenset(members),frozenset(completed),continuation,floor,minimum_gain,
                   None if admission is None else admission[2],ascent_limits)
        model=index.observation_model
        search=self.searches.setdefault(signature,dict(groups=set(groups),tested=set(),visible={},rays={},
                                                       scores={},pose_rays={}))
        self.searches.move_to_end(signature)
        while len(self.searches)>64:self.searches.popitem(last=False)
        if admission is None:
            engine=model.pose_search
            admission=(engine.observation_poses,engine._arrival_geometry,.15,True)
        if direction_search is not None and direction_search.band_search and s.floor_observer_batch_enabled:
            engine=model.pose_search
            tolerance=admission[2]
            usable=max(0.,index.radius-tolerance-s.resolution/math.sqrt(2.))
            jobs=[]
            pending_jobs=[p for p in ordered if p not in direction_search.band_pass_rejected]
            for pose in pending_jobs[:s.floor_observer_batch_poses]:
                near=(np.linalg.norm(seeds[:,:2]-pose[:2],axis=1)<=usable)&(abs(seeds[:,2]-pose[2])<=s.step_max)
                if near.any():jobs.append((np.asarray(pose)+[0.,0.,s.observer_reference_height],seeds[near]))
            engine.pool_observers(direction_search.cluster,jobs,tolerance,deadline)
            direction_search.batch_prepared_count=max(direction_search.batch_prepared_count,
                sum(engine._observer_field_key(np.asarray(point),targets,tolerance) in engine._observer_fields
                    for point,targets in jobs))
            self.phase_ms['observer_batch_prepare_ms']=engine.observer_batch_stats.get('total_ms',0.)
        result=self._safe_views(ordered,choices,seeds,done,search,admission,rejected,
                                minimum_gain,deadline,base,visibility_started,order,
                                None,
                                floor is not None and continuation is None,direction_search,
                                minimum_distance,window,failed_stations)
        if direction_search is not None and direction_search.band_search and s.floor_observer_batch_enabled:
            model.pose_search.retire_observer_jobs(direction_search.cluster,direction_search.tested_poses)
        return result

    def _safe_views(self, ordered, costs, seeds, done, search, admission, rejected,
                    minimum_gain, deadline, base, began, order, ascent_yaw, prefer_gain,
                    direction_search=None,minimum_distance=0.,candidate_window=None,failed_stations=()):
        index=self._index()
        m,model=index.map,index.observation_model
        find_poses,geometry,tolerance,allow_new=admission
        memo=(search.setdefault('admitted',{}) if direction_search is None
              else direction_search.direction_results)
        views={}
        computed=False
        stopped_at=None
        bands=direction_search is not None and direction_search.band_search
        # Continue a bounded PASS, not the first few failed stances on every
        # frame. Soft map changes can invalidate arrival revisions faster than
        # a whole pass fits in one callback. Prior negative checks are only a
        # scheduling hint: they never admit a pose, and are revisited after
        # this pass. Positive views still require current geometry/ray evidence.
        pass_rejected=direction_search.band_pass_rejected if bands else set()
        pass_rejected.intersection_update(ordered)
        for at,pose in enumerate(ordered):
            if pose in rejected or index.failed_floor_stance((),pose,failed_stations):
                continue
            if bands and pose in pass_rejected:continue
            coarse=search['scores'].get(pose)
            if coarse is not None and coarse<minimum_gain:
                if bands:pass_rejected.add(pose)
                continue
            prior=memo.get(pose)
            body=tuple(np.asarray(pose)+[0.,0.,m.settings.observer_reference_height])
            stamp=geometry(body,tolerance)[2] if prior and (prior[1] or direction_search is None or bands) else None
            reusable=prior and prior[0]==stamp and all(
                model.ray_evidence(xy)==bands for xy,bands in prior[2].items())
            if prior and direction_search is not None and not bands and prior[1] and not reusable:
                continue
            if reusable or (prior and direction_search is not None and not bands):
                _,view,_,blockers=prior
            else:
                if not allow_new or ((computed or direction_search is not None) and
                                     deadline is not None and time.monotonic()>=deadline):
                    self.pending=True
                    stopped_at=at
                    break
                computed=True
                if direction_search is not None:
                    direction_search.tested_poses.add(pose)
                usable=max(0.,index.radius-tolerance-m.settings.resolution/math.sqrt(2.))
                near=(np.linalg.norm(seeds[:,:2]-pose[:2],axis=1)<=usable)&(
                    abs(seeds[:,2]-pose[2])<=m.settings.step_max)
                if coarse is None:
                    rough=model._visibility_view(pose,seeds[near],done,occlusion=False)
                    coarse=search['scores'][pose]=rough['gain'] if rough else 0
                if coarse<minimum_gain:
                    if bands:pass_rejected.add(pose)
                    continue
                if stamp is None:stamp=geometry(body,tolerance)[2]
                found=find_poses(body,(0.,0.,ascent_yaw or 0.),seeds[near],
                    stances=[(np.asarray(body),0,True)],ascent=ascent_yaw,
                    tolerance=tolerance,completed=done,minimum_gain=minimum_gain,max_results=1,
                    diagnostics=True)
                if (direction_search is not None and found.get('rejections') and
                        set(found['rejections'])=={'lidar_occluded'}):
                    direction_search.occluded_poses.add(pose)
                elif bands:
                    direction_search.occluded_poses.discard(pose)
                for phase,elapsed in found.get('timing_ms',{}).items():
                    self.phase_ms[phase]=self.phase_ms.get(phase,0.)+elapsed
                view=found['views'].get(body)
                rays=found['rays']
                blockers=found['unknown_blockers']
                memo[pose]=(stamp,view,rays,blockers)
            if view:
                views[pose]=view
                if bands:
                    if len(views)>=m.settings.floor_band_view_batch:
                        # Coarse representatives may precede a lexically
                        # earlier station at exactly the same center distance.
                        # A cached view cannot repeatedly stop the pass before
                        # that station, only to be withheld by certification.
                        rank=lambda p:(direction_search.band_scores[p],p)
                        worst=max(map(rank,sorted(views,key=rank)[:m.settings.floor_band_view_batch]))
                        better=any(rank(p)<=worst for p in ordered[at+1:]
                            if p not in rejected and p not in pass_rejected and
                            not index.failed_floor_stance((),p,failed_stations) and
                            search['scores'].get(p,minimum_gain)>=minimum_gain)
                        if not better:
                            stopped_at=at+1
                            break
                elif direction_search is not None or len(views)>=3:
                    break
            else:
                if bands:pass_rejected.add(pose)
                if bands and m.settings.continuous_stances:
                    from .continuous_stances import PARKING_CONFLICTS,refine_stances
                    stop=model.pose_search._arrival_stop(body,m.settings.robot_radius+m.settings.safety_margin+tolerance)[2]
                    if stop.get('reason') in PARKING_CONFLICTS:
                        extra=refine_stances(m,pose,m.settings.observer_reference_height)
                        extra=[p for p in extra if p not in direction_search.band_scores and p not in rejected and
                               (base is None or np.linalg.norm(np.subtract(p[:2],base[:2]))>=minimum_distance) and
                               (candidate_window is None or ((np.asarray(p)>=candidate_window[0]-1e-8)&
                                                            (np.asarray(p)<=candidate_window[1]+1e-8)).all())]
                        if extra:
                            from .pct_observation_bands import observation_bands
                            data=np.asarray([(*p,1.,0.,1.) for p in extra])
                            new,scores,_=observation_bands(index,direction_search.members,data,base,tolerance)
                            direction_search.band_scores.update(scores)
                            direction_search.band_refined_poses.update(new)
                            for p in new:costs[p]=scores[p][1]
                            priority=lambda p:(direction_search.band_scores[p],p)
                            ordered[at+1:]=sorted(ordered[at+1:]+new,key=priority)
                            direction_search.direction_poses=tuple(sorted(set(direction_search.direction_poses)|set(new),key=priority))
                if blockers:
                    self.unknown_blockers=m.merge_unknown_blockers(self.unknown_blockers+blockers,pose if base is None else base)
        self.visibility_ms=1000*(time.monotonic()-began)
        self.last_views=views
        if direction_search is not None and direction_search.band_search:
            direction_search.prefiltered_count=max(direction_search.prefiltered_count,len(search['scores']))
            rank=lambda p:(direction_search.band_scores[p],p)
            result=sorted(views,key=rank)
            if stopped_at is not None:
                # Refinement may insert a better-ranked point after a view
                # already examined. Only expose the certified prefix, so a
                # full PCT route cannot hide a still-unchecked better stance.
                unresolved=[p for p in ordered[stopped_at:] if p not in rejected and
                    p not in pass_rejected and
                    not index.failed_floor_stance((),p,failed_stations) and
                    search['scores'].get(p,minimum_gain)>=minimum_gain]
                if unresolved:
                    bound=min(map(rank,unresolved))
                    certified=[p for p in result if rank(p)<bound]
                    if len(certified)<len(result):self.pending=True
                    result=certified
            if stopped_at is None or not self.pending:
                # A complete pass can refresh stale negative evidence next
                # query. Never convert a time slice into a cluster blacklist.
                pass_rejected.clear()
            return [list(pose) for pose in result[:m.settings.floor_band_view_batch]]
        return [list(pose) for pose in sorted(views,key=lambda p:(order(p)[0],
            observation_effort(costs[p],views[p]['gain']) if prefer_gain else
            costs[p]-.03*views[p]['gain'],p))]
