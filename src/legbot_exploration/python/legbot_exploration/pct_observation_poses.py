"""One pose search and arrival-area policy for frontier, stair and recovery views."""
from collections import OrderedDict
import math
import time
import numpy as np
from scipy.spatial.transform import Rotation
from .navigation_evidence import footprint_status


class ObservationPoseSearch:
    def __init__(self, model):
        self.model=model
        self.map=model.map
        self._cache=OrderedDict()
        self._navigation_passes=OrderedDict()
        self._observer_fields={}
        self._observer_stamp=None
        self.observer_batch_stats={}
        self._observer_jobs=OrderedDict()
        self._observer_jobs_generation=None

    def _observer_field_key(self, stand, targets, tolerance):
        return tuple(map(float,stand)),float(tolerance),targets.shape,targets.tobytes()

    def _observer_generation(self):
        return (self.map.integrated_serial,self.map.revision,self.map.frontier_index.revision,
                getattr(self.map,'radar_frontier_layer',None),self.map.settings)

    def pool_observers(self, cluster, jobs, tolerance, deadline=None):
        """Merge candidates already produced by normal search, never speculate
        extra cluster geometry just to reach a GPU threshold.
        """
        generation=self._observer_generation()
        if generation!=self._observer_jobs_generation:
            self._observer_jobs.clear();self._observer_jobs_generation=generation
        self._observer_jobs[cluster]=jobs
        self._observer_jobs.move_to_end(cluster)
        while len(self._observer_jobs)>self.map.settings.floor_observer_batch_clusters:
            self._observer_jobs.popitem(last=False)
        retained={self._observer_field_key(np.asarray(point),targets,tolerance)
                  for group in self._observer_jobs.values() for point,targets in group}
        self._observer_fields={key:value for key,value in self._observer_fields.items() if key in retained}
        if self._observer_stamp==generation and jobs and all(
                self._observer_field_key(np.asarray(point),targets,tolerance) in self._observer_fields
                for point,targets in jobs):
            self.observer_batch_stats=dict(prepared=True,reused=True,jobs=len(self._observer_jobs),
                                          poses=len(jobs),pairs=0,total_ms=0.)
            return
        if deadline is not None:
            now=time.monotonic()
            deadline=now+max(0.,deadline-now)*self.map.settings.floor_observer_batch_budget_fraction
        self.prime_observers(list(self._observer_jobs.values()),tolerance,deadline)

    def retire_observer_jobs(self, cluster, tested):
        """Do not retroactively run GPU math for already scalar-checked poses.

        Only a cluster's unconsumed tail remains available to combine with the
        next cluster. Admitted views keep their existing evidence caches.
        """
        checked={(*pose[:2],pose[2]+self.reference_height) for pose in tested}
        if cluster in self._observer_jobs:
            self._observer_jobs[cluster]=[(point,targets) for point,targets in self._observer_jobs[cluster]
                                          if tuple(point) not in checked]
            if not self._observer_jobs[cluster]:self._observer_jobs.pop(cluster)

    def prime_observers(self, jobs, tolerance, deadline=None):
        """Bounded cross-cluster GPU prefilter; final acceptance stays scalar.

        Each job carries the exact target subset/headings later checked by the
        public pose policy. No approximate stand or target can authorize a view.
        The temporary cache dies on the next query or relevant map generation.
        """
        began=time.monotonic()
        generation=self._observer_generation()
        same_generation=self._observer_stamp==generation
        prior=self._observer_fields if same_generation else {}
        prior_dependencies=getattr(self,'_observer_dependencies',{}) if same_generation else {}
        self._observer_fields=prior
        self._observer_stamp=generation
        s=self.map.settings;compute=self.map.compute
        self.observer_batch_stats=dict(jobs=len(jobs),poses=0,pairs=0,prepared=False,total_ms=0.)
        if not jobs:return
        # Cheap conservative work bound before constructing rotations/arrays.
        estimate=sum(len(targets)*(min(16,len(targets))+1) for job in jobs for point,targets in job
                     if self._observer_field_key(np.asarray(point),targets,tolerance) not in prior)
        if not compute._use_cuda(estimate,s.gpu_min_observer_pairs):
            self.observer_batch_stats.update(pairs=estimate,total_ms=1000*(time.monotonic()-began))
            return
        records=[];origins=[];matrices=[];flat=[];rows=[];offset=0;seen=set(prior)
        mount=Rotation.from_euler('y',s.ground_lidar_pitch)
        for job in jobs:
            if deadline is not None and time.monotonic()>=deadline:break
            for point,targets in job:
                stand=np.asarray(point,dtype=float)
                if not len(targets):continue
                key=self._observer_field_key(stand,targets,tolerance)
                if key in seen:continue
                seen.add(key)
                headings=self._headings(stand,targets,0.,None,True)
                view_rows=[]
                for heading in headings:
                    body=Rotation.from_euler('z',heading)
                    origins.append(stand+body.apply([s.ground_lidar_x,0.,s.ground_lidar_z]))
                    matrices.append((body*mount).as_matrix())
                    flat.append(targets);rows.append(np.full(len(targets),len(origins)-1,dtype=np.int32))
                    view_rows.append((heading,offset,offset+len(targets)))
                    offset+=len(targets)
                records.append((key,view_rows))
        self.observer_batch_stats.update(poses=len(records),pairs=offset)
        if (not offset or not compute._use_cuda(offset,s.gpu_min_observer_pairs) or
                (deadline is not None and time.monotonic()>=deadline)):
            self.observer_batch_stats['total_ms']=1000*(time.monotonic()-began)
            return
        origins=np.asarray(origins);matrices=np.asarray(matrices)
        targets=np.vstack(flat);rows=np.concatenate(rows)
        packed=time.monotonic()
        raw,edge=compute.paired_fields(origins,matrices,targets,rows,
            tolerance+s.resolution/math.sqrt(2.))
        dependencies={}
        filtered=compute.paired_occlusion(origins[rows],targets,raw,self.model,dependencies)
        for key,views in records:
            self._observer_fields[key]={heading:(raw[lo:hi],filtered[lo:hi])
                for heading,lo,hi in views if not edge[lo:hi].any()}
        # A shared dependency table is query-local, not copied into every
        # admitted view. Rejection records keep the actual columns below.
        dependencies={**prior_dependencies,**dependencies}
        self._observer_dependencies=dependencies
        if deadline is None or time.monotonic()<deadline:self._prime_stops(
            [np.asarray(key[0]) for key,_ in records],tolerance)
        self.observer_batch_stats.update(prepared=True,pack_ms=1000*(packed-began),
            total_ms=1000*(time.monotonic()-began),cached_views=sum(map(len,self._observer_fields.values())))

    def navigation_candidates(self, base, attitude, targets, floor=None, tolerance=.15):
        """Finite, resumable parking search before A* and optical validation.

        A batch is bounded; later ticks continue beyond the first 128 poses.
        Geometry is revalidated on use. New evidence never restarts a live pass.
        """
        m,s=self.map,self.map.settings
        targets=np.asarray(targets,dtype=float).reshape(-1,3)
        if not len(targets):return dict(poses=[],pending=False,checked=0,total=0,rejections={})
        key=(tuple(map(tuple,np.round(targets,3))),floor,float(tolerance))
        generation=m.support_targets.revision
        progress=self._navigation_passes.get(key)
        if (progress is None or math.dist(base[:2],progress['anchor'][:2])>.25 or
                abs(base[2]-progress['anchor'][2])>s.surface_noise_tolerance or
                (progress['cursor']>=len(progress['poses']) and progress['generation']!=generation)):
            progress=dict(anchor=tuple(base),generation=generation,cursor=0,
                poses=self._stances(np.asarray(base),attitude,targets,floor,None,None,None,limit=None))
            self._navigation_passes[key]=progress
            self._navigation_passes.move_to_end(key)
            while len(self._navigation_passes)>16:self._navigation_passes.popitem(last=False)
        out=[];rejections={};rejected=[];checked=0;began=time.monotonic()
        def reject(reason,stand,check=None):
            rejections[reason]=rejections.get(reason,0)+1
            if len(rejected)<3:
                rejected.append(dict(stance=list(map(float,stand)),reason=reason,
                    unknown_blockers=[list(map(float,p)) for p in (check or {}).get('unknown_blockers',())[:8]]))
        while progress['cursor']<len(progress['poses']) and checked<128:
            if checked and time.monotonic()-began>.05:break
            stand,_,_=progress['poses'][progress['cursor']]
            progress['cursor']+=1;checked+=1
            # Cheap optical feasibility before spending an A* attempt. Full
            # heading-dependent blind-area acceptance remains after routing.
            ground=stand-[0.,0.,self.reference_height]
            heading=None;in_field=False
            margin=tolerance+s.resolution/math.sqrt(2.)
            for yaw in self._headings(stand,targets,attitude[2],None,True):
                sensor=self._sensor_pose(stand,attitude[0],attitude[1],yaw)
                field=self.model.visible(ground,yaw,targets,False,sensor_pose=sensor,range_margin=margin)
                in_field |= bool(field.any())
                if field.any() and self.model.visible(ground,yaw,targets,True,
                        sensor_pose=sensor,range_margin=margin).any():heading=yaw;break
            if heading is None:
                reason='lidar_occluded' if in_field else 'no_admissible_lidar_view'
                reject(reason,stand);continue
            stop=self._arrival_stop(stand,s.robot_radius+s.safety_margin+tolerance)[2]
            if not stop['ready']:
                reject(stop['reason'],stand,stop);continue
            gap=targets[np.argmin(np.linalg.norm(targets[:,:2]-stand[:2],axis=1))]
            out.append([*map(float,gap),*map(float,stand),heading,0])
            if len(out)>=3:break
        return dict(poses=out,pending=progress['cursor']<len(progress['poses']),
                    checked=checked,total=len(progress['poses']),rejections=rejections,rejected_poses=rejected)

    @property
    def reference_height(self):
        return self.map.settings.observer_reference_height

    def _admission(self, xyz, **constraints):
        return self.map.point_safe_check(xyz,self.reference_height,**constraints)

    def observation_poses(self, base, attitude, targets, stances=None, floor=None, ascent=None,
                          preferred=None, tolerance=.15, completed=(), minimum_gain=1,
                          max_results=3, motions=None, headings=None, diagnostics=False, purpose='arrival'):
        """New arrivals require full coverage; current scans require actual support."""
        if purpose not in ('arrival','current_observation'):
            raise ValueError('invalid observation purpose')
        current=purpose=='current_observation'
        if current and (motions is not False or stances is not None or minimum_gain<0 or
                        (minimum_gain==0 and headings is None)):
            raise ValueError('current observation only admits the actual stationary pose')
        m,s=self.map,self.map.settings
        range_margin=(0. if current else tolerance)+s.resolution/math.sqrt(2.)
        base=np.asarray(base,dtype=float)
        targets=np.asarray(targets,dtype=float).reshape(-1,3)
        result=dict(poses=[],views={},unknown_blockers=[],rays={},timing_ms={})
        def timed(phase,call,*args,**kwargs):
            began=time.monotonic()
            try:return call(*args,**kwargs)
            finally:
                result['timing_ms'][phase]=result['timing_ms'].get(phase,0.)+1000*(time.monotonic()-began)
        if diagnostics:
            result.update(rejections={},rejected_poses=[],stances_checked=0,
                          view_counts=dict(targets=len(targets),headings=0,repeated_headings=0,
                                           max_in_field=0,max_visible=0))

        def reject(reason,stand,check=None):
            if not diagnostics:return
            result['rejections'][reason]=result['rejections'].get(reason,0)+1
            if len(result['rejected_poses'])<3:
                layers=[]
                for layer,row in m.layers_at(*m.indices(stand)):
                    layers.append(dict(slice=int(layer),G=float(row['G']) if np.isfinite(row['G']) else None,
                        C=float(row['C']) if np.isfinite(row['C']) else None,
                        cost=float(row['inflated_terrain_cost']) if np.isfinite(row['inflated_terrain_cost']) else None,
                        unknown=bool(row['unknown']),solid=bool(row['solid'])))
                result['rejected_poses'].append(dict(stance=list(map(float,stand)),reason=reason,
                    layers=layers,unknown_blockers=(check or {}).get('unknown_blockers',[])[:8],
                    observation_failures=(check or {}).get('observation_failures',[])))
        if m.first_layer is None or (not len(targets) and minimum_gain>0):return result
        if stances is None:
            stances=self._stances(base,attitude,targets,floor,ascent,preferred,motions)
        stances=list(stances)
        pooled={}
        if (self._observer_fields and self._observer_stamp==self._observer_generation() and
                not current and not ascent and not headings and not attitude[0] and not attitude[1] and not attitude[2]):
            for at,(stand,_,_) in enumerate(stances):
                rows=self._observer_fields.get(self._observer_field_key(stand,targets,tolerance),{})
                for heading,pair in rows.items():pooled[at,heading]=pair
        fields={} if pooled else timed('batch_prepare_ms',self._batch_fields,stances,attitude,targets,headings,ascent,range_margin,result['rays'])
        if not current:timed('batch_stops_ms',self._prime_stops,[p[0] for p in stances],tolerance)
        roll,pitch,yaw=attitude
        for stance_at,(stand,action,can_turn) in enumerate(stances):
            stand=np.asarray(stand,dtype=float)
            if diagnostics:result['stances_checked']+=1
            if floor is not None and abs(stand[2]-self.reference_height-floor[0])>floor[1]+1e-7:
                reject('stance_outside_floor',stand)
                continue
            stop=(timed('stop_ms',self._arrival_stop,stand,s.robot_radius+s.safety_margin)[2] if current else
                  timed('stop_ms',self._arrival_area,stand,tolerance,None))
            if not stop['ready']:
                reject(stop['reason'],stand,stop)
                result['unknown_blockers'].extend(stop.get('unknown_blockers',()))
                continue
            if not current and not roll and not pitch:
                blind_area = timed('blind_ms',self._arrival_area,stand,tolerance,yaw)
                if not blind_area['ready'] and blind_area.get('heading_independent',False):
                    reject(blind_area['reason'],stand,blind_area)
                    result['unknown_blockers'].extend(blind_area.get('unknown_blockers',()))
                    continue
            ground=stand-[0.,0.,self.reference_height]
            proposals=self._headings(stand,targets,yaw,ascent,can_turn) if headings is None else headings
            best=None
            rejected_area=None
            in_view=False
            # Use the same visibility model for the cheap upper bound and
            # full occlusion check. Level poses can use its default transform.
            for heading in proposals:
                if diagnostics:result['view_counts']['headings']+=1
                if motions is False and ascent is not None and abs(math.remainder(heading-yaw,2*math.pi))>.70:
                    continue
                if ascent is not None and abs(math.remainder(heading-ascent,2*math.pi))>.70:
                    continue
                if self.model._tried_heading(ground,heading,completed):
                    if diagnostics:result['view_counts']['repeated_headings']+=1
                    continue
                sensor_pose=self._sensor_pose(stand,roll,pitch,heading)
                pair=pooled.get((stance_at,heading))
                visible=pair[0] if pair is not None else fields.get((stance_at,heading))
                if visible is None:
                    visible=timed('fov_ms',self.model.visible,ground,heading,targets,False,
                                  sensor_pose=sensor_pose,range_margin=range_margin)
                if diagnostics:
                    result['view_counts']['max_in_field']=max(result['view_counts']['max_in_field'],int(visible.sum()))
                if visible.sum()<minimum_gain or (best is not None and visible.sum()<=best['gain']):
                    continue
                in_view=True
                if pair is not None and (pair[1].sum()<minimum_gain or
                        (best is not None and pair[1].sum()<=best['gain'])):
                    result['rays'].update(self._observer_dependencies)
                    continue
                mask=timed('occlusion_ms',self.model.visible,ground,heading,targets,
                           ray_dependencies=result['rays'],sensor_pose=sensor_pose,range_margin=range_margin)
                if diagnostics:
                    result['view_counts']['max_visible']=max(result['view_counts']['max_visible'],int(mask.sum()))
                gain=int(mask.sum())
                if gain<minimum_gain or (best is not None and gain<=best['gain']):continue
                check=stop if current else timed('blind_ms',self._arrival_area,stand,tolerance,heading,
                                         sensor_origin=None if sensor_pose is None else sensor_pose[:3])
                if not check['ready']:
                    rejected_area=check
                    result['unknown_blockers'].extend(check.get('unknown_blockers',()))
                    continue
                covered=targets[mask]
                target=(covered[np.argmin(np.linalg.norm(covered-targets.mean(axis=0),axis=1))]
                        if len(covered) else ground)
                best=dict(yaw=float(heading),gain=gain,mask=mask,target=target.tolist(),
                          visible_targets=covered)
            if best is None:
                if rejected_area is not None:reject(rejected_area['reason'],stand,rejected_area)
                else:reject('lidar_occluded' if in_view else 'no_admissible_lidar_view',stand)
                continue
            if motions is None and result['poses'] and any(
                    math.dist(stand[:2],view[3:5])<.28 for view in result['poses']):
                continue
            covered=targets[best['mask']] if best['gain'] else [ground]
            for target in covered[:1] if motions is None else covered:
                result['poses'].append([*map(float,target),*map(float,stand),best['yaw'],int(action)])
            result['views'][tuple(map(float,stand))]=best
            if motions is None and len(result['poses'])>=max_results:break
        result['unknown_blockers']=m.merge_unknown_blockers(result['unknown_blockers'],base)
        return result

    def _headings(self, stand, targets, yaw, ascent, can_turn):
        if not can_turn:return (yaw,)
        bearings=np.arctan2(targets[:,1]-stand[1],targets[:,0]-stand[0])
        ids=np.linspace(0,len(bearings)-1,min(16,len(bearings)),dtype=int)
        angles=[yaw,*bearings[ids]]
        if ascent is not None:
            angles.extend((ascent,ascent-.30,ascent+.30,ascent-.60,ascent+.60))
        return tuple(dict.fromkeys(float(math.remainder(h,2*math.pi)) for h in angles))

    def _sensor_pose(self, stand, roll, pitch, heading):
        if not roll and not pitch:return None
        s=self.map.settings
        body=Rotation.from_euler('xyz',(roll,pitch,heading))
        mount=Rotation.from_euler('y',s.ground_lidar_pitch)
        sensor=stand+body.apply([s.ground_lidar_x,0.,s.ground_lidar_z])
        return (*map(float,sensor),*((body*mount).as_matrix().ravel()))

    def _batch_fields(self, stances, attitude, targets, headings, ascent, margin, dependencies=None):
        """One mounted-sensor transform batch; scalar checks resolve edge ties."""
        if not len(targets):return {}
        s=self.map.settings;origins=[];matrices=[];keys=[]
        estimate=len(stances)*(min(16,len(targets))+7)*len(targets)
        if not self.map.compute._use_cuda(estimate,s.gpu_min_query_items):return {}
        roll,pitch,yaw=attitude
        mount=Rotation.from_euler('y',s.ground_lidar_pitch)
        for at,(stand,_,can_turn) in enumerate(stances):
            proposals=self._headings(stand,targets,yaw,ascent,can_turn) if headings is None else headings
            for heading in proposals:
                body=Rotation.from_euler('xyz',(roll,pitch,heading))
                origins.append(np.asarray(stand)+body.apply([s.ground_lidar_x,0.,s.ground_lidar_z]))
                matrices.append((body*mount).as_matrix());keys.append((at,heading))
        if len(keys)<8 or not self.map.compute._use_cuda(
                len(keys)*len(targets),s.gpu_min_query_items):return {}
        masks,near=self.map.compute.field_of_view(np.asarray(origins),np.asarray(matrices),targets,margin)
        masks=self.map.compute.occlusion_filter(np.asarray(origins),targets,masks,self.model,dependencies)
        return {key:mask for key,mask,edge in zip(keys,masks,near) if not edge}

    def _prime_stops(self, poses, tolerance):
        m,s=self.map,self.map.settings
        if not poses:return
        radius=s.robot_radius+s.safety_margin+tolerance
        items=len(poses)*len(tuple(m.footprint_cells(poses[0],radius)))
        if not m.compute._use_cuda(items,s.gpu_min_stop_items):return
        pending=[];revisions={}
        for pose in poses:
            key=(*pose,tolerance);revision=self._arrival_geometry(pose,tolerance)[2]
            old=self._cache.get(key)
            if old is None or old[0]!=revision:pending.append(pose);revisions[tuple(pose)]=revision
        for pose,stop in self._arrival_stops(pending,radius).items():
            self._cache[(*pose,tolerance)]=[revisions[pose],stop,{},None]
        while len(self._cache)>1024:self._cache.popitem(last=False)

    def _stances(self, base, attitude, targets, floor, ascent, preferred, motions,limit=128):
        m,s=self.map,self.map.settings
        if motions is not None:
            if not motions:return [(base,0,True)]
            stances=[]
            start=self._admission(base,relaxed=True,floor=floor)
            if start.get('ground_z') is None:return stances
            ground=start['ground_z'];yaw=attitude[2]
            if ascent is not None:
                side=np.array([-math.sin(ascent),math.cos(ascent),0.])
                backward=-np.array([math.cos(yaw),math.sin(yaw),0.])
                offsets=[(side*d,1) for d in (.22,-.22,.30,-.30,.40,-.40,.50,-.50,.60,-.60)]
                offsets.extend((backward*d,2) for d in (.22,.25,.30,.35,.40,.50,.60))
            else:
                offsets=[(np.array([math.cos(yaw+i*math.pi/4),math.sin(yaw+i*math.pi/4),0.])*d,
                          2 if i==4 else 1) for d in (.22,.35,.50,.60) for i in range(8)]
            for delta,action in offsets:
                stand=base+delta
                tolerance=min(.16,s.step_max)
                check=self._admission(stand,floor=(ground,tolerance) if ascent is not None else floor)
                if check['ready']:
                    stand[2]=check['ground_z']+self.reference_height
                    stances.append((stand,action,True))
            return stances
        choices={}
        valid_blocks={}
        for target in targets:
            lo,hi=m.indices(target[:2]-2.),m.indices(target[:2]+2.)
            lower,upper=(-math.inf,math.inf) if floor is None else (floor[0]-floor[1]-1e-7,floor[0]+floor[1]+1e-7)
            for key,selected in m.support_blocks(lo,hi,lower,upper).items():
                layer,bx,by=key;block=m.blocks[key]
                if key not in valid_blocks:
                    valid_blocks[key]=m.traversable_block(key,block,floor)
                for i,j in zip(*np.nonzero(valid_blocks[key]&selected)):
                    cell=(bx*s.block_size+int(i),by*s.block_size+int(j))
                    if not m.surface_observation.is_ground_source(cell,int(block['g_surface_id'][i,j])):continue
                    ground=(s.origin_x+cell[0]*s.resolution,s.origin_y+cell[1]*s.resolution,float(block['G'][i,j]))
                    if math.dist(ground[:2],target[:2])>2.:continue
                    score=math.dist(ground[:2],base[:2])+.2*math.dist(ground[:2],target[:2])
                    if preferred is not None:score+=2.*math.dist(ground,preferred)
                    choices[ground]=min(score,choices.get(ground,math.inf))
        # A nearest-first cap can spend every slot inside the target's blind
        # region. Retain measured stations at several distances and bearings
        # before the common FOV, stopping, occlusion and route checks run.
        center=np.median(targets[:,:2],axis=0)
        buckets={}
        for point in sorted(choices,key=lambda p:(choices[p],p)):
            dx,dy=np.asarray(point[:2])-center
            sector=int(math.floor((math.atan2(dy,dx)+math.pi)/(math.pi/2)))%4
            ring=int(math.hypot(dx,dy)/.4)
            buckets.setdefault((sector,ring),[]).append(point)
        ordered=[]
        for at in range(max(map(len,buckets.values()),default=0)):
            batch=[points[at] for points in buckets.values() if len(points)>at]
            if not batch:break
            ordered.extend(sorted(batch,key=lambda p:(choices[p],p)))
            if limit is not None and len(ordered)>=limit:break
        return [(np.asarray((x,y,z+self.reference_height)),0,True) for x,y,z in ordered[:limit]]

    def _arrival_geometry(self, xyz, xy_tolerance):
        m,s=self.map,self.map.settings
        stop_radius=s.robot_radius+s.safety_margin+xy_tolerance
        observation_radius=max(s.robot_radius+s.safety_margin,s.ground_lidar_min_range)+xy_tolerance
        reach=observation_radius+s.resolution
        xy=np.asarray(xyz[:2])
        lo,hi=m.indices(xy-reach)//s.block_size,m.indices(xy+reach)//s.block_size
        center=math.floor((xyz[2]-self.reference_height-s.origin_z)/s.slice_dh)+1
        bands=math.ceil(2*s.step_max/s.slice_dh)+1
        revision=(center,tuple(
            m.planning_block_versions.get((k,bx,by),0)
            for k in range(center-bands,center+bands+1)
            for bx in range(lo[0],hi[0]+1) for by in range(lo[1],hi[1]+1)
        ) if m.first_layer is not None else ())
        return stop_radius,observation_radius,revision

    def _arrival_area(self, xyz, xy_tolerance, heading=0., sensor_origin=None):
        mapping = self.map
        settings = mapping.settings
        stop_radius, observation_radius, revision = self._arrival_geometry(xyz, xy_tolerance)
        key = (*xyz, xy_tolerance)
        entry = self._cache.get(key)
        if entry is None or entry[0] != revision:
            entry = [revision, self._arrival_stop(xyz, stop_radius), {}, None]
            self._cache[key] = entry
        self._cache.move_to_end(key)
        if len(self._cache) > 1024:
            self._cache.popitem(last=False)
        _, (_, layers, stop_check), headings, coverage = entry
        if heading is None or not stop_check['ready']:
            return stop_check
        heading_key = (heading, sensor_origin)
        if heading_key in headings:
            result, rays = headings[heading_key]
            if all(self.model.ray_evidence(cell) == bands for cell, bands in rays.items()):
                return result
        if coverage is None:
            area = {(x, y) for x, y, _ in mapping.footprint_cells(xyz, observation_radius)}
            coverage = self._unobserved_area(xyz, layers, area)
            entry[3] = coverage
        sensor = (np.asarray(sensor_origin) if sensor_origin is not None else
                  np.asarray(xyz, dtype=float) + [settings.ground_lidar_x * math.cos(heading),
                                                 settings.ground_lidar_x * math.sin(heading),
                                                 settings.ground_lidar_z])
        bands = {cell: self.model.column_blockers(cell) for cell in coverage[1]}
        best = None
        rays = dict(bands)
        for layer, unseen in coverage[0]:
            reference = float(mapping.observed_cell((layer, *mapping.indices(xyz)))['G'])
            # With no surface crossing the open ray's height interval, yaw
            # cannot hide missing ground. Reuse that rejection for every yaw.
            can_occlude = (math.dist(sensor[:2], xyz[:2]) > observation_radius or
                           any(hi > min(reference, sensor[2]) + 1e-7 and
                               lo < max(reference, sensor[2]) - 1e-7
                               for values in bands.values() for lo, hi in values))
            missing = {}
            shadows = 0
            for cell in unseen:
                occupied = cell in mapping.columns and any(
                    lo <= reference + settings.minimum_clearance and
                    hi >= reference + settings.surface_noise_tolerance
                    for lo, hi in bands[cell])
                if occupied:
                    continue
                target = (*mapping.position((0, *cell)), reference)
                if can_occlude and self.model.ray_blocked(sensor, target, rays):
                    shadows += 1
                else:
                    missing[cell] = reference
            if best is None or len(missing) < len(best[1]):
                best = layer, missing, shadows, not can_occlude
            if not missing:
                break
        layer, missing, shadows, independent = best
        result = self._arrival_result(xyz, stop_radius, layer, missing, 0, observation_radius)
        result.update(observation_radius=observation_radius, occluded_cells=shadows,
                      heading_independent=independent)
        if len(headings) < 16:
            headings[heading_key] = result, rays
        return result

    def _unobserved_area(self, xyz, layers, area):
        mapping = self.map
        column_heights = {}
        coverage = []
        for layer, open_cells in layers:
            visited = set()
            pending = list(open_cells)
            while pending:
                x, y, reference = pending.pop()
                if (x, y) in visited:
                    continue
                visited.add((x, y))
                for dx, dy in ((0, 1), (0, -1), (1, 0), (-1, 0)):
                    cell = x + dx, y + dy
                    if cell in visited or cell not in area:
                        continue
                    if cell not in column_heights:
                        column_heights[cell] = tuple(float(row['G']) for cut, row in mapping.layers_at(*cell)
                                                     if row['measured'] and not row['unknown'] and
                                                     mapping.surface_observation.is_ground_source(cell,int(row['g_surface_id'])) and
                                                     mapping.surface_observation.ground_observed(cell,float(row['G']),cut))
                    compatible = [height for height in column_heights[cell]
                                  if abs(height - reference) <= mapping.settings.step_max + 1e-5]
                    if compatible:
                        pending.append((*cell, min(compatible, key=lambda height: abs(height - reference))))
            # This outer disk checks sensor-blind evidence, not whether a
            # robot can walk from the stance to every cell in that disk.
            # A gap or a >step-height boundary cannot turn a separately
            # observed G/C interval back into an unobserved cell. The actual
            # parking footprint and route retain their full safety checks.
            visited.update(cell for cell in area if mapping.frontier_observed(layer,cell))
            coverage.append((layer, area - visited))
        return coverage, area

    def _arrival_stops(self, poses, radius):
        """Share physical support lookups across a batch; never infer missing G."""
        m=self.map;results={};records=[];states=[];offsets=[0];cache={}
        for pose in poses:
            key=tuple(pose);check=self._admission(pose,height_tolerance=.02,collect_blockers=True)
            if not check['ready']:
                results[key]=self._arrival_stop(pose,radius);continue
            stopping={(x,y) for x,y,_ in m.footprint_cells(pose,radius)}
            for layer in check['safe_layers']:
                height=float(m.observed_cell((layer,*m.indices(pose)))['G'])
                missing={};known=[];blockers=[]
                for x,y in stopping:
                    item=(layer,x,y,height)
                    if item not in cache:cache[item]=footprint_status(m,layer,(x,y),height)
                    state,row=cache[item];states.append(1 if state=='missing' else 2 if state=='unsafe' else 0)
                    if state=='missing':missing[x,y]=height
                    elif state=='unsafe':blockers.extend(m.unknown_blockers(layer,[(x,y)],height))
                    else:known.append((x,y,float(row['G'])))
                offsets.append(len(states))
                records.append((key,pose,stopping,layer,known,missing,blockers))
        if not records:return results
        scores=m.compute.reduce_stops(np.asarray(states,np.int8),np.asarray(offsets,np.int64))
        grouped={}
        for record,score in zip(records,scores):grouped.setdefault(record[0],[]).append((record,tuple(map(int,score))))
        for key,items in grouped.items():
            best,score=min(items,key=lambda item:item[1]);_,pose,stopping,layer,_,missing,blockers=best
            footprints=set();layers=[]
            for record,item_score in items:
                _,_,_,cut,known,_,_=record
                if item_score==(0,0) and tuple(known) not in footprints:
                    footprints.add(tuple(known));layers.append((cut,known))
            result=self._arrival_result(pose,radius,layer,missing,score[0])
            result['unknown_blockers']=[] if result['ready'] else m.merge_unknown_blockers(
                result['unknown_blockers']+blockers,pose)
            results[key]=(stopping,layers,result)
        return results

    def _arrival_stop(self, xyz, radius):
        m,s=self.map,self.map.settings
        check=self._admission(xyz,height_tolerance=.02,collect_blockers=True)
        if not check['ready']:
            # Centre admission can fail on missing support before inspecting
            # a measured wall in the same stopping disk. Known conflict wins
            # over missing evidence; it must not nominate a partial approach.
            height=xyz[2]-self.reference_height
            occupied=[(x,y) for x,y,_ in m.footprint_cells(xyz,radius)
                      if m.ground_band_obstacle((x,y),height)]
            if occupied:
                return (),(),dict(check,ready=False,reason='arrival_obstacle_footprint',
                    unsafe_cells=len(occupied),unknown_blockers=[])
            return (),(),dict(check,reason='arrival_'+check['reason'])
        stopping={(x,y) for x,y,_ in m.footprint_cells(xyz,radius)}
        layers=[]
        footprints=set()
        best=None
        for layer in check['safe_layers']:
            blockers=[]
            height=float(m.observed_cell((layer,*m.indices(xyz)))['G'])
            missing,known,unsafe={},[],0
            for x,y in stopping:
                state,row=footprint_status(m,layer,(x,y),height)
                if state=='missing':
                    missing[x,y]=height
                elif state=='unsafe':
                    unsafe+=1
                    blockers.extend(m.unknown_blockers(layer,[(x,y)],height))
                else:
                    known.append((x,y,float(row['G'])))
            score=(unsafe,len(missing))
            if best is None or score<best[0]:
                best=score,layer,missing,blockers
            if score==(0,0) and tuple(known) not in footprints:
                footprints.add(tuple(known))
                layers.append((layer,known))
        (unsafe,_),layer,missing,blockers=best
        result=self._arrival_result(xyz,radius,layer,missing,unsafe)
        result['unknown_blockers']=[] if result['ready'] else m.merge_unknown_blockers(
            result['unknown_blockers']+blockers,xyz)
        return stopping,layers,result

    def _arrival_result(self, xyz, radius, layer, missing, unsafe, blind_radius=0.):
        m=self.map
        blockers=[[*m.position((layer,x,y)),height,layer] for (x,y),height in missing.items()]
        return dict(ready=not (unsafe or missing),layer=int(layer),
                    reason='arrival_unsafe_stop_area' if unsafe else
                           'arrival_unobserved_blind_area' if missing else 'arrival_area_ready',
                    stop_radius=radius,blind_radius=blind_radius,unobserved_cells=len(missing),
                    unsafe_cells=unsafe,unknown_blockers=m.merge_unknown_blockers(blockers,xyz),
                    observation_failures=[m.surface_observation.describe_ground((x,y),height,None if blind_radius else layer)
                        for (x,y),height in sorted(missing.items())[:12]])

