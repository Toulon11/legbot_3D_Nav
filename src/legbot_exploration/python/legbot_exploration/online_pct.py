"""Fixed-origin online map adapter for the project's native PCT A*.

Registered frames are fused once into sparse height evidence. Planning holds
its owner's read lock; raw frames and full planning-map snapshots are not kept.
"""
import ctypes
from dataclasses import replace
import importlib.util
import math
import os
from pathlib import Path
from statistics import median
import sys
import time
from .pct_frontier_index import DIRECTIONS
from .pct_frontiers import extract_frontiers
from .pct_platform import platform_cells
from .fixed_layer_map import FixedLayerMap, MapSettings
from .interval_map import IntervalLayerMap

import numpy as np


PLATFORM_HEIGHT_TOLERANCE = .05
SUPPORT_SEARCH_RADIUS = 3.4


def _load(name, path, package=False):
    spec = importlib.util.spec_from_file_location(
        name, path, submodule_search_locations=[str(path.parent)] if package else None)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


class OnlinePct:
    def __init__(self, pct_root, reference_height=0.32, max_cells=20000000):
        if not np.isfinite(reference_height) or reference_height <= 0 or max_cells < 1:
            raise ValueError('invalid PCT adapter configuration')
        root = Path(pct_root)
        # Installed PCT libraries depend on bundled METIS/GTSAM. Preloading is
        # local to this process; no global environment or system files change.
        for parent in root.parents:
            runtime=parent / '.pct_runtime'
            if runtime.is_dir():
                os.environ.setdefault('CUPY_CACHE_DIR',str(runtime / 'kernel_cache'))
                # CuPy 13 does not discover pip NVRTC automatically. Preload
                # the isolated wheels by SONAME before compiling original kernels.
                for folder,name in (('cuda_runtime','libcudart.so.12'),
                                    ('cuda_nvrtc','libnvrtc-builtins.so.12.9'),
                                    ('cuda_nvrtc','libnvrtc.so.12')):
                    library=runtime/'nvidia'/folder/'lib'/name
                    if library.exists():
                        ctypes.CDLL(str(library),mode=ctypes.RTLD_GLOBAL)
            lib = parent / 'third_party/pct/install/lib/x86_64-linux-gnu'
            if lib.is_dir():
                for name in ('libmetis.so.5', 'libgtsam.so.4'):
                    if (lib / name).exists():
                        ctypes.CDLL(str(lib / name), mode=ctypes.RTLD_GLOBAL)
                break
        sys.path[:0] = [str(root / 'tomography/scripts'), str(root / 'planner/scripts'),
                        str(root / 'planner')]
        wrapper = _load('_exploration_pct_wrapper', root / 'planner/scripts/planner_wrapper.py')
        self.wrapper_type = wrapper.TomogramPlanner
        self.reference_height = reference_height
        self.map = IntervalLayerMap(MapSettings(max_cells=max_cells,observer_reference_height=reference_height))
        self.version = None
        self.geometry_revision = 0
        self.planner = None
        self.build_ms = 0.0
        self.metadata = {}
        self._support_admissions={}
        self._support_passes={}
        self._ascent_selection=None

    def _ascent_layer(self, ground, minimum_height):
        """Rank a few cached cuts; keep one active until planning rejects it."""
        m,s=self.map,self.map.settings
        primary,_=m.frontier_selection_layer(ground)
        layers=[k for k in range(primary,primary+s.ascent_lookahead_slices) if k in m.layers]
        if not layers:layers=[primary]
        previous=self._ascent_selection
        # A changed failed cut is retryable, but cannot jump ahead of the
        # cuts still waiting in this pass. Continuous evidence updates would
        # otherwise reopen the first cut on every tick and starve the rest.
        if previous is not None and all(k in previous['failed'] for k in previous['layers']):
            for k,stamp in tuple(previous.get('failed_stamps',{}).items()):
                if self._ascent_stamp(k)!=stamp:
                    previous['failed'].discard(k);previous['failed_stamps'].pop(k)
        generation=m.support_targets.revision
        refresh=(previous is None or math.dist(previous['anchor'][:2],ground[:2])>.25 or
                 abs(previous['anchor'][2]-ground[2])>s.surface_noise_tolerance or
                 previous['generation']!=generation or set(previous['layers'])!=set(layers))
        if refresh:
            same_anchor=(previous is not None and
                math.dist(previous['anchor'][:2],ground[:2])<=.25 and
                abs(previous['anchor'][2]-ground[2])<=s.surface_noise_tolerance and
                set(previous['layers'])==set(layers))
            retained_failed=set(previous['failed']) if same_anchor else set()
            retained_blockers=previous.get('blockers',{}) if same_anchor else {}
            retained_stamps=previous.get('failed_stamps',{}) if same_anchor else {}
            supports=m.support_targets.candidates(ground,minimum_height,
                s.origin_z+max(layers)*s.slice_dh-1e-7,prefer_ascent=True)
            scores={k:-math.inf for k in layers}
            for _,_,_,point,_ in supports:
                xy=tuple(m.indices(point))
                for k in layers:
                    row=m.observed_cell((k,*xy))
                    if row is not None and not row['solid'] and abs(float(row['G'])-point[2])<1e-5:
                        scores[k]=max(scores[k],point[2])
            for k in layers:
                owner=m.frontier_index.slices.get(k)
                if owner is not None:
                    scores[k]=max(scores[k],max((float(c['frontier'][2]) for c in owner.clusters.values()
                        if float(c['frontier'][2])>=minimum_height),default=-math.inf))
            ordered=sorted(layers,key=lambda k:(-scores[k],k))
            previous=self._ascent_selection=dict(anchor=tuple(ground),generation=generation,
                layers=ordered,failed=retained_failed,failed_stamps=retained_stamps,
                selected=None,blockers=retained_blockers)
        # Preserve the current cut while its bounded search/route is pending.
        if previous['selected'] not in previous['layers'] or previous['selected'] in previous['failed']:
            previous['selected']=next((k for k in previous['layers'] if k not in previous['failed']),None)
        chosen=previous['selected']
        self.metadata['ascent_selection_slices']=dict(candidates=previous['layers'],selected=chosen,
            rejected=sorted(previous['failed']),height_limit=s.origin_z+max(layers)*s.slice_dh)
        return chosen

    def _ascent_stamp(self, layer):
        """Only changed cut dependencies reopen a failed ascent search."""
        m=self.map;cut=m.layers.get(layer);frontier=m.frontier_index.slices.get(layer)
        blocks=() if cut is None else tuple(sorted(
            (xy,m.planning_block_versions.get((layer,*xy),0)) for xy in cut.blocks))
        return (getattr(frontier,'revision',0),blocks)

    def close(self):
        """Finish owned work while Python/CUDA libraries are still loaded."""
        if self.map._pool is not None:self.map._pool.shutdown(wait=True)
        self.map.compute.close()

    def configure(self, settings):
        if self.map.accepted_frames:
            raise ValueError('pct_configuration_after_integration')
        self.map=IntervalLayerMap(MapSettings(**dict(vars(self.map.settings),**settings)))

    def integrate(self, buffer, sensor_origin=None, body_height=None, free_rays=None, query_height=None):
        count=self.map.integrate(np.frombuffer(buffer,dtype=np.float32).reshape(-1,3),
                                 sensor_origin=sensor_origin,body_height=body_height,
                                 free_rays=None if free_rays is None else np.frombuffer(free_rays,dtype=np.float32).reshape(-1,3))
        if self.map.error:
            raise ValueError(self.map.error)
        if query_height is not None:self.map.set_frontier_query_height(query_height)
        return count

    def _make_planner(self):
        from .block_pct import BlockPlanner
        return BlockPlanner(self.map,self.wrapper_type)

    def commit_pending(self, buffer, version, _unused_start=None):
        """Called by the map owner while holding its exclusive commit lock."""
        self._writer_commits_only=True
        self.prepare(buffer, version, allow_rebuild=True)
        if isinstance(self.map,FixedLayerMap):
            model=self.map.frontier_index.observation_model
            attempt=model.task.get('floor_attempt') if model.task else model.floor_attempt or model.dispatched_attempt
            members=(model.task.get('members') if model.task else
                     {k:attempt.members[k] for k in attempt.local if k in attempt.members}
                     if attempt is not None and hasattr(attempt,'local') else attempt.members if attempt else None)
            if members and not self.map.frontier_index.remaining_floor_members(members):
                owner=model.task if model.task is not None else attempt
                if model.resolved_dispatch is owner:return 0
                if attempt is not None:
                    self.map.frontier_index.settle_floor_attempt(attempt,False,sufficient_progress=True)
                    model.floor_attempt=None
                # Keep the separate dispatch snapshot until arrival even
                # though the active floor attempt has already been settled.
                model.resolved_dispatch=owner
                return int(model.task['cluster'] if model.task else attempt.cluster)
        return 0

    def prepare(self, buffer, version, _unused_start=None, *, allow_rebuild=False):
        if isinstance(self.map,FixedLayerMap) and not allow_rebuild:
            if self.map._rebuild_pending:
                raise RuntimeError('pct_map_commit_failed')
            if getattr(self,'_writer_commits_only',False):
                if self.map.dirty or getattr(self.map,'frontier_query_pending',False):
                    raise RuntimeError('pct_map_commit_pending')
                # Expectations registered by readers can dirty frontier
                # metadata. They do not change physical geometry and are
                # flushed by the next writer, never rebuilt by this reader.
                if self.version==version and self.planner is not None:return
        # Static surfaces update only in response to incoming point evidence.
        if (self.version==version and self.planner is not None and not self.map.dirty and
                not self.map.evidence_dirty and not getattr(self.map,'frontier_query_pending',False)):
            return
        started=time.monotonic()
        # C++ integrates each accepted frame exactly once; buffer here is empty.
        changed=self.map.build()
        if self.planner is None:
            self.planner=self._make_planner()
        self.geometry_revision=self.map.revision
        self.version=version
        self.build_ms=1000*(time.monotonic()-started)
        self.metadata=dict(self.map.stats,**self.map.counts,**self.map.last_work,version=version,build_ms=self.build_ms,
            compute=self.map.compute.report(),
            accepted_frames=self.map.accepted_frames,accepted_points=self.map.accepted_points,
            backend='project_pct_interval_online',map_error=self.map.error,
            geometry_version=self.map.revision,evidence_version=self.map.evidence_revision,
            frontier_index=dict(self.map.frontier_index.last_work,
                frontier_layers=len(self.map.frontier_index.nodes),clusters=len(self.map.frontier_index.clusters)),
            geometry_pending=bool(self.map.dirty),
            ignored_static_points=self.map.ignored_static_points,
            sensor_age=None if self.map.last_sensor_time is None else max(0.,self.map.clock()-self.map.last_sensor_time),
            integration_age=None if self.map.last_integration_time is None else max(0.,self.map.clock()-self.map.last_integration_time),
            update_mode='incremental_blocks' if changed else 'unchanged_geometry')

    def _admission(self, xyz, **constraints):
        return self.map.point_safe_check(xyz,self.reference_height,**constraints)

    def _admit(self, xyz):
        admission=self._admission(xyz)
        return admission['ready'],admission['layer']

    def _measured_ground(self, base):
        ground=np.asarray(base,dtype=float)-[0.,0.,self.reference_height]
        check=self._ground_support(base)
        if check['ready'] and check.get('ground_z') is not None:
            ground[2]=check['ground_z']
        return ground

    def _ground_support(self, base, floor=None):
        check=self._admission(base,floor=floor,relaxed=True)
        if check['ready']:
            row=self.map.observed_cell((check['layer'],*self.map.indices(base)))
            if row is None or not row['measured'] or row['unknown']:
                return dict(check,ready=False,reason='tread_ground_unobserved')
            identity=check.get('surface_id',0)
            if not self.map.surface_observation.is_ground_source(tuple(self.map.indices(base)),identity):
                return dict(check,ready=False,reason='tread_ground_unobserved')
        return check

    def start_ready(self, buffer, version, xyz, floor=None):
        self.prepare(buffer, version)
        return self._admission(xyz,floor=floor)['ready']

    def recovery_evidence(self, buffer, version, base, forward=None):
        self.prepare(buffer, version)
        m,s=self.map,self.map.settings
        if forward is None:
            return hash((m.revision,m.surface_observation.revision)) & ((1<<52)-1)
        radius=s.robot_radius+s.safety_margin
        lo,hi=m.indices(np.minimum(base,forward)-radius),m.indices(np.maximum(base,forward)+radius)
        first=math.floor((self._measured_ground(base)[2]-s.origin_z)/s.slice_dh)
        bounds=lo//s.block_size,hi//s.block_size
        revisions=tuple(m.planning_block_versions.get((k,x,y),0)
            for k in range(first,first+3)
            for x in range(bounds[0][0],bounds[1][0]+1)
            for y in range(bounds[0][1],bounds[1][1]+1))
        observations=tuple(m.surface_observation.block_versions.get((x,y),0)
            for x in range(bounds[0][0],bounds[1][0]+1) for y in range(bounds[0][1],bounds[1][1]+1))
        return hash((tuple(bounds[0]),tuple(bounds[1]),first,revisions,observations)) & ((1<<52)-1)

    def _navigation_dependency(self, target, blockers):
        """Semantic local evidence, independent of hits, map versions and slice aliases."""
        m,s=self.map,self.map.settings
        generation=(m.revision,m.surface_observation.revision)
        if getattr(self,'_navigation_dependency_generation',None)!=generation:
            self._navigation_dependency_generation=generation
            self._navigation_dependency_cache={}
        cache_key=(tuple(target),tuple(tuple(p[:3]) for p in (blockers or ())))
        cached=self._navigation_dependency_cache.get(cache_key)
        if cached is not None:return cached
        points=[np.asarray(target,dtype=float)-[0.,0.,self.reference_height]]
        points.extend(np.asarray(p[:3],dtype=float) for p in (blockers or ()))
        states={}
        radius=s.robot_radius+s.safety_margin+.15
        span=math.ceil(radius/s.resolution)
        for point in points:
            x,y=map(int,m.indices(point))
            for dx in range(-span,span+1):
                for dy in range(-span,span+1):
                    if math.hypot(dx,dy)*s.resolution>radius+1e-7:continue
                    xy=(x+dx,y+dy)
                    key=(*xy,round(float(point[2]),2))
                    if key in states:continue
                    row=m.observed_at_height(xy,float(point[2])+s.minimum_clearance/2,
                                             ground_height=float(point[2]))
                    if row is None:states[key]=('unknown',);continue
                    states[key]=(bool(row['solid']),bool(row['unknown']),bool(row['measured']),
                        bool(row['g_mature']),int(row['g_surface_id']),
                        bool(0<=row['terrain_cost']<=20),bool(row['unknown_hard']),
                        bool(np.isfinite(row['C']) and row['C']-row['G']>=s.minimum_clearance))
        # Nearby newly confirmed supports can enable a new observer. Use the
        # existing spatial/height directory, rather than global/block versions.
        observers=set()
        for point in points:
            for _,_,_,stance,k in m.support_targets.candidates(point,point[2]-.16,point[2]+.16,
                                                              radius=2.,limit=100000):
                xy=tuple(map(int,m.indices(stance)))
                row=m.observed_at_height(xy,stance[2]+s.minimum_clearance/2,ground_height=stance[2])
                if row is not None:observers.add((*xy,int(row['g_surface_id'])))
        known=m.ground_band_obstacle(tuple(map(int,m.indices(points[0]))),float(points[0][2]))
        parking=m.frontier_index.observation_model.pose_search._arrival_stop(target,radius)[2]
        known=known or parking['reason'] in ('arrival_obstacle_footprint','arrival_unsafe_stop_area')
        result=dict(ready=True,reason='navigation_known_obstacle' if known else 'navigation_dependency',
                    evidence=hash((tuple(sorted(states.items())),tuple(sorted(observers)))) & ((1<<52)-1))
        self._navigation_dependency_cache[cache_key]=result
        return result

    def frontiers(self, buffer, version, start=None, minimum_distance=0., window_size=None,
                  query_budget=0., continuation=None, floor=None, geometry_only=False, platform_floor=None,
                  floor_selection=None, stair_heading=None, seek_ascent=False, review_remaining=None,
                  excluded_clusters=(),nearby_review=False,connected_platform=False):
        self.prepare(buffer, version)
        if isinstance(self.map,FixedLayerMap):
            ground=None if start is None else self._measured_ground(start)
            start_check = {}
            if ground is not None and (window_size is not None or continuation is not None or floor is not None):
                start_check=self._admission(start,floor=platform_floor,
                                            collect_blockers=platform_floor is None and
                                                (not geometry_only or continuation is not None))
            managed_cross=continuation is not None and floor_selection is not None and len(floor_selection)>4
            selection=(self.observation_poses,self._arrival_geometry,*floor_selection[:4]
                       ) if floor_selection is not None and not geometry_only else None
            main={}
            if ground is not None and selection is not None:
                layer,info=self.map.frontier_selection_layer(ground)
                main['selection_layer']=layer
                self.metadata['frontier_selection_slice']=dict(info,ground_height=float(ground[2]))
            policy={}
            if managed_cross and platform_floor is None:
                attempts,max_step,min_rise=floor_selection[4:]
                policy=dict(attempt_scope=('cross_layer',floor),max_attempts=attempts,
                            ascent_limits=(max_step,min_rise) if platform_floor is None else None)
            elif floor_selection is not None and len(floor_selection)>4:
                policy=dict(max_attempts=floor_selection[4])
            if seek_ascent:
                platform=None
                if connected_platform and ground is not None:
                    from .pct_platform_evidence import platform_evidence
                    platform=platform_evidence(self.map,ground,floor[1])
                attempts,max_step,min_rise=floor_selection[4:]
                selected=self._ascent_layer(ground,floor[0]+floor[1]+1e-7)
                exhausted=selected is None
                main['selection_layer']=selected if selected is not None else self.map.frontier_selection_layer(ground)[0]
                self.metadata['frontier_selection_slice'].update(selected=main['selection_layer'],
                    address_height=self.map.settings.origin_z+main['selection_layer']*self.map.settings.slice_dh,
                    reason='ascent_slices_exhausted' if exhausted else 'ascent_lookahead')
                result=self.map.frontier_index.query(ground,minimum_distance,window_size,query_budget,
                    floor_selection=selection,attempt_scope=('floor_ascent',floor),max_attempts=attempts,
                    ascent_limits=(max_step,min_rise),evaluate_observers=not exhausted,
                    exclude_platform=platform,**main)
                if exhausted:
                    result.update(clusters=[],query_pending=False,no_view_clusters=[],observer_timeout_clusters=[])
                result.update(upward_support_targets=[],support_query_pending=False,unknown_blockers=start_check.get('unknown_blockers',[]))
                if exhausted:
                    # Preserve the nearest failed cut's concrete footprint
                    # evidence instead of dropping it when the pass ends.
                    recorded=self._ascent_selection.get('blockers',{})
                    nearest=next((recorded[k] for k in sorted(k for k in recorded if k is not None)
                                  if recorded[k]),[])
                    result['unknown_blockers']=self.map.merge_unknown_blockers(
                        result['unknown_blockers']+nearest,ground)
                # Observer search yields independently of already measured
                # upward supports and the blockers those supports expose.
                if ground is not None:
                    views,blockers,pending=self._support_views(ground,minimum_distance,
                        minimum_height=floor[0]+floor[1]+1e-7,budget=query_budget or .10,global_search=True,
                        selection_layer=selected,allow_partial=True,tolerance=floor_selection[0],
                        exclude_platform=platform)
                    result['upward_support_targets']=views
                    result['support_progress_only']=bool(self.metadata.get('support_search',{}).get('progress_only_candidates'))
                    result['support_query_pending']=pending
                    result['query_pending'] |= pending and not views
                    result['unknown_blockers']=self.map.merge_unknown_blockers(result['unknown_blockers']+blockers,ground)
                    # Exhaustion is a search state, not a physical cut. Keep
                    # its live support evidence in this result without adding
                    # a None key to the integer-indexed cut history.
                    if selected is not None:
                        self._ascent_selection.setdefault('blockers',{})[selected]=result['unknown_blockers']
                return dict(result,version=version,map=self.metadata)
            if platform_floor is not None:
                scope=None
                identity=platform_floor
                if connected_platform and ground is not None and floor is not None:
                    from .pct_platform_evidence import platform_evidence
                    scope=platform_evidence(self.map,ground,floor[1])
                    if scope.band is not None:
                        low=min(identity[0]-identity[1],scope.band[0]-scope.band[1])
                        high=max(identity[0]+identity[1],scope.band[0]+scope.band[1])
                        platform_floor=((low+high)/2.,(high-low)/2.)
                    if (platform_floor[0]-platform_floor[1]>=identity[0]-identity[1]-1e-6 and
                            platform_floor[0]+platform_floor[1]<=identity[0]+identity[1]+1e-6):
                        scope=None
                # The connected G scope selects discovery tasks; it never
                # proves footprint reachability or replaces native A*.
                result=self.map.frontier_index.query(ground,minimum_distance,window_size,query_budget,
                    floor=platform_floor,floor_selection=selection,
                    prune_disconnected=scope is None and start_check.get('ready',False),fast=self.map.settings.fast_exploration,
                    max_attempts=2,ordinary_floor=False,platform_evidence=scope,floor_identity=identity,**main)
                if connected_platform:
                    result['platform_floor']=platform_floor
                    result['platform_source_count']=len(scope.members) if scope is not None else 0
                return dict(result,version=version,map=self.metadata)
            fast=self.map.settings.fast_exploration and floor is not None and continuation is None and not geometry_only
            result=self.map.frontier_index.query(ground,minimum_distance,window_size,query_budget,
                continuation,floor if continuation is None else None,(),
                evaluate_observers=not geometry_only,fast=fast,
                prune_disconnected=start_check.get('ready',False) and (floor is None or
                    abs(ground[2]-floor[0])<=floor[1]),
                floor_selection=selection,review_remaining=review_remaining,
                excluded_clusters=excluded_clusters,nearby_review=nearby_review,**policy,**main)
            result.update(upward_support_targets=[],unknown_blockers=start_check.get('unknown_blockers',[]))
            if ground is not None and continuation is not None:
                raised = floor is not None and ground[2] > floor[0] + floor[1] + 1e-7
                exhausted_frontiers = (not result['query_pending']
                                       and not any(c.get('observations') for c in result['clusters']))
                if raised or exhausted_frontiers:
                    views,blockers,pending=self._support_views(ground,minimum_distance,
                        minimum_height=continuation[1],budget=query_budget or .10,
                        global_search=window_size is None,allow_partial=True,
                        tolerance=floor_selection[0] if floor_selection is not None else .15)
                    result['upward_support_targets']=views
                    result['support_progress_only']=bool(self.metadata.get('support_search',{}).get('progress_only_candidates'))
                    result['query_pending'] |= pending and not views
                    result['unknown_blockers']=self.map.merge_unknown_blockers(
                        result['unknown_blockers']+blockers,ground)
            return dict(result,version=version,map=self.metadata)
        # Cache sparse target data with the native map version. No extra dense
        # map snapshot or alternate terrain planner is constructed.
        revision=getattr(self, 'geometry_revision', 0)
        if getattr(self, '_frontier_revision', None) != revision:
            started=time.monotonic()
            self._frontiers=extract_frontiers(self.planner,self.map.settings.step_max,self.map.settings.minimum_clearance)
            self._frontiers['extraction_ms']=1000*(time.monotonic()-started)
            self._frontier_revision = revision
        return dict(self._frontiers, version=version, map=self.metadata)

    def observation_poses(self, base, attitude, targets, stances=None, floor=None, ascent=None,
                          preferred=None, tolerance=.15, completed=(), minimum_gain=1,
                          max_results=3, motions=None, headings=None, version=None, diagnostics=False, purpose='arrival'):
        if version is not None:self.prepare(b'',version)
        if purpose=='navigation_candidates':
            return self.map.frontier_index.observation_model.pose_search.navigation_candidates(
                base,attitude,targets,floor,tolerance)
        return self.map.frontier_index.observation_model.pose_search.observation_poses(
            base,attitude,targets,stances,floor,ascent,preferred,tolerance,completed,
            minimum_gain,max_results,motions,headings,diagnostics,purpose)

    def _arrival_geometry(self, xyz, xy_tolerance):
        return self.map.frontier_index.observation_model.pose_search._arrival_geometry(xyz,xy_tolerance)

    def _arrival_area(self, xyz, xy_tolerance, heading=0.):
        return self.map.frontier_index.observation_model.pose_search._arrival_area(xyz,xy_tolerance,heading)

    def stair_review_points(self, buffer, version, base, heading):
        """Observation targets at the expected height of the next tread."""
        self.prepare(buffer, version)
        m, s = self.map, self.map.settings
        support=self._ground_support(base)
        if not support['ready']:return []
        reference = support['ground_z']
        start = np.asarray(base[:2], dtype=float)
        forward = np.array([math.cos(heading),math.sin(heading)])
        side = np.array([-forward[1],forward[0]])
        width = s.robot_radius+s.safety_margin
        min_rise,max_rise = s.surface_noise_tolerance+1e-7,min(.16,s.step_max)+1e-7
        cells = {}
        for d in np.arange(s.resolution,3*width+s.resolution*.5,s.resolution):
            for l in (0.,-width*.5,width*.5,-width,width):
                xy = tuple(m.indices(start+d*forward+l*side))
                if xy not in cells:
                    cells[xy]=(float(d),abs(l),[float(row['G']) for _,row in m.layers_at(*xy)
                                               if not row['unknown']])
        higher = [(d,l,h) for d,l,heights in cells.values() for h in heights
                  if min_rise<h-reference<=max_rise]
        search_range=(reference+min_rise,reference+max_rise)
        # Aiming at the middle of the search band does not assert a tread at
        # that height. Only actual returns may supply the next G.
        first,_,height = min(higher,default=(width,0.,sum(search_range)*.5))
        points = []
        for xy,(d,l,heights) in cells.items():
            if d<first-2*s.resolution:
                continue
            plausible = [h for h in heights if min_rise<h-reference<=2*max_rise]
            expected = min(plausible,key=lambda z:abs(z-height),default=sum(search_range)*.5)
            if (m.surface_relations.explains_step(xy,expected) or
                    m.surface_relations.fresh_clearance_barrier(xy,reference) is not None):
                continue
            point = (*m.position((0,*xy)),expected)
            points.append((abs(d-max(first,2.5*width))+l,point,not plausible))
        result=[]
        source=[(*map(int,m.indices(base)),support['surface_id'])] if support['ready'] else []
        for _,point,search in sorted(points)[:12]:
            if search:
                m.surface_observation.expect(point,sources=source,kind='search',height_range=search_range)
            result.append(list(point))
        return result

    def _support_views(self, ground, minimum_distance, minimum_height, budget=.10, global_search=False,
                       selection_layer=None,allow_partial=False,tolerance=.15,exclude_platform=None):
        """Prefer admitted stops; optionally nominate measured partial-route goals."""
        m,s=self.map,self.map.settings
        recovery=self._support_recovery()
        deadline=time.monotonic()+min(max(budget,.005),.10)
        low=max(minimum_height,ground[2]-s.surface_noise_tolerance)
        high=(ground[2]+min(.16,s.step_max)+1e-7 if selection_layer is None else
              s.origin_z+selection_layer*s.slice_dh-1e-7)
        radius=None if global_search else SUPPORT_SEARCH_RADIUS
        higher_surface = ground[2] + s.surface_noise_tolerance + 1e-7
        upward=m.support_targets.candidates(ground,max(low,higher_surface),high,minimum_distance,radius,
                                             prefer_ascent=selection_layer is not None)
        # Retain one finite candidate pass across map updates and timer ticks.
        # New geometry is checked when a candidate is visited; it must not
        # restart the cursor before the remaining candidates have had a turn.
        key=(selection_layer,round(minimum_height,3),global_search,tolerance,exclude_platform is not None)
        progress=self._support_passes.get(key)
        if (progress is None or progress['cursor']>=len(progress['candidates']) or
                math.dist(progress['anchor'][:2],ground[:2])>.25 or
                abs(progress['anchor'][2]-ground[2])>s.surface_noise_tolerance):
            progress=dict(anchor=tuple(ground),candidates=list(upward),cursor=0,rejections={},progress_candidates={},
                          continuous=set(),generated={tuple(row[3]) for row in upward})
            self._support_passes[key]=progress
            while len(self._support_passes)>16:self._support_passes.pop(next(iter(self._support_passes)))
        candidates=progress['candidates']
        views=[];rejections=progress['rejections'];checked=0;first_admitted=None
        while progress['cursor']<len(candidates):
            if checked and time.monotonic()>=deadline:break
            _,_,_,point,k=candidates[progress['cursor']]
            progress['cursor']+=1;checked+=1
            if exclude_platform is not None and exclude_platform.contains_ground(point):
                progress['progress_candidates'].pop(point,None);rejections.pop(point,None)
                continue
            if m.known_support_drop((k,*map(int,m.indices(point)))):
                progress['progress_candidates'].pop(point,None)
                continue
            if selection_layer is not None:
                row=m.observed_cell((selection_layer,*m.indices(point)))
                height_limit=s.surface_noise_tolerance if point in progress['continuous'] else 1e-5
                if row is None or row['solid'] or abs(float(row['G'])-point[2])>height_limit+1e-7:continue
            body=(*point[:2],point[2]+self.reference_height)
            _,_,stamp=self._arrival_geometry(body,tolerance)
            cache_key=point,tolerance
            cached=self._support_admissions.get(cache_key)
            if cached is None or cached[0]!=stamp:
                check=self._arrival_area(body,tolerance,None)
                self._support_admissions[cache_key]=(stamp,check)
                while len(self._support_admissions)>2048:
                    self._support_admissions.pop(next(iter(self._support_admissions)))
            else:check=cached[1]
            if not check['ready']:
                if s.continuous_stances and point not in progress['continuous']:
                    from .continuous_stances import PARKING_CONFLICTS,refine_stances
                    if check.get('reason') in PARKING_CONFLICTS:
                        extra=[]
                        for refined in refine_stances(m,point,self.reference_height):
                            if refined in progress['generated']:continue
                            if math.dist(refined[:2],ground[:2])<minimum_distance:continue
                            progress['generated'].add(refined);progress['continuous'].add(refined)
                            original=candidates[progress['cursor']-1]
                            extra.append((*original[:3],refined,k))
                        candidates[progress['cursor']:progress['cursor']]=extra
                requirement=recovery.requirement(body,tolerance) if allow_partial else None
                # A scan budget controls repeated scans, not whether A* may
                # prove a different safe intermediate stop. Keep those two
                # decisions separate; every partial route still passes the
                # common route, parking and unknown-opening admission below.
                progress_eligible=(requirement is not None and not requirement['unsafe'] and
                                   bool(requirement['missing']))
                repairable=progress_eligible and recovery.available(requirement['missing'])
                if requirement is not None:
                    check=dict(check,unsafe_cells=len(requirement['unsafe']),
                               recovery_eligible=repairable,
                               progress_eligible=progress_eligible,
                               recovery_reason='known_parking_conflict' if requirement['unsafe'] else
                                   'no_missing_requirement' if not requirement['missing'] else
                                   'missing_parking_evidence' if repairable else 'support_gap_exhausted')
                rejections[point]=(check.get('unsafe_cells',1000),check.get('unobserved_cells',1000),
                                   point,check)
                # This is a measured destination hint, not an admitted stop.
                # Let the common planner find a safe partial endpoint before
                # the missing footprint instead of requiring it before A*.
                if progress_eligible and check.get('unknown_blockers'):
                    row=m.observed_cell((k,*m.indices(point)))
                    if (row is not None and not row['unknown'] and not row['solid'] and
                            row['g_mature'] and 0<=row['terrain_cost']<=20 and
                            m.surface_observation.is_ground_source(tuple(m.indices(point)),int(row['g_surface_id']))):
                        progress['progress_candidates'][point]=stamp
                else:progress['progress_candidates'].pop(point,None)
                continue
            progress['progress_candidates'].pop(point,None)
            rejections.pop(point,None)
            if any(math.dist(point[:2],p[:2])<.30 for p in views):continue
            if first_admitted is None:first_admitted=progress['cursor']-1
            heading=math.atan2(point[1]-ground[1],point[0]-ground[0])
            views.append([*point,heading])
            if len(views)>=6:break
        pending=progress['cursor']<len(candidates)
        checked_total=progress['cursor']
        # Keep an admitted batch stable while C++ resumes its bounded route
        # attempts. Only passes containing no safe stance advance unconditionally.
        if first_admitted is not None:progress['cursor']=first_admitted
        # Keep the best rejected stopping footprint explainable in live status.
        # This is bounded local evidence, not another map snapshot or query.
        def rejection_score(row):
            unsafe,unobserved,point,check=row
            known_barrier=('obstacle' in check.get('reason','') or
                bool(check.get('unsafe_cells',0)))
            return (known_barrier,math.dist(point[:2],ground[:2]),unobserved,point)
        rejected=[]
        for _,_,point,check in sorted(rejections.values(),key=rejection_score)[:2]:
            columns=[]
            for target in check.get('unknown_blockers',())[:3]:
                xy=tuple(map(int,m.indices(target)))
                column=m.columns.get(xy)
                columns.append(dict(xy=list(xy),records=[] if column is None else [
                    dict(id=r.id,height=r.height,low=r.low,high=r.high,orientation=r.orientation,
                         mature=r.mature,last_seen=r.last_seen,footprint=r.footprint)
                    for r in column.values() if abs(r.height-point[2])<=s.step_max+s.surface_noise_tolerance]))
            rejected.append(dict(point=list(point),reason=check.get('reason','stopping_check_rejected'),
                unobserved_cells=check.get('unobserved_cells'),unsafe_cells=check.get('unsafe_cells'),
                recovery_eligible=check.get('recovery_eligible',False),
                recovery_reason=check.get('recovery_reason','not_a_progress_hint'),columns=columns))
        self.metadata['support_search']=dict(reference=list(map(float,ground)),candidates=len(candidates),
            admitted=len(views),pending=pending,checked=checked_total,batch_checked=checked,rejected=rejected,
            continuous_candidates=len(progress['continuous']),xy_tolerance=tolerance,
            gap_regions=len(recovery.entries),exhausted_gap_regions=sum(
                e['failures']>=2 for e in recovery.entries.values()))
        # Recover one concrete rejected support at a time. Combining all
        # footprints and keeping the nearest gaps can select unrelated walls.
        repairable=[r for r in rejections.values() if r[3].get('unknown_blockers') and
                    not rejection_score(r)[0] and r[3].get('recovery_eligible',True)]
        best=next((r for r in sorted(repairable,key=rejection_score)
                   if not allow_partial or recovery.available(recovery.requirement(
                       (*r[2][:2],r[2][2]+self.reference_height),tolerance)['missing'])),None)
        focused=list(best[3].get('unknown_blockers',())) if best else []
        if allow_partial and not views and not pending:
            for point,stamp in progress['progress_candidates'].items():
                if self._arrival_geometry((*point[:2],point[2]+self.reference_height),tolerance)[2]!=stamp:continue
                if recovery.known_drop((*point[:2],point[2]+self.reference_height)):continue
                requirement=recovery.requirement((*point[:2],point[2]+self.reference_height),tolerance)
                if requirement['unsafe'] or not requirement['missing']:continue
                if any(math.dist(point[:2],p[:2])<.30 for p in views):continue
                views.append([*point,math.atan2(point[1]-ground[1],point[0]-ground[0])])
                if len(views)>=6:break
            self.metadata['support_search']['progress_only_candidates']=len(views)
        return views,m.merge_unknown_blockers(focused,ground),pending

    def _support_recovery(self):
        from .support_recovery import SupportRecovery
        state=getattr(self,'_support_recovery_state',None)
        if state is None or state.map is not self.map:
            state=self._support_recovery_state=SupportRecovery(self)
        return state

    def complete_observation(self, buffer, version, cluster_id, revision, point):
        self.prepare(buffer,version)
        self.map.frontier_index.complete(cluster_id,revision,point)

    def refresh_frontier_displays(self, version, groups):
        """Filter selected marker snapshots against current unknown members."""
        self.prepare(b'',version)
        index=self.map.frontier_index;noise=self.map.settings.surface_noise_tolerance+1e-7
        result=[]
        for cid,points in groups:
            cluster=index.clusters.get(cid)
            members=cluster['members'] if cluster is not None else ()
            columns={}
            for key in members:columns.setdefault(key[1:3],[]).append(key)
            result.append([list(point) for point in points if any(
                abs(index.nodes[key].height-point[2])<=noise and
                not self.map.frontier_observed(key[0],key[1:3])
                for key in columns.get(tuple(map(int,self.map.indices(point))),()))])
        return result

    def _retry_floor_attempt(self, cid, xyz, yaw):
        """Only the same dispatched destination may reuse its physical scope."""
        index=self.map.frontier_index;model=index.observation_model
        saved=model.dispatched_attempt
        if saved is None or model.dispatched_view_key!=(cid,tuple(xyz),yaw):return None
        remaining=index.remaining_floor_members(saved.members)
        local=index.remaining_floor_members({k:saved.members[k] for k in saved.local if k in saved.members})
        return replace(saved,members={k:index.nodes[k] for k in remaining},local=local)

    def _floor_candidate_view(self, version, cid, xyz, ground, yaw, require_visibility=False):
        """Validate the proposal's physical scope, independently of query cursors."""
        index=self.map.frontier_index;model=index.observation_model
        saved=model.preview_attempts.get((version,cid,tuple(xyz),yaw))
        if saved is None:
            saved=next((attempt for key,attempt in reversed(model.preview_attempts.items())
                        if key[1:]==(cid,tuple(xyz),yaw)),None)
        if saved is None:saved=self._retry_floor_attempt(cid,xyz,yaw)
        if saved is not None:
            members=index.remaining_floor_members({k:saved.members[k] for k in saved.local
                                                   if k in saved.members})
            fast=saved.fast
        elif index.floor_query is not None and cid in index.floor_query_members:
            members={k for k in index.floor_query_members[cid] if k in index.nodes}
            fast=index.floor_query[2]
        else:
            # A missing proposal context says nothing about physical visibility.
            # Let the scheduler rediscover it instead of rejecting the station.
            return dict(ready=False,reason='floor_candidate_context_missing',gain=0)
        if not members:return dict(ready=False,reason='frontier_resolved',gain=0)
        gain=0
        if fast or require_visibility:
            # Dispatch commits only the members visible from this pose. Test
            # that same promise here: an unseen new member must not reopen a
            # station that already failed all of its actually visible members.
            members,gain=model.floor_view(members,ground,yaw)
            if gain<1:return dict(ready=False,reason='no_visible_frontier',gain=gain)
        if index.failed_floor_stance(members,ground):
            return dict(ready=False,reason='failed_observation_station',gain=0)
        return dict(ready=True,reason='ready' if require_visibility else 'available',gain=gain)

    def observation_task(self, buffer, version, operation, cid, xyz, yaw, half_angle, blockers=None):
        self.prepare(buffer,version)
        if operation=='floor_approach_arrived':
            moved=bool(blockers and math.dist(xyz[:2],blockers[0][:2])>=max(half_angle,1e-6))
            safe=moved and self._admission(xyz)['ready']
            cluster=self.map.frontier_index.task_cluster(cid)
            if safe and cluster is not None and self.map.frontier_index.failed_floor_stance(
                    cluster['members'],self._measured_ground(xyz)):
                return dict(ready=False,reason='approach_repeats_failed_station',retry_records=0)
            removed=self.map.frontier_index.retry_after_approach(cid) if safe else 0
            return dict(ready=safe,reason='approach_observation_retry' if safe else 'approach_no_safe_progress',
                        retry_records=removed)
        if operation.startswith('support_recovery_'):
            state=self._support_recovery()
            if operation=='support_recovery_permit':
                if not blockers or len(blockers)<2:return dict(ready=False,reason='support_progress_unavailable')
                return state.permit(xyz,blockers[0],blockers[1],blockers[2:])
            points=state.points(xyz,blockers)
            if operation=='support_recovery_begin':
                if state.known_drop(xyz):return dict(ready=False,reason='support_known_drop')
                if not state.available(points):return dict(ready=False,reason='support_gap_exhausted')
                if points:state.begin(points)
                return dict(ready=True,reason='support_gap_tracked')
            if operation=='support_recovery_available':
                if state.known_drop(xyz):return dict(ready=False,reason='support_known_drop')
                if self._arrival_area(xyz,.15,None)['ready']:
                    return dict(ready=True,reason='support_parking_ready')
                return dict(ready=state.available(points),reason='support_gap_availability')
            if operation=='support_recovery_note' and self._arrival_area(xyz,.15,None)['ready']:
                return dict(ready=True,reason='support_parking_ready',no_progress=0)
            if operation in ('support_recovery_note','support_recovery_defer'):
                return state.note(points,exhausted=operation=='support_recovery_defer')
            raise ValueError('invalid support recovery operation')
        if operation=='refresh_ascent_search':
            self._ascent_selection=None
            self._support_passes.clear();self._support_admissions.clear()
            return dict(ready=True,reason='ascent_search_refreshed')
        if operation=='advance_ascent_slice':
            selection=self._ascent_selection
            if selection is None or selection['selected'] is None:
                return dict(ready=False,reason='ascent_slices_exhausted')
            selection['failed'].add(selection['selected'])
            selection.setdefault('failed_stamps',{})[selection['selected']]=self._ascent_stamp(selection['selected'])
            remaining=[k for k in selection['layers'] if k not in selection['failed']]
            return dict(ready=bool(remaining),reason='try_next_ascent_slice' if remaining else 'ascent_slices_exhausted',
                        rejected=sorted(selection['failed']))
        model=self.map.frontier_index.observation_model
        ground=np.asarray(xyz,dtype=float)-[0,0,self.reference_height]
        if operation in ('begin','begin_flat','begin_floor','begin_forward','floor_attempt',
                         'floor_recovery_attempt','floor_view_available','validate_fast_view','floor_execution_failed',
                         'arm','arm_scan','finish'):
            # A crouched or pitched body is not a new support surface. Use
            # the same measured G as scheduling; arrival still validates the
            # stopping footprint, blind area and visibility independently.
            ground=self._measured_ground(xyz)
        if operation=='floor_work_available':
            actual=self._measured_ground(np.asarray(xyz)+[0.,0.,self.reference_height])
            layer,_=self.map.frontier_selection_layer(actual)
            pending=self.map.frontier_index.floor_work_available((float(xyz[2]),half_angle),layer)
            return dict(ready=pending,reason='floor_work_available' if pending else 'floor_work_unchanged')
        if operation=='floor_task_pending':
            attempt=model.task.get('floor_attempt') if model.task else model.floor_attempt or model.dispatched_attempt
            if attempt is None or attempt.cluster!=cid:
                return dict(ready=True,reason='frontier_task_untracked')
            pending=bool(self.map.frontier_index.remaining_floor_members(attempt.members))
            if not pending:
                self.map.frontier_index.settle_floor_attempt(attempt,False,sufficient_progress=True)
                model.floor_attempt=None
            return dict(ready=pending,reason='frontier_task_pending' if pending else 'frontier_resolved_in_transit')
        if operation=='enter_frontier_floor':
            evidence=self.map.surface_observation
            new=evidence.enter_frontier_floor(xyz,half_angle)  # xyz already contains measured ground height.
            return dict(ready=True,reason='frontier_floor_entered' if new else 'frontier_floor_revisited',
                        **evidence.status())
        if operation=='stair_heading':
            return dict(ready=True,reason='route_heading',yaw=float(yaw))

        if operation=='observe_height':
            support=self._ground_support(xyz)
            evidence=self.map.surface_observation
            if not support['ready']:
                return dict(ready=False,reason='height_support_unobserved',**evidence.status())
            ground[2]=support['ground_z']
            result=evidence.visit_height(ground)
            return dict(result,ready=result['triggered'])
        if operation=='arrival_area':
            return self._arrival_area(xyz,half_angle,yaw)
        if operation=='navigation_arrival':
            s=self.map.settings
            return model.pose_search._arrival_stop(xyz,s.robot_radius+s.safety_margin+half_angle)[2]
        if operation=='navigation_dependency':
            return self._navigation_dependency(xyz,blockers)
        if operation.startswith('floor_retire:pct_partial_'):
            reason=operation.split(':',1)[1]
            count=self.map.frontier_index.retire_floor_route(cid,reason)
            return dict(ready=reason in {'pct_partial_goal_known_obstacle','pct_partial_known_barrier',
                                       'pct_partial_without_unknown_evidence','pct_partial_unknown_gap_insufficient'},
                        reason='floor_route_retired' if count else 'floor_route_already_changed',
                        retired_members=count)
        if operation=='floor_comparison_reset':
            self.map.frontier_index.floor_comparison_reopened.clear()
            for search in self.map.frontier_index.floor_view_searches.values():
                search.compared_poses.clear()
            return dict(ready=True,reason=operation)
        if operation=='floor_comparison_refresh':
            pending=self.map.frontier_index.floor_comparison_reopened
            reopened=sorted(pending)
            pending.clear()
            return dict(ready=True,reason=operation,reopened_clusters=reopened)
        if operation=='floor_compare_exclude':
            search=self.map.frontier_index.floor_view_searches.get(cid)
            if search is not None:search.compared_poses.add(tuple(ground))
            return dict(ready=search is not None,reason=operation)
        if operation=='floor_preview_attempt':
            # A global comparison query can replace the local query cursor.
            # Preserve each proposal's task snapshot without arming it.
            index=self.map.frontier_index
            scope=model.preview_scopes.get(cid)
            members=index.floor_query_members.get(cid)
            if scope is not None and scope[0] is index.floor_query and scope[1] is members:
                attempt=scope[2]
            else:
                attempt=index.begin_floor_attempt(cid)
                if attempt is not None:
                    model.preview_scopes[cid]=(index.floor_query,members,attempt)
                    while len(model.preview_scopes)>256:model.preview_scopes.pop(next(iter(model.preview_scopes)))
            if attempt is not None:
                key=(version,cid,tuple(xyz),yaw)
                model.preview_attempts[key]=attempt
                while len(model.preview_attempts)>self.map.settings.floor_preview_cache_size:
                    model.preview_attempts.popitem(last=False)
            return dict(ready=attempt is not None,reason='floor_attempt_previewed')
        if operation=='floor_compare_view':
            # Preview another already generated direction without rejecting a
            # feasible long route or consuming a floor observation attempt.
            index=self.map.frontier_index
            search=index.floor_view_searches.get(cid)
            if search is None or not search.direction_poses or not blockers:
                return dict(ready=False,reason='no_comparison_direction')
            deadline=time.monotonic()+max(0.,half_angle)
            target=np.asarray(blockers[0][:3],dtype=float)
            excluded={tuple(row[:3]) for row in blockers[1:]}
            targets=np.asarray(list(dict.fromkeys(
                (*self.map.position(key[:3]),index.nodes[key].height)
                for key in search.members if key in index.nodes)),dtype=float).reshape(-1,3)
            # The dispatched target must stay visible even if the full
            # cluster's geometric representative lies behind an obstacle.
            targets=np.vstack((target,targets))
            targets=np.unique(targets,axis=0)
            for pose in search.direction_poses:
                if time.monotonic()>=deadline:break
                if pose in excluded or pose in search.rejected:continue
                body=np.asarray((*pose[:2],pose[2]+self.reference_height))
                found=self.observation_poses(xyz,(0.,0.,yaw),targets,
                    stances=[(body,0,True)],tolerance=search.tolerance,max_results=1)
                view=found['views'].get(tuple(body))
                if view is None or not np.any(np.all(np.abs(view['visible_targets']-target)<=1e-7,axis=1)):
                    continue
                score=dict(band_score=list(search.band_scores[pose])) if search.band_search else {}
                return dict(ready=True,reason='floor_comparison_view',region=list(pose),
                            yaw=float(view['yaw']),gain=int(view['gain']),**score)
            return dict(ready=False,reason='no_comparison_direction')
        if operation=='blocker_available':
            ready=model.blocker_review.available(ground)
            return dict(ready=ready,reason='blocker_review_available' if ready else 'blocker_already_reviewed')
        if operation=='begin_blocker_review':
            return model.blocker_review.begin(blockers or ())
        if operation=='arm_blocker_review':return model.blocker_review.arm()
        if operation=='blocker_review_progress':return model.blocker_review.progress()
        if operation=='finish_blocker_review':
            result=model.blocker_review.finish()
            # A fresh, matched return can repair an arrival footprint without
            # changing its G value or SupportTargets revision. Recheck cuts
            # on actual target evidence, never on an empty completed turn.
            if result.get('fresh') and result.get('gain',0)>0:
                self._ascent_selection=None
                self._support_passes.clear()
            return result
        if operation in ('blocker_pending','blocker_state'):
            status=model.blocker_review._target_status(ground)
            if status['resolved']:
                return dict(status,ready=False,reason='blocker_known_obstacle'
                            if status['resolution_reason']=='known_obstacle' else 'blocker_resolved')
            available=model.blocker_review.available(ground)
            if operation=='blocker_pending' and not available:
                return dict(ready=False,reason='blocker_already_reviewed')
            # Candidate generation is a scheduling filter, not proof that the
            # original parking requirement has been met. Keep explicit gaps.
            return dict(status,ready=True,
                        reason='observation_pending' if available else 'blocker_review_exhausted')
        if operation in ('floor_reject_view','floor_reject_view_timeout'):
            ready=self.map.frontier_index.reject_floor_view(cid,xyz,operation.endswith('_timeout'),blockers or (),half_angle)
            return dict(ready=ready,reason=operation)
        if operation=='floor_reject_route':
            origin=blockers[0][:3] if blockers else xyz
            ready=self.map.frontier_index.reject_floor_route(cid,
                np.asarray(xyz)-[0.,0.,self.reference_height],origin)
            return dict(ready=ready,reason='floor_station_route_deferred')
        if operation=='stair_step_progress':
            views,_,pending=self._support_views(ground,.25,ground[2]+.005)
            return dict(ready=bool(views),reason='upward_support_ready' if views else
                        'support_search_pending' if pending else 'support_unobserved')
        if operation=='arm_stair_view':
            m,s=self.map,self.map.settings
            ground=self._measured_ground(xyz)
            forward=np.array([math.cos(yaw),math.sin(yaw)])
            side=np.array([-forward[1],forward[0]])
            width=s.robot_radius+s.safety_margin
            lateral=np.arange(-width,width+s.resolution*.5,s.resolution)
            if half_angle:
                lateral=lateral[lateral*math.copysign(1.,half_angle)>=-.5*s.resolution]
            cells={tuple(m.indices(ground[:2]+distance*forward+offset*side))
                   for distance in np.arange(s.resolution,3*width+s.resolution*.5,s.resolution)
                   for offset in lateral}
            limit=min(.16,s.step_max)+1e-7
            next_tread={xy:tuple(r.height for r in m.surface_observation.observed(xy,kind='ground')
                                if s.surface_noise_tolerance<r.height-ground[2]<=limit) for xy in cells}
            targets={xy:heights for xy,heights in next_tread.items() if heights}
            self.stair_view=(m.integrated_serial,ground[2],targets or dict.fromkeys(cells,()))
            return dict(ready=True,reason='stair_view_armed')
        if operation=='stair_view_progress':
            if not hasattr(self,'stair_view'):
                return dict(ready=False,reason='stair_view_not_armed')
            serial, height, targets = self.stair_view
            m,s = self.map,self.map.settings
            fresh=any(any(abs(record.height-expected)<=s.surface_noise_tolerance for expected in heights)
                      if heights else -s.surface_noise_tolerance<=record.height-height<=min(.16,s.step_max)+s.surface_noise_tolerance
                      for xy,heights in targets.items()
                      for record in m.surface_observation.observed(xy,after=serial,kind='ground'))
            return dict(ready=fresh,fresh=fresh,
                        reason='stair_view_observed' if fresh else 'stair_view_no_local_returns')
        if operation=='floor_view_available':
            return self._floor_candidate_view(version,cid,xyz,ground,yaw)
        if operation in ('floor_attempt','floor_recovery_attempt'):
            attempt=model.floor_attempt
            if operation=='floor_attempt' or attempt is None or attempt.cluster!=cid:
                attempt=model.preview_attempts.pop((version,cid,tuple(xyz),yaw),None)
                if attempt is None:
                    old=next((key for key in reversed(model.preview_attempts)
                              if key[1:]==(cid,tuple(xyz),yaw)),None)
                    if old is not None:
                        saved=model.preview_attempts.pop(old)
                        index=self.map.frontier_index
                        remaining=index.remaining_floor_members(saved.members)
                        local=index.remaining_floor_members({k:saved.members[k] for k in saved.local
                                                             if k in saved.members})
                        if local:
                            attempt=replace(saved,members={k:index.nodes[k] for k in remaining},local=local)
                if attempt is None:attempt=self._retry_floor_attempt(cid,xyz,yaw)
                if attempt is None:attempt=self.map.frontier_index.begin_floor_attempt(cid)
            model.preview_attempts.clear()
            model.preview_scopes.clear()
            self.map.frontier_index.clear_floor_view_search(cid)
            if operation=='floor_attempt' and attempt is not None and attempt.fast:
                visible,_=model.floor_view(attempt.local,ground,yaw)
                attempt=replace(attempt,local=visible)
            if attempt is not None:
                # Pin only the physical members this dispatched view promised,
                # preserving boundary/source identities across split/relabel.
                members={k:attempt.members[k] for k in attempt.local if k in attempt.members}
                attempt=replace(attempt,members=members,local=set(members),planned_pose=tuple(ground))
                index=self.map.frontier_index
                if index.failed_floor_stance(members,ground):
                    return dict(ready=False,reason='failed_observation_station',floor_attempt='unchanged')
                attempt=replace(attempt,failures=max(attempt.failures,
                    index.probe_failure_count(members,attempt.floor,attempt.max_attempts)))
            model.floor_attempt=model.dispatched_attempt=attempt
            model.dispatched_view_key=(cid,tuple(xyz),yaw) if attempt is not None else None
            model.resolved_dispatch=None
            return dict(ready=attempt is not None and bool(attempt.local),reason='floor_attempt_recorded')
        if operation=='validate_fast_view':
            return self._floor_candidate_view(version,cid,xyz,ground,yaw,require_visibility=True)
        if operation=='floor_execution_failed':
            attempt=model.task.get('floor_attempt') if model.task is not None else model.floor_attempt
            outcome=(self.map.frontier_index.settle_floor_attempt(attempt,True,tuple(ground))
                     if attempt is not None and attempt.cluster==cid else 'untracked')
            return dict(ready=outcome in ('first_no_progress','deferred','blacklisted','cluster_changed'),
                        reason=operation,floor_attempt=outcome)
        if operation in ('floor_no_observation','floor_observer_timeout','floor_disconnected','floor_route_timeout',
                         'floor_no_route','floor_missing_connection','floor_known_barrier','floor_missing_observation',
                         'floor_view_occluded'):
            index=self.map.frontier_index
            attempt=model.floor_attempt
            if attempt is not None and attempt.cluster==cid:
                model.floor_attempt=None
            else:
                attempt=index.begin_floor_attempt(cid)
            outcome=index.settle_floor_attempt(attempt,True,tuple(ground) if half_angle>0. else None,
                                               failure_reason=operation)
            return dict(ready=outcome in ('first_no_progress','deferred','blacklisted','review_timed_out'),
                        reason=operation,floor_attempt=outcome)
        if operation=='begin':return model.begin(cid,ground)
        if operation in ('begin_flat','begin_floor'):
            return model.begin(cid,ground,half_angle=half_angle,current_yaw=yaw,
                               floor_retry=operation=='begin_floor')
        if operation=='begin_forward':
            tracked=model.floor_attempt is not None and model.floor_attempt.cluster==cid
            return model.begin(cid,ground,yaw,half_angle,floor_retry=tracked)
        if operation in ('cancel','cancel_recovery_view'):
            model.task=None
            if operation=='cancel':
                model.floor_attempt=model.dispatched_attempt=model.resolved_dispatch=None
                model.dispatched_view_key=None
            return dict(ready=True,reason='cancelled')
        if operation=='arm':return dict(ready=model.arm(ground,yaw),reason='armed')
        if operation=='arm_scan':return dict(ready=model.arm_scan(ground),reason='armed')
        if operation=='progress':return model.progress()
        if operation=='finish':
            return model.finish(ground,yaw,half_angle) or dict(ready=False,reason='completed',floor_attempt=None)
        raise ValueError('invalid_observation_operation')

    def plan_surface(self, buffer, version, start, target, floor=None):
        return self.plan(buffer,version,start,target,floor,goal_height_tolerance=.02)

    def _startup_escape(self,start,target,options,metadata):
        """Authorize a bounded local SCAN attempt, never a PCT support route.

        Stable contacts are transient origin evidence. Missing cells stay
        missing; SCAN must generate/execute its own collision-checked motion.
        """
        check=dict(ready=False,reason='startup_contact_evidence_invalid',path_validated=False)
        metadata['startup_escape']=check
        contacts=np.asarray(options.get('startup_contacts',()),dtype=float)
        a,b=np.asarray(start,float),np.asarray(target,float)
        if contacts.shape!=(4,3) or not np.isfinite(contacts).all():return False
        g=float(np.median(contacts[:,2]))
        if (np.ptp(contacts[:,2])>.05 or np.max(np.linalg.norm(contacts[:,:2]-a[:2],axis=1))>.75 or
                not .20<=a[2]-g<=.65):return False
        if metadata['start_check'].get('reason') not in ('no_ground_sample','unknown_footprint'):
            check['reason']='startup_origin_not_blind';return False
        length=float(np.linalg.norm(b[:2]-a[:2]))
        if not .25<=length<=2. or abs(b[2]-self.reference_height-g)>.05+1e-7:
            check['reason']='startup_target_outside_local_level';return False
        pose_search=self.map.frontier_index.observation_model.pose_search
        tolerance=float(options.get('xy_tolerance',.15))
        radius=self.map.settings.robot_radius+self.map.settings.safety_margin+tolerance
        parking=pose_search._arrival_stop(b,radius)[2]
        metadata['target_parking']=parking
        if not parking['ready']:
            check['reason']='startup_target_'+parking['reason'];return False
        if options.get('stop_validator') is not None and not options['stop_validator'](tuple(b)):
            check['reason']='startup_stop_constraint';return False
        from .navigation_evidence import footprint_status
        m=self.map;layer=math.floor((g-m.settings.origin_z)/m.settings.slice_dh)+1
        cells=set();missing=0
        for t in np.linspace(0.,1.,int(math.ceil(length/.05))+1):
            body=a+t*(b-a)
            for x,y,_ in m.footprint_cells(body,radius):cells.add((x,y))
        for xy in cells:
            state,row=footprint_status(m,layer,xy,g)
            if m.ground_band_obstacle(xy,g) or state=='unsafe':
                check.update(reason='startup_known_corridor_conflict',conflict=list(xy));return False
            if state=='missing':
                if np.linalg.norm(np.asarray(m.position((layer,*xy)))-a[:2])>1.25:
                    check['reason']='startup_missing_outside_blind_region';return False
                missing+=1
            elif abs(float(row['G'])-g)>.05+1e-7 or row['passage_cost']>=50:
                check.update(reason='startup_known_corridor_conflict',conflict=list(xy));return False
        check.update(ready=True,reason='startup_scan_local_escape',contact_ground=g,
                     missing_cells=missing,max_distance=2.,blind_radius=1.25)
        metadata.update(path_validated=False,execution_mode='scan_startup_escape')
        return True

    def plan_navigation(self,buffer,version,start,target,options=None):
        """Sole task-navigation entry: complete first, then maximum safe progress.

        Task constraints filter candidate stops inside the native selection,
        not after a single provisional endpoint has already been chosen.
        """
        options=dict(options or {})
        # Ordinary observation navigation must name a genuinely admitted
        # stance. Missing viewpoints never become frontier-center goals.
        if options.get('require_observation'):
            self.prepare(buffer,version)
            heading=options.get('heading')
            if heading is None:heading=math.atan2(target[1]-start[1],target[0]-start[0])
            arrival=self._arrival_area(target,float(options.get('xy_tolerance',.15)),heading)
            if not arrival['ready']:
                return 'observation_target_unqualified',[],dict(arrival_area=arrival,
                    navigation_outcome='blocked',final_target=list(target))
        reason,route,metadata=self.plan(buffer,version,start,target,options.get('floor'),
            goal_height_tolerance=.02,collect_blockers=True,dense=True,
            budget=options.get('budget'),allow_partial=bool(options.get('allow_partial',True)),
            minimum_stop_ground=options.get('minimum_stop_ground'),navigation_options=options)
        if reason=='pct_partial_route' and metadata.get('anchor_search',{}).get('timed_out'):
            # A compute deadline is not proof that complete navigation failed
            # because of unknown space. Retry rather than dispatch a prefix.
            reason='pct_planning_timeout';route=[]
            metadata.update(partial=False,partial_candidate_rejected=True)
        if reason=='pct_partial_route':
            from .partial_progress import admit_partial
            permission=admit_partial(self,start,target,route,metadata,options)
            metadata['partial_admission']=permission
            if not permission['ready']:
                metadata.update(partial=False,partial_candidate_rejected=True,unknown_blockers=[])
                reason='pct_'+permission['reason'];route=[]
                if (permission['reason']=='partial_without_unknown_evidence' and
                        metadata.get('anchor_search',{}).get('timed_out')):reason='pct_planning_timeout'
            else:metadata['unknown_blockers']=permission['unknown_blockers']
        if (reason=='pct_unsafe_start' and options.get('startup_contacts') and
                self._startup_escape(start,target,options,metadata)):
            reason,route='pct_startup_escape',[list(target)]
        parking=metadata.get('target_parking',{})
        if reason!='ok' and not metadata.get('partial_candidate_rejected') and not parking.get('ready',True):
            metadata['unknown_blockers']=self.map.merge_unknown_blockers(
                list(metadata.get('unknown_blockers',[]))+list(parking.get('unknown_blockers',[])),start)
        arrival=metadata.get('arrival_area',{})
        if reason!='ok' and not metadata.get('partial_candidate_rejected') and not arrival.get('ready',True):
            metadata['unknown_blockers']=self.map.merge_unknown_blockers(
                list(metadata.get('unknown_blockers',[]))+list(arrival.get('unknown_blockers',[])),start)
        if not route and reason!='pct_planning_timeout' and not metadata.get('partial_candidate_rejected') and metadata.get('complete_rejection'):
            reason=metadata['complete_rejection']
        outcome='start_recovery' if reason=='pct_startup_escape' else 'complete' if reason=='ok' else 'partial' if reason=='pct_partial_route' else (
            'invalid_start' if reason=='pct_unsafe_start' else
            'retry' if reason in ('pct_planning_timeout','pct_backend_unavailable') else 'blocked')
        metadata.update(navigation_interface='complete_then_maximum_progress',navigation_outcome=outcome,
                        final_target=list(target),segment_target=route[-1] if route else None)
        return reason,route,metadata

    def plan_surface_with_blockers(self, buffer, version, start, target, floor=None):
        return self.plan(buffer,version,start,target,floor,goal_height_tolerance=.02,collect_blockers=True)

    def plan_stair_surface(self, buffer, version, start, target, floor=None):
        return self.plan(buffer,version,start,target,floor,goal_height_tolerance=.02,
                         collect_blockers=True,dense=True)

    def plan_review_surface(self, buffer, version, start, target, floor, budget):
        return self.plan(buffer,version,start,target,floor,goal_height_tolerance=.02,
                         collect_blockers=True,budget=budget)

    def plan_progress_surface(self,buffer,version,start,target,floor=None,budget=None,minimum_stop_ground=None):
        return self.plan(buffer,version,start,target,floor,goal_height_tolerance=.02,
                         collect_blockers=True,dense=True,budget=budget,allow_partial=True,
                         minimum_stop_ground=minimum_stop_ground)

    def commit_progress_surface(self,buffer,version,target,endpoint,floor=None):
        self.prepare(buffer,version)
        ground_target=np.asarray(target,dtype=float).copy()
        ground_endpoint=np.asarray(endpoint,dtype=float).copy()
        ground_target[2]-=self.reference_height
        ground_endpoint[2]-=self.reference_height
        search=self.map.frontier_index.observation_model.pose_search
        _,_,revision=search._arrival_geometry(endpoint,.15)
        self.planner.commit_progress(ground_target,ground_endpoint,floor,revision)
        return True

    def plan_approach_surface(self,buffer,version,start,target,floor=None,budget=None,minimum_stop_ground=None):
        return self.plan(buffer,version,start,target,floor,goal_height_tolerance=.02,
                         collect_blockers=True,dense=True,budget=budget,allow_partial=True,accept_goal=False,
                         minimum_stop_ground=minimum_stop_ground)

    def plan(self, buffer, version, start, target, floor=None, *, goal_height_tolerance=None,
             collect_blockers=False, dense=False, budget=None,allow_partial=False,accept_goal=True,
             minimum_stop_ground=None,navigation_options=None):
        deadline=None if budget is None else time.monotonic()+max(0.,budget)
        self.prepare(buffer, version)
        start_check=self._admission(start,floor=floor,collect_blockers=collect_blockers)
        goal_check=self._admission(target,floor=floor,height_tolerance=goal_height_tolerance,
                                   collect_blockers=collect_blockers)
        metadata=dict(self.metadata,start_check=start_check,goal_check=goal_check,
                      robot_reference_height=self.reference_height)
        if not start_check['ready']:
            if collect_blockers: metadata['unknown_blockers'] = start_check.get('unknown_blockers', [])
            return ('pct_route_outside_current_floor' if start_check['reason']=='surface_outside_current_floor'
                    else 'pct_unsafe_start'), [], metadata
        if not goal_check['ready'] and not allow_partial:
            if collect_blockers: metadata['unknown_blockers'] = goal_check.get('unknown_blockers', [])
            return ('pct_route_outside_current_floor' if goal_check['reason']=='surface_outside_current_floor'
                    else 'pct_unsafe_goal'), [], metadata
        ground_start = np.asarray(start, dtype=float).copy()
        ground_goal = np.asarray(target, dtype=float).copy()
        ground_start[2] -= self.reference_height
        ground_goal[2] -= self.reference_height
        options=navigation_options or {}
        tolerance=float(options.get('xy_tolerance',.15))
        continuous=bool(self.map.settings.continuous_stances and
            np.linalg.norm(np.asarray(self.map.position((0,*self.map.indices(ground_goal))))-ground_goal[:2])>1e-7)
        def stopping(point,complete=False):
            body=(*point[:2],point[2]+self.reference_height)
            search=self.map.frontier_index.observation_model.pose_search
            _,_,revision=search._arrival_geometry(body,tolerance)
            radius=self.map.settings.robot_radius+self.map.settings.safety_margin+tolerance
            result=search._arrival_stop(body,radius)[2]
            if result['ready'] and options.get('stop_validator') is not None:
                if not options['stop_validator'](body):
                    result=dict(result,ready=False,reason='navigation_stop_constraint')
            if result['ready'] and not complete and options.get('partial_stop_validator') is not None:
                if not options['partial_stop_validator'](body):
                    result=dict(result,ready=False,reason='partial_stop_constraint')
            if complete:metadata['target_parking']=result
            return result['ready'],revision
        def complete_check(points):
            body=np.asarray(points[-1],float).copy();body[2]+=self.reference_height-.5
            if continuous:
                from .continuous_stances import terminal_connection
                endpoint=body-[0.,0.,self.reference_height]
                if not terminal_connection(self.map,endpoint,ground_goal,floor):
                    metadata['complete_rejection']='continuous_terminal_connection'
                    return False
                body=np.asarray(target,float).copy()
            ready,_=stopping(body-[0.,0.,self.reference_height],complete=True)
            result=dict(ready=ready,reason='navigation_parking_ready' if ready else 'navigation_stop_constraint')
            if ready and options.get('require_observation',False):
                heading=options.get('heading')
                if heading is None:heading=math.atan2(target[1]-start[1],target[0]-start[0])
                result=self._arrival_area(body,tolerance,heading)
                if result['ready'] and len(points)>1:
                    prior=next((p for p in reversed(points[:-1]) if np.linalg.norm(body[:2]-p[:2])>1e-6),points[0])
                    approach=math.atan2(body[1]-prior[1],body[0]-prior[0])
                    if abs(math.remainder(approach-heading,2*math.pi))>.35:
                        result=self._arrival_area(body,tolerance,approach)
            metadata['arrival_area']=result
            if not result['ready']:
                metadata['complete_rejection']=result['reason']
            return bool(result['ready'])
        if allow_partial and accept_goal and goal_check['ready']:
            parking,_=stopping(ground_goal,complete=True)
            metadata['goal_parking_ready']=parking
            accept_goal=parking
        route = self.planner.plan(ground_start, ground_goal, optimize=False,
                                  start_check=start_check, goal_check=goal_check, floor=floor,
                                  collect_blockers=collect_blockers, dense=dense, deadline=deadline,
                                  allow_partial=allow_partial,stop_check=stopping,accept_goal=accept_goal,
                                  minimum_stop_ground=minimum_stop_ground,
                                  complete_check=complete_check if navigation_options is not None or continuous else None)
        metadata['anchor_search'] = self.planner.search_diagnostics
        if collect_blockers:
            metadata['unknown_blockers']=self.planner.search_diagnostics.get('unknown_blockers',[])
        if route is None or len(route) == 0:
            if collect_blockers:
                metadata['unknown_blockers'] = self.planner.search_diagnostics.get('unknown_blockers', [])
            return ('pct_planning_timeout' if self.planner.search_diagnostics.get('timed_out') else
                    'pct_route_disconnected'), [], metadata
        route = np.asarray(route, dtype=float).copy()
        # Project wrapper exports ground + 0.50. Translate its reference once;
        # Native A* vertices remain unchanged; SCAN owns continuous execution.
        route[:, 2] += self.reference_height - 0.50
        if not np.isfinite(route).all():
            return 'pct_invalid_route', [], metadata
        partial=self.planner.search_diagnostics.get('partial',False)
        if continuous and not partial:
            from .continuous_stances import terminal_connection
            end=route[-1]-[0.,0.,self.reference_height]
            if not terminal_connection(self.map,end,ground_goal,floor):
                return 'pct_continuous_terminal_connection',[],metadata
            if np.linalg.norm(route[-1]-target)>1e-7:route=np.vstack((route,np.asarray(target,float)))
            metadata['continuous_terminal']=dict(endpoint=list(target),connection_start=(end+[0.,0.,self.reference_height]).tolist())
        metadata['partial']=partial
        metadata['final_target']=list(target)
        metadata['segment_target']=route[-1].tolist()
        return 'pct_partial_route' if partial else 'ok', route.tolist(), metadata

    def recovery_targets(self, buffer, version, start):
        self.prepare(buffer,version)
        return self.map.target_candidates(start,self.reference_height)

    def prepare_reference(self,buffer,version,start,path,options):
        """One committed-map read, no A*, no whole-map export or copying."""
        from .reference_path import adaptive_reference
        self.prepare(buffer,version)
        m,s=self.map,self.map.settings
        deadline=time.monotonic()+float(options['budget_ms'])*.001
        floor=options.get('floor');cache={}
        def admission(point):
            if time.monotonic()>=deadline:raise TimeoutError()
            key=tuple(round(float(v),7) for v in point)
            if key not in cache:cache[key]=self._admission(point,floor=floor)
            return cache[key]
        # PCT already supplies the robot envelope. Extend that disk only by
        # the requested extra margin; never inflate its inflated costs again.
        radius=s.robot_radius+s.safety_margin+float(options['obstacle_margin'])
        def near(point):
            check=admission(point)
            if not check['ready']:return True  # missing evidence preserves geometry
            for x,y,_ in m.footprint_cells(point,radius):
                if time.monotonic()>=deadline:raise TimeoutError()
                row=m.footprint_support(check['layer'],x,y,check['ground_z'])
                if row is None or row['unknown'] or row['solid']:return True
            return False
        def connection(a,b):
            count=max(1,math.ceil(math.dist(a,b)/(s.resolution*.25)))
            previous=None
            for i in range(count+1):
                point=tuple(a[k]+(b[k]-a[k])*i/count for k in range(3))
                check=admission(point)
                if not check['ready']:return False
                ground=check['ground_z']
                clearance=check.get('clearance')
                if clearance is None:clearance=check.get('clearance_lower_bound')
                ceiling=ground+clearance if clearance is not None else math.inf
                if previous is not None and (abs(ground-previous[0])>s.step_max+1e-5 or
                        min(ceiling,previous[1])-max(ground,previous[0])+1e-7<s.minimum_clearance):return False
                previous=ground,ceiling
            return True
        points,stats=adaptive_reference(path,start,float(options['spacing']),float(options['corner_degrees']),
            near,connection,deadline,height_epsilon=s.surface_noise_tolerance)
        stats.update(map_version=version,checked_positions=len(cache),near_radius=radius)
        return points,stats

    def reference_geometry_queries(self,buffer,version,preferred_clearance,floor=None,deadline=None):
        """Read-only local evidence queries; caller owns a committed-map lock.

        Clearance is to real wall/column voxel boundaries at the physical body
        height band. Subtract the existing envelope ONCE, not inflated costs.
        Unknown/support gaps are handled by admission, never cleared or copied.
        """
        self.prepare(buffer,version)
        m,s=self.map,self.map.settings
        radius=s.robot_radius+s.safety_margin
        admissions={};gaps={};walls={};obstacle_centers={}
        def admission(point):
            if deadline is not None and time.monotonic()>=deadline:raise TimeoutError()
            key=tuple(round(float(v),7) for v in point)
            if key not in admissions:admissions[key]=self._admission(point,floor=floor)
            return admissions[key]
        def clearance(point):
            key=tuple(round(float(v),7) for v in point)
            if key in gaps:return gaps[key]
            check=admission(point)
            if not check['ready']:return None
            ground=check['ground_z'];cx,cy=map(int,m.indices(point))
            region=(cx,cy,round(float(ground),7))
            if region not in obstacle_centers:
                # Only collect the small influencing column window once per
                # cell/physical G. Avoid recomputing every empty voxel's world
                # position for every curve sample; no full-map export/index.
                span=math.ceil((radius+preferred_clearance)/s.resolution)+1;centers=[]
                for x in range(cx-span,cx+span+1):
                    for y in range(cy-span,cy+span+1):
                        if deadline is not None and time.monotonic()>=deadline:raise TimeoutError()
                        wall_key=(x,y,region[2])
                        if wall_key not in walls:walls[wall_key]=m.body_obstacle((x,y),ground) is not None
                        if walls[wall_key]:centers.append(m.position((0,x,y)))
                obstacle_centers[region]=np.asarray(centers,dtype=float).reshape(-1,2)
            centers=obstacle_centers[region];distance=preferred_clearance
            if len(centers):
                delta=np.maximum(np.abs(centers-np.asarray(point[:2]))-s.resolution*.5,0.)
                distance=min(distance,float(np.linalg.norm(delta,axis=1).min())-radius)
            gaps[key]=distance
            return distance
        def connection(a,b):
            # Refined vertices retain their original physical G. Do not step
            # onto a different tread just because the ordinary step bound fits.
            for p in (a,b):
                c=admission(p)
                if not c['ready'] or abs(c['ground_z']-(p[2]-self.reference_height))>s.surface_noise_tolerance+1e-7:
                    return False
            count=max(1,math.ceil(math.dist(a,b)/(s.resolution*.25)))
            previous=None
            for i in range(count+1):
                p=tuple(a[k]+(b[k]-a[k])*i/count for k in range(3));c=admission(p)
                if not c['ready']:return False
                ground=c['ground_z'];height=c.get('clearance')
                if height is None:height=c.get('clearance_lower_bound')
                if height is None:return False  # Need the same committed evidence throughout.
                ceiling=ground+height
                if previous is not None and (abs(ground-previous[0])>s.step_max+1e-5 or
                        min(ceiling,previous[1])-max(ground,previous[0])+1e-7<s.minimum_clearance):return False
                previous=ground,ceiling
            return True
        return clearance,connection

    def optimize_reference(self,buffer,version,start,path,options):
        """Optional geometry only; the old subsequence-only API stays intact."""
        from .reference_geometry import GeometryOptions,refine_geometry
        cfg=GeometryOptions(**{k:options[k] for k in
            ('preferred_clearance','max_offset','budget_ms','iterations') if k in options})
        cfg.validate()
        deadline=time.monotonic()+cfg.budget_ms*.001
        clearance,connection=self.reference_geometry_queries(buffer,version,cfg.preferred_clearance,options.get('floor'),deadline)
        points,stats=refine_geometry(path,clearance,connection,self.map.settings.resolution,
            self.map.settings.surface_noise_tolerance,cfg)
        stats.update(map_version=version,velocity_planning=False)
        return points,stats

    def route_ready(self,buffer,version,start,path,floor=None,tolerance=.15):
        """Recheck a retained native route without another A* search or new evidence."""
        self.prepare(buffer,version)
        m,s=self.map,self.map.settings
        self.route_validation_reason='ok'
        def reject(reason):
            self.route_validation_reason=reason
            return False
        if not path:return reject('empty_path')
        prior=np.asarray(start,float)
        if not self._admission(prior,floor=floor)['ready']:return reject('start_changed')
        old=None
        for raw in path:
            point=np.asarray(raw,float)
            if point.shape!=(3,) or not np.isfinite(point).all():return reject('invalid_point')
            if floor is not None and abs(point[2]-self.reference_height-floor[0])>floor[1]+1e-7:
                return reject('route_height_outside_floor')
            check=self._admission(point,floor=floor)
            if not check['ready']:return reject('vertex:'+check['reason']+':'+str(tuple(point)))
            xy=m.indices(point)
            row=self.planner._reader(check['layer']-m.first_layer,
                int(xy[0]-m.lower[0]),int(xy[1]-m.lower[1]),floor=floor)
            if not 0<=row[0]<=20:return reject('vertex_cost')
            if old is not None:
                old_xy,height,ceiling=old
                if max(abs(int(xy[i]-old_xy[i])) for i in range(2))>1:return reject('non_adjacent_vertices:'+str((tuple(old_xy),tuple(xy))))
                if abs(row[1]-height)>s.step_max+1e-5:return reject('step_changed')
                if min(row[4],ceiling)-max(row[1],height)+1e-7<s.minimum_clearance:return reject('shared_clearance')
            # Validate the actual-pose connection. Native vertices/edges use
            # the same accessor, step and shared-clearance contract as A*;
            # SCAN separately validates continuous motion and swept footprint.
            n=max(1,int(math.ceil(np.linalg.norm(point[:2]-prior[:2])/(s.resolution*.25))))
            offgrid=(np.linalg.norm(np.asarray(m.position((0,*m.indices(point))))-point[:2])>1e-7 or
                     np.linalg.norm(np.asarray(m.position((0,*m.indices(prior))))-prior[:2])>1e-7)
            for i in (range(1,n) if old is None or offgrid else ()):
                sample=prior+(point-prior)*(i/n)
                interior=self._admission(sample,floor=floor,height_tolerance=s.step_max)
                if not interior['ready']:
                    return reject('edge_interior:'+interior['reason']+':'+str(tuple(sample)))
            old=xy,row[1],row[4];prior=point
        search=m.frontier_index.observation_model.pose_search
        radius=s.robot_radius+s.safety_margin+tolerance
        parking=search._arrival_stop(tuple(path[-1]),radius)[2]
        return True if parking['ready'] else reject('parking:'+parking['reason'])

    def point_check(self, buffer, version, point, floor=None):
        self.prepare(buffer,version)
        return self._admission(point,floor=floor)

    def tread_support_check(self, buffer, version, point, floor=None):
        self.prepare(buffer, version)
        return self._ground_support(point,floor)

    def _platform_patch(self, ground, minimum_area=None, reference=None):
        reference=float(ground[2]) if reference is None else reference
        heights={}
        def supported(x,y):
            found=min(self._landing_heights((x,y)),key=lambda z:abs(z-reference),default=None)
            if found is None or abs(found-reference)>PLATFORM_HEIGHT_TOLERANCE+1e-7:return False
            heights[x,y]=found
            return True
        cells=platform_cells(self.map.settings,tuple(self.map.indices(ground)),supported,minimum_area)
        return cells,heights

    def _platform_seed(self, ground):
        s=self.map.settings
        footprint_area = math.pi * (s.robot_radius + s.safety_margin)**2
        area = min(s.landing_min_area, max(s.resolution**2, footprint_area, s.landing_min_area / 2))
        cells,_=self._platform_patch(ground,area)
        return len(cells)*s.resolution**2+1e-7>=area

    def platform_check(self, buffer, version, point, floor=None):
        self.prepare(buffer,version)
        center=self._admission(point,floor=floor)
        if not center['ready']:return center
        ground=np.asarray((*point[:2],center['ground_z']))
        cells,_=self._platform_patch(ground)
        ready=len(cells)*self.map.settings.resolution**2+1e-7>=self.map.settings.landing_min_area
        return dict(center,ready=ready,reason='safe_platform' if ready else 'platform_not_confirmed')

    def landing_check(self, buffer, version, point, departure_floor, heading=0., reference_height=None):
        self.prepare(buffer,version)
        center=self._admission(point,height_tolerance=PLATFORM_HEIGHT_TOLERANCE)
        return self._landing_geometry(point,departure_floor,heading,center,reference_height)

    def descending_landing_check(self, buffer, version, point, departure_floor, heading=0.):
        self.prepare(buffer,version)
        center=self._admission(point,height_tolerance=PLATFORM_HEIGHT_TOLERANCE)
        return self._landing_geometry(point,departure_floor,heading,center,direction=-1)

    def landing_recovery_check(self, buffer, version, point, departure_floor, heading=0., reference_height=None):
        self.prepare(buffer,version)
        center=self._admission(point,relaxed=True,height_tolerance=.04)
        return self._landing_geometry(point,departure_floor,heading,center,reference_height)

    def _landing_geometry(self, point, departure_floor, heading, center, reference_height=None, *,direction=1):
        if not center['ready']:return center
        ground=center['ground_z'];boundary=departure_floor[0];minimum=departure_floor[1]
        if direction*(ground-boundary)<=minimum+1e-7:
            return dict(center,ready=False,reason='still_on_departure_floor')
        reference=ground if reference_height is None else reference_height
        if abs(ground-reference)>PLATFORM_HEIGHT_TOLERANCE+1e-7:
            return dict(center,ready=False,reason='platform_height_changed',platform_reference=reference)
        cells,heights=self._platform_patch((*point[:2],ground),reference=reference)
        area=len(cells)*self.map.settings.resolution**2
        if area+1e-7<self.map.settings.landing_min_area:
            return dict(center,ready=False,reason='platform_not_confirmed',platform_area=area)
        return dict(center,reason='safe_platform',platform_height=median(heights[xy] for xy in cells),platform_area=area)

    def _landing_heights(self, xy):
        mapping = self.map
        return {float(row['G']) for k, row in mapping.layers_at(*xy)
                if row['measured'] and mapping.observed_cell((k, *xy)) is not None
                and not row['solid'] and 0 <= mapping.planning_cost((k, *xy)) <= 20
                and mapping.surface_observation.is_ground_source(xy, int(row['g_surface_id']))}

    def capture_inspection(self, version):
        self.prepare(b'',version)
        from .pct_inspection import capture
        return capture(self)

    def inspect(self, version, base, options):
        self.prepare(b'',version)
        from .pct_inspection import inspect
        return inspect(self,base,options)

    def _reverse_check(self, route, level=None, level_failure='recovery_shift_changes_level',
                       height_tolerance=.05):
        previous=None;initial_overlap=None
        for a,b in zip(route[:-1],route[1:]):
            count=max(1,int(np.ceil(np.linalg.norm(np.asarray(b)-a)/(self.map.settings.resolution*.4))))
            for t in np.linspace(0,1,count+1):
                p=np.asarray(a)*(1-t)+np.asarray(b)*t
                check=self.map.point_safe_check(p,self.reference_height,relaxed=True,
                                                floor=None if level is None else (level,height_tolerance))
                if check['reason']=='surface_outside_current_floor':return level_failure
                if not check['ready']: return check['reason']
                k=check['layer']
                # Unknown/obstacle distance never decreases while leaving
                # an initial inflation overlap. No new solid centre allowed.
                clearance=self.map.clearance_at(p,k)
                overlap=self.map.footprint_conflicts(p,k,keys=True)
                if initial_overlap is None: initial_overlap=overlap
                if not overlap.issubset(initial_overlap): return 'recovery_new_footprint_conflict'
                if previous is not None and clearance+0.015<min(previous,self.map.settings.robot_radius+self.map.settings.safety_margin):
                    return 'recovery_clearance_decreased'
                previous=clearance
        return None

    def plan_stair_reverse(self, buffer, version, start, target):
        self.prepare(buffer,version)
        a,b=np.asarray(start),np.asarray(target)
        delta=b-a
        length=np.linalg.norm(delta[:2])
        first=self._admission(a)
        metadata=dict(self.metadata,start_check=first)
        if not first['ready']:
            return 'pct_unsafe_start',[],metadata
        if not .20-1e-6<=length<=.60+1e-6:
            return 'pct_invalid_stair_reverse',[],metadata
        # Check the executor's early brake point and a 5 cm overshoot.
        overshoot=.05
        step_limit=min(.16,self.map.settings.step_max)
        for offset in (-.04,0.,overshoot):
            stop=self._admission(b+delta*(offset/length),floor=(first['ground_z'],step_limit))
            if not stop['ready']:
                metadata['stop_check']=stop
                return 'pct_unsafe_stair_reverse_stop',[],metadata
        # A body-height support lookup alone can still straddle a down-step.
        # Check the rear footprint against the configured step capability.
        direction=delta/length
        # GO2 rear hip is 19.34 cm behind the base. Allow a further 5.66 cm
        # for foot placement. The larger body radius still checks collisions.
        rear_reach=.25
        lateral=np.array([-direction[1],direction[0],0.])
        reach=length+overshoot+rear_reach
        for offset in (-.15,0.,.15):
            for distance in np.linspace(0.,reach,int(np.ceil(reach/(.4*self.map.settings.resolution)))+1):
                p=a+direction*distance+lateral*offset
                support=self.map.point_safe_check(p,self.reference_height,relaxed=True,
                                                  floor=(first['ground_z'],step_limit))
                if not support['ready']:
                    metadata['rear_support_check']=support
                    return 'pct_stair_reverse_rear_support_unverified',[],metadata
        reason=self._reverse_check([a,b+direction*overshoot],level=first['ground_z'],
                                   level_failure='stair_reverse_exceeds_step',
                                   height_tolerance=step_limit)
        return ('pct_'+reason,[],metadata) if reason else ('ok',[list(start),list(target)],metadata)

    def plan_shift(self, buffer, version, start, target):
        # Compatibility entry: all short-motion terrain certificates share
        # this read-only implementation; no A* or normal start_ready admission.
        return self.check_escape_corridor(buffer,version,start,target)

    def check_escape_corridor(self, buffer, version, start, target):
        self.prepare(buffer,version)
        a,b=np.asarray(start),np.asarray(target)
        length=np.linalg.norm((b-a)[:2])
        first=self.map.point_safe_check(a,self.reference_height,relaxed=True)
        goal=self._admission(b)
        metadata=dict(self.metadata,start_check=first,goal_check=goal)
        if not first['ready']:
            return 'pct_unsafe_start',[],metadata
        if not .20-1e-6<=length<=.60+1e-6:
            return 'pct_invalid_recovery_shift',[],metadata
        # The short-action executor starts braking 7 cm before the target.
        early=self._admission(b-(b-a)*(.07/length))
        metadata['early_stop_check']=early
        # Certify a small stopping overshoot too; SCAN may need this space
        # while draining a lateral/backward short action.
        overshoot=b+(b-a)*(.05/length)
        extra=self._admission(overshoot)
        metadata['overshoot_check']=extra
        if not goal['ready'] or not early['ready'] or not extra['ready']:
            return 'pct_unsafe_shift_stop',[],metadata
        reason=self._reverse_check([a,overshoot],level=first['ground_z'],
                                   level_failure='shift_exceeds_step',
                                   height_tolerance=min(.16,self.map.settings.step_max))
        return ('pct_'+reason,[],metadata) if reason else ('ok',[list(start),list(target)],metadata)
