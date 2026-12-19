"""Isolated pending-query injection; actual mapping/admission/A* stay native."""
from legbot_exploration.online_pct import OnlinePct
import inspect
import time


def install(mode):
    import os
    cached_station_test=bool(os.environ.get('EXPLORATION_TEST_REJECT_CACHED_STATION'))
    cached_geometry_test=bool(os.environ.get('EXPLORATION_TEST_REJECT_CACHED_GEOMETRY'))
    if cached_geometry_test:
        native_ready=OnlinePct.route_ready
        def route_ready(self,buffer,version,start,path,floor=None,tolerance=.15):
            failed=getattr(self,'_cached_geometry_pose',None)
            if failed is not None and path and all(abs(a-b)<1e-6 for a,b in zip(failed,path[-1])):
                self.route_validation_reason='edge_interior:missing_footprint:(0.1, 0.1, 0.32)'
                print('TEST cached geometry rejected after planning',flush=True)
                return False
            return native_ready(self,buffer,version,start,path,floor,tolerance)
        OnlinePct.route_ready=route_ready
    if cached_station_test:
        native_view=OnlinePct._floor_candidate_view
        native_task=OnlinePct.observation_task
        def same_failed(self,xyz):
            pose=getattr(self,'_cached_failed_pose',None)
            return pose is not None and all(abs(a-b)<1e-6 for a,b in zip(pose,xyz))
        def candidate_view(self,version,cid,xyz,ground,yaw,require_visibility=False):
            if same_failed(self,xyz):return dict(ready=False,reason='failed_observation_station',gain=0)
            return native_view(self,version,cid,xyz,ground,yaw,require_visibility)
        def observation_task(self,buffer,version,operation,cid,xyz,yaw=0.,half_angle=0.,blockers=None):
            if operation=='floor_attempt' and same_failed(self,xyz):
                return dict(ready=False,reason='failed_observation_station')
            return native_task(self,buffer,version,operation,cid,xyz,yaw,half_angle,blockers)
        OnlinePct._floor_candidate_view=candidate_view
        OnlinePct.observation_task=observation_task
    reopen_test=bool(os.environ.get('EXPLORATION_TEST_OBSERVER_REOPEN'))
    if reopen_test:
        import copy
        native_task=OnlinePct.observation_task
        def observation_task(self,buffer,version,operation,cid,xyz,yaw=0.,half_angle=0.,blockers=None):
            result=native_task(self,buffer,version,operation,cid,xyz,yaw,half_angle,blockers)
            if operation=='floor_comparison_refresh' and getattr(self,'_reopen_waiting',False):
                self._reopen_waiting=False;self._reopen_released=True
                print('TEST related support reopened negative observer',flush=True)
                return dict(result,reopened_clusters=[self._reopen_row['id']])
            return result
        OnlinePct.observation_task=observation_task
    if mode in ('first-acceptable','first-acceptable-retry'):
        native_plan=OnlinePct.plan_navigation
        def first_plan(self,buffer,version,start,target,options=None):
            complete_only=not (options or {}).get('allow_partial',True)
            if mode=='first-acceptable-retry' and complete_only and not getattr(self,'_first_rejected',False):
                self._first_rejected=True
                print('TEST first observer route rejected; continue saved stations',flush=True)
                return 'pct_partial_known_barrier',[],dict(failure_stage='partial_admission')
            answer=native_plan(self,buffer,version,start,target,options)
            if complete_only and answer[0]=='ok':
                import math
                points=answer[1]
                length=(math.dist(start[:2],points[0][:2])+
                        sum(math.dist(a[:2],b[:2]) for a,b in zip(points,points[1:])))
                upper=getattr(self,'_first_prediction_min',float('-inf'))+1.
                if length<=upper+.001:
                    if cached_geometry_test and not hasattr(self,'_cached_geometry_pose'):
                        self._cached_geometry_pose=tuple(target)
                        print('TEST planned station gets a changed edge certificate',flush=True)
                        return answer
                    if cached_geometry_test and tuple(target)==getattr(self,'_cached_geometry_pose',None):
                        return answer
                    if cached_station_test and not hasattr(self,'_cached_failed_pose'):
                        self._cached_failed_pose=tuple(target)
                        print('TEST cached station became unavailable after planning',flush=True)
                        return answer
                    self._first_complete_ready=True
                    print('TEST first safe complete route ready length='+str(length)+' upper='+str(upper),flush=True)
            return answer
        OnlinePct.plan_navigation=first_plan
    if os.environ.get('EXPLORATION_TEST_TRACEBACK'):
        import faulthandler
        faulthandler.dump_traceback_later(15., repeat=True)
    if mode=='context':
        native_view=OnlinePct._floor_candidate_view
        def candidate_view(self,version,cid,xyz,ground,yaw,require_visibility=False):
            answer=native_view(self,version,cid,xyz,ground,yaw,require_visibility)
            if answer['ready'] and not getattr(self,'_test_context_lost',False):
                self._test_context_lost=True
                index=self.map.frontier_index
                index.observation_model.preview_attempts.clear()
                index.observation_model.preview_scopes.clear()
                index.floor_query=None;index.floor_query_members={}
                print('TEST candidate context lost cluster='+str(cid),flush=True)
                return native_view(self,version,cid,xyz,ground,yaw,require_visibility)
            return answer
        OnlinePct._floor_candidate_view=candidate_view
    if mode=='retirement':
        native_plan=OnlinePct.plan_navigation
        def plan_navigation(self,buffer,version,start,target,options=None):
            owner=next((cid for (x,y),cid in getattr(self,'_retirement_poses',{}).items()
                        if abs(target[0]-x)<1e-5 and abs(target[1]-y)<1e-5),None)
            if owner is not None and not hasattr(self,'_retirement_cluster'):
                self._retirement_cluster=owner
                self._retirement_stance=tuple(target)
            # Fail one station, not every possible station of the cluster:
            # sibling observers must survive this terminal partial rejection.
            if owner is not None and tuple(target)==getattr(self,'_retirement_stance',None):
                self._retirement_calls=getattr(self,'_retirement_calls',0)+1
                print('TEST retired candidate plan call='+str(self._retirement_calls),flush=True)
                return os.environ.get('EXPLORATION_TEST_RETIRE_REASON','pct_partial_known_barrier'),[],dict(failure_stage='partial_admission')
            return native_plan(self,buffer,version,start,target,options)
        OnlinePct.plan_navigation=plan_navigation
    if mode=='observer-progress':
        import numpy as np
        native_plan=OnlinePct.plan_navigation
        def progress_plan(self,buffer,version,start,target,options=None):
            reason,route,metadata=native_plan(self,buffer,version,start,target,options)
            if reason!='ok':return reason,route,metadata
            if not (options or {}).get('allow_partial',True):
                print('TEST candidate complete-only target='+str(target),flush=True)
                metadata['unknown_blockers']=[[target[0],target[1],target[2]-self.reference_height,version]]
                return 'pct_route_disconnected',[],metadata
            # Protocol fixture: a separate native-validated short movement.
            # Unknown-gap admission and actual prefixes are covered by the
            # Python geometry tests; do not invent a safe parking footprint.
            endpoint=(start[0],start[1]+.5,start[2])
            answer,prefix,_=native_plan(self,buffer,version,start,endpoint,
                dict(options or {},require_observation=False))
            if answer!='ok':return answer,prefix,metadata
            metadata.update(partial=True,navigation_outcome='partial',segment_target=prefix[-1],
                            unknown_blockers=[[target[0],target[1],target[2]-self.reference_height,version]])
            print('TEST observer segment target='+str(target),flush=True)
            return 'pct_partial_route',prefix,metadata
        OnlinePct.plan_navigation=progress_plan
    original = OnlinePct.frontiers
    signature = inspect.signature(original)
    def frontiers(self, *args, **kwargs):
        result = original(self, *args, **kwargs)
        bound=signature.bind(self,*args,**kwargs);bound.apply_defaults()
        if not bound.arguments['floor_selection'] or bound.arguments['floor'] is None:
            return result
        if reopen_test:
            if not hasattr(self,'_reopen_row'):
                rows=[row for row in result.get('clusters',()) if row.get('observations')]
                if rows:
                    self._reopen_row=copy.deepcopy(rows[0]);self._reopen_waiting=True
                    row=dict(rows[0],observations=[],floor_failure='floor_missing_observation')
                    for field in ('observation_yaws','observation_gains','observation_band_scores'):
                        if field in row:row[field]=[]
                    print('TEST temporary missing support rejected near observer',flush=True)
                    return dict(result,clusters=[row],query_pending=True,
                                pending_observer_lower_bound=0.,unresolved_observer_clusters=1)
            elif self._reopen_waiting:
                return dict(result,clusters=[],query_pending=True,
                            pending_observer_lower_bound=0.,unresolved_observer_clusters=1)
            elif getattr(self,'_reopen_released',False):
                if self._reopen_row['id'] in bound.arguments['excluded_clusters']:
                    print('TEST BUG reopened observer still excluded',flush=True)
                    return dict(result,clusters=[],query_pending=True,
                                pending_observer_lower_bound=0.,unresolved_observer_clusters=1)
                print('TEST reopened observer admitted to comparison',flush=True)
                self._reopen_released=False
                # The saved station and final route still undergo the native
                # admission/connection checks; this fixture injects scheduling
                # events, not obstacle/support permission.
                result=dict(result,clusters=[copy.deepcopy(self._reopen_row)])
        if mode=='band-jitter':
            deferred=900000004
            if not getattr(self,'_band_jitter_offered',False):
                rows=[row for row in result.get('clusters',()) if row.get('observations')]
                if rows:self._band_jitter_offered=True
                return dict(result,clusters=rows[:1],query_pending=True,
                    pending_observer_lower_bound=0.,unresolved_observer_clusters=1,
                    deferred_observer_clusters=[deferred],
                    observer_progress=[dict(cluster=deferred,work_units=1,
                        reason='observer_no_progress_cooldown',tested=1,resolved=0)])
            if deferred in bound.arguments['excluded_clusters']:
                print('TEST deferred observer skipped across scopes',flush=True)
                return dict(result,clusters=[],query_pending=False,pending_observer_lower_bound=None,
                    unresolved_observer_clusters=0,deferred_observer_clusters=[])
            print('TEST same deferred observer repeated',flush=True)
            return dict(result,clusters=[],query_pending=True,pending_observer_lower_bound=0.,
                unresolved_observer_clusters=1,deferred_observer_clusters=[deferred])
        if mode in ('first-acceptable','first-acceptable-retry'):
            if getattr(self,'_first_complete_ready',False):
                print('TEST unwanted discovery after complete route',flush=True)
                return dict(result,clusters=[],query_pending=True,pending_observer_lower_bound=0.,
                    unresolved_observer_clusters=1)
            # Keep a real native-validated observer; intentionally leave a
            # closer unresolved lower bound. Dispatch must not wait for it.
            rows=[row for row in result.get('clusters',()) if row.get('observations')]
            if rows:
                import math
                base=bound.arguments['start']
                prediction=min(math.dist(base[:2],p[:2]) for p in rows[0]['observations'])
                self._first_prediction_min=min(getattr(self,'_first_prediction_min',float('inf')),prediction)
            return dict(result,clusters=rows[:1],query_pending=True,pending_observer_lower_bound=0.,
                unresolved_observer_clusters=1)
        if mode=='no-progress':
            self._observer_defer_started=getattr(self,'_observer_defer_started',time.monotonic())
            if time.monotonic()-self._observer_defer_started<3.:
                print('TEST observer no-progress cooldown retained',flush=True)
                return dict(result,clusters=[],query_pending=False,pending_observer_lower_bound=None,
                    unresolved_observer_clusters=0,deferred_observer_clusters=[900000003],
                    observer_progress=[dict(cluster=900000003,work_units=1,
                        reason='observer_no_progress_cooldown',tested=1,resolved=0)])
            print('TEST observer cooldown released native candidates',flush=True)
            return result
        if mode=='observer-progress':
            rows=[row for row in result.get('clusters',()) if row.get('observations')]
            if not rows and not hasattr(self,'_observer_progress_target'):return result
            if rows and not hasattr(self,'_observer_progress_target'):
                row=rows[0];self._observer_progress_target=(row['id'],row['observations'][0])
            if hasattr(self,'_observer_progress_target'):
                cid,pose=self._observer_progress_target
                rows=[row for row in rows if row['id']==cid]
                for row in rows:
                    for field in ('observations','observation_yaws','observation_gains','observation_band_scores'):
                        if field in row:row[field]=row[field][:1]
                    row['observations']=[pose]
            return dict(result,clusters=rows,query_pending=False,pending_observer_lower_bound=None,
                        unresolved_observer_clusters=0)
        if mode=='retirement':
            poses=getattr(self,'_retirement_poses',{})
            for row in result.get('clusters',()):
                for p in row.get('observations',()):poses[p[0],p[1]]=row['id']
            self._retirement_poses=poses
            return result
        if mode=='review-prefix':
            if not bound.arguments['nearby_review']:
                return dict(result,clusters=[],query_pending=False,pending_observer_lower_bound=None,
                            unresolved_observer_clusters=0)
            excluded=set(bound.arguments['excluded_clusters'])
            prefix=[dict(id=900000000+i,revision=1,attempt=1,frontier=[1.,0.,0.],cell=[10,0],
                         gain=0.,display=[[1.,0.,0.]],cells=1,observations=[],
                         floor_failure='floor_missing_connection',observers_complete=True)
                    for i in range(4) if 900000000+i not in excluded]
            if prefix:
                print('TEST review prefix checked '+','.join(str(c['id']) for c in prefix),flush=True)
                return dict(result,clusters=prefix,query_pending=True,pending_observer_lower_bound=0.,
                            unresolved_observer_clusters=1)
            if any(c.get('observations') for c in result.get('clusters',())):
                print('TEST review tail native viewpoint released',flush=True)
            return result
        if mode=='approach':
            for row in result.get('clusters',()):
                if not row.get('observations'):continue
                for field in ('observations','observation_yaws','observation_gains','observation_band_scores'):
                    row[field]=[]
                row.update(floor_failure='floor_no_observation',observers_complete=True)
            return result
        offered = any(row.get('observations') for row in result.get('clusters', ()))
        seen = getattr(self, '_distance_band_offered', False)
        delay=4. if mode=='stalled' else 7.
        if seen and mode in ('pending','stalled') and time.monotonic()-self._distance_band_first_offer<delay:
            for row in result['clusters']:
                for field in ('observations', 'observation_yaws', 'observation_gains', 'observation_band_scores'):
                    if field in row:row[field] = []
                row.pop('floor_failure', None)
                row.update(observers_complete=False, observers_evaluated=False)
            result.update(query_pending=True, pending_observer_lower_bound=0.,
                          unresolved_observer_clusters=1, no_view_clusters=[], timed_out_clusters=[])
            print('TEST distance band observer pending lower_bound=0', flush=True)
        elif seen and mode in ('pending','stalled') and not getattr(self,'_distance_band_released',False):
            self._distance_band_released=True
            print('TEST distance band observer released after old wait budget',flush=True)
        if offered and not seen:
            self._distance_band_first_offer=time.monotonic()
            self._distance_band_offered = True
        return result
    OnlinePct.frontiers = frontiers
