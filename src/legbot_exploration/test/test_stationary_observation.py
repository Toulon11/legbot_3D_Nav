"""Current-stance safety and dispatch-bound physical frontier settlement."""
from pathlib import Path
import unittest
from unittest.mock import patch

from legbot_exploration.fixed_layer_map import FixedLayerMap,MapSettings
from legbot_exploration.online_pct import OnlinePct

PCT=Path(__file__).resolve().parents[3]/'install/pct_planner/share/pct_planner'
BASE=(0.,0.,.1)
FLOOR=(.1,.08)


def room(holes=((13,0),)):
    m=FixedLayerMap(MapSettings(maturity_min_points=1,robot_radius=.1,safety_margin=0.,
        traversability_kernel_size=3,inflation_kernel_size=1,floor_global_review_enabled=False),native_updates=True)
    m.integrate([(x*.1,y*.1,z) for x in range(-22,36) for y in range(-22,23)
                 if (x,y) not in holes for z in (.1,2.8)],sensor_origin=(0.,0.,.42))
    m.build();return m


def members(m,xy=(13,0)):
    return {k for k in m.frontier_index.by_column[xy]
            if abs(m.frontier_index.nodes[k].height-BASE[2])<1e-7}


def select(m,keys,completed=()):
    engine=m.frontier_index.observation_model.pose_search
    return m.frontier_index.observer_cache.select(keys,BASE,.5,completed,floor=FLOOR,
        admission=(engine.observation_poses,engine._arrival_geometry,.15,True))


def dispatched(m,keys):
    a=OnlinePct(str(PCT));a.map=m;a.prepare(b'',1)
    index=m.frontier_index;cid=index.task_id(next(iter(keys)))
    index.floor_query_members[cid]=keys
    index.floor_query=(FLOOR,lambda key:True,True,0,2,False)
    index.floor_query_local=True
    record=a.observation_task(b'',1,'floor_attempt',cid,(0.,0.,.42),0.,0.)
    assert record['ready'],record
    return a,cid


class StationaryObservationTest(unittest.TestCase):
    def test_owned_scan_uses_measured_G_when_body_height_varies(self):
        m=room();a,cid=dispatched(m,members(m));self.addCleanup(a.close)
        ready=a.observation_task(b'',1,'begin_floor',cid,(0.,0.,.42),0.,0.)
        self.assertTrue(ready['ready'],ready)
        self.assertTrue(a.observation_task(b'',1,'arm_scan',cid,(0.,0.,.45),0.,0.)['ready'])
        self.assertAlmostEqual(m.frontier_index.observation_model.task['point'][2],.1,places=6)

    def test_owned_scan_baselines_requested_heading_before_turn_not_initial_yaw(self):
        import numpy as np
        m=room(holes=((-13,0),));keys=members(m,(-13,0))
        a=OnlinePct(str(PCT));a.map=m;a.prepare(b'',1);self.addCleanup(a.close)
        index=m.frontier_index;cid=index.task_id(next(iter(keys)))
        index.floor_query_members[cid]=keys
        index.floor_query=(FLOOR,lambda key:True,True,0,2,False)
        index.floor_query_local=True
        pose=(0.,0.,.42)
        self.assertTrue(a.observation_task(b'',1,'floor_attempt',cid,pose,np.pi,0.)['ready'])
        begin=a.observation_task(b'',1,'begin_floor',cid,pose,0.,0.)
        self.assertTrue(begin['ready'],begin)
        self.assertAlmostEqual(abs(begin['yaw']),np.pi)
        self.assertTrue(a.observation_task(b'',1,'arm_scan',cid,pose,0.,0.)['ready'])
        model=index.observation_model
        self.assertTrue(model.task['floor_view'][1],
                        'the starting heading faces away, but the requested view needs a baseline')
        self.assertEqual(model.task['view_yaws'],[begin['yaw']])
        m.integrate([(-1.3,0.,.1)]*3,sensor_origin=(0.,0.,.42));m.build()
        result=a.observation_task(b'',2,'finish',cid,pose,np.pi,0.)
        self.assertGreater(result['covered_frontier_cells'],0,result)
        self.assertGreater(result['resolved_frontier_cells'],0,result)

    def test_unseen_new_members_do_not_reopen_a_failed_visible_station(self):
        m=room(holes=((13,0),(-13,0)))
        visible=members(m,(13,0));hidden=members(m,(-13,0))
        a,cid=dispatched(m,visible|hidden);self.addCleanup(a.close)
        index=m.frontier_index;model=index.observation_model;pose=(0.,0.,.42)
        attempt=model.floor_attempt
        self.assertTrue(attempt.members)
        self.assertFalse(set(attempt.members)&hidden)
        self.assertTrue(a.observation_task(b'',1,'floor_preview_attempt',cid,pose,0.,0.)['ready'])
        index.settle_floor_attempt(attempt,True,BASE,
                                 failure_reason='frontier_outside_lidar_view')
        # The full component has an untried member; this exact view does not.
        self.assertFalse(index.failed_floor_stance(visible|hidden,BASE))
        for operation in ('floor_view_available','validate_fast_view','floor_attempt'):
            result=a.observation_task(b'',1,operation,cid,pose,0.,0.)
            self.assertFalse(result['ready'],(operation,result))
            self.assertEqual(result['reason'],'failed_observation_station')

    def test_execution_retry_retains_only_the_same_dispatched_view_scope(self):
        m=room();keys=members(m);a,cid=dispatched(m,keys);self.addCleanup(a.close)
        index=m.frontier_index;pose=(0.,0.,.42)
        index.floor_query=None;index.floor_query_members={}
        self.assertTrue(a.observation_task(b'',1,'cancel_recovery_view',cid,pose,0.,0.)['ready'])
        for operation in ('floor_view_available','validate_fast_view'):
            result=a.observation_task(b'',2,operation,cid,pose,0.,0.)
            self.assertTrue(result['ready'],result)
        for target,heading in (((.1,0.,.42),0.),(pose,.2)):
            result=a.observation_task(b'',2,'floor_view_available',cid,target,heading,0.)
            self.assertEqual(result['reason'],'floor_candidate_context_missing')
        self.assertTrue(a.observation_task(b'',2,'floor_attempt',cid,pose,0.,0.)['ready'])
        a.observation_task(b'',2,'cancel',cid,pose,0.,0.)
        self.assertEqual(a.observation_task(b'',2,'floor_view_available',cid,pose,0.,0.)['reason'],
                         'floor_candidate_context_missing')

    def test_retained_execution_retry_still_checks_a_new_wall(self):
        m=room();keys=members(m);a,cid=dispatched(m,keys);self.addCleanup(a.close)
        index=m.frontier_index;pose=(0.,0.,.42)
        a.observation_task(b'',1,'cancel_recovery_view',cid,pose,0.,0.)
        index.floor_query=None;index.floor_query_members={}
        m.integrate([(.6,y*.1,z*.1) for y in range(-4,5) for z in range(2,17)],
                    sensor_origin=(0.,0.,.42));m.build()
        result=a.observation_task(b'',2,'validate_fast_view',cid,pose,0.,0.)
        self.assertFalse(result['ready'],result)
        self.assertEqual(result['reason'],'no_visible_frontier')

    def test_cached_preview_cannot_dispatch_a_station_failed_after_it_was_saved(self):
        m=room();keys=members(m);a,cid=dispatched(m,keys);self.addCleanup(a.close)
        index=m.frontier_index;attempt=index.observation_model.floor_attempt
        self.assertTrue(a.observation_task(b'',1,'floor_preview_attempt',cid,(0.,0.,.42),0.,0.)['ready'])
        index.settle_floor_attempt(attempt,True,BASE,failure_reason='frontier_outside_lidar_view')
        available=a.observation_task(b'',1,'floor_view_available',cid,(0.,0.,.42),0.,0.)
        self.assertFalse(available['ready'],available)
        checked=a.observation_task(b'',1,'validate_fast_view',cid,(0.,0.,.42),0.,0.)
        self.assertFalse(checked['ready'],checked)
        self.assertEqual(checked['reason'],'failed_observation_station')
        answer=a.observation_task(b'',1,'floor_attempt',cid,(0.,0.,.42),0.,0.)
        self.assertFalse(answer['ready'],answer)
        self.assertEqual(answer['reason'],'failed_observation_station')
        self.assertEqual(index.probe_failure_count(keys,FLOOR,2),1)

    def test_motion_back_to_a_failed_station_does_not_reset_its_history(self):
        m=room();keys=members(m);a,cid=dispatched(m,keys);self.addCleanup(a.close)
        index=m.frontier_index;attempt=index.observation_model.floor_attempt
        index.settle_floor_attempt(attempt,True,BASE,failure_reason='frontier_outside_lidar_view')
        answer=a.observation_task(b'',1,'floor_approach_arrived',cid,(0.,0.,.42),0.,.15,
                                  [[-.5,0.,.42]])
        self.assertFalse(answer['ready'],answer)
        self.assertEqual(answer['reason'],'approach_repeats_failed_station')
        self.assertEqual(index.probe_failure_count(keys,FLOOR,2),1)

    def test_arrival_circle_drift_does_not_apply_the_arrival_range_margin_twice(self):
        import numpy as np
        m=FixedLayerMap(MapSettings(resolution=.2,maturity_min_points=1,
            traversability_kernel_size=3,inflation_kernel_size=1),native_updates=True)
        m.integrate([(x*.2,y*.2,z) for x in range(-25,6) for y in range(-20,16)
                     if (x,y)!=(-7,-4) for z in (1.48,3.)],sensor_origin=(-2.4,-.2,1.8))
        m.build();index=m.frontier_index;model=index.observation_model
        key=next(k for k in index.by_column[(-7,-4)] if abs(index.nodes[k].height-1.48)<.01)
        cid=index.task_id(key);target=[[-1.4,-.8,1.48]]
        for nominal,actual in (((-2.4,-.2,1.48),(-2.36243,-.284093,1.48)),
                               ((-2.4,-1.4,1.48),(-2.35746,-1.32996,1.48))):
            with self.subTest(nominal=nominal):
                self.assertLess(np.linalg.norm(np.subtract(actual[:2],nominal[:2])),.15)
                self.assertIsNotNone(model._admitted_view(nominal,target))
                self.assertIsNone(model._admitted_view(actual,target))
                result=model.begin(cid,np.asarray(actual))
                self.assertTrue(result['ready'],result)
                self.assertGreater(result['gain'],0)
                # The actual sensor's range and known occlusion remain hard.
                with patch.object(model,'ray_blocked',return_value=True):
                    model.visibility_cache.clear()
                    self.assertIsNone(model._admitted_view(actual,target,current=True))
        self.assertIsNone(model._admitted_view((-1.8,-.8,1.48),target,current=True))

    def test_navigation_candidates_continue_past_the_first_128_rejected_stations(self):
        import numpy as np
        m=room();engine=m.frontier_index.observation_model.pose_search
        poses=[(np.asarray((i*.001,0.,.42)),0,True) for i in range(160)]
        tested=[]
        def stop(body,*args):
            tested.append(round(body[0],3))
            return (),(),dict(ready=body[0]>.149,reason='arrival_missing_footprint')
        with (patch.object(engine,'_stances',return_value=poses),
              patch.object(engine,'_arrival_stop',side_effect=stop),
              patch.object(engine.model,'visible',return_value=np.asarray([True]))):
            first=engine.navigation_candidates((0.,0.,.42),(0.,0.,0.),[(1.3,0.,.1)])
            self.assertTrue(first['pending']);self.assertFalse(first['poses'])
            self.assertLessEqual(first['checked'],128)
            for _ in range(20):
                result=engine.navigation_candidates((0.,0.,.42),(0.,0.,0.),[(1.3,0.,.1)])
                if result['poses']:break
            self.assertTrue(result['poses'])
            self.assertEqual(len(tested),len(set(tested)))

    def test_saved_route_keeps_its_task_scope_when_global_query_replaces_local_cursor(self):
        m=room();keys=members(m);a=OnlinePct(str(PCT));a.map=m;a.prepare(b'',1)
        index=m.frontier_index;cid=index.task_id(next(iter(keys)))
        index.floor_query_members[cid]=keys
        index.floor_query=(FLOOR,lambda key:True,True,0,2,False)
        index.floor_query_local=True
        preview=a.observation_task(b'',1,'floor_preview_attempt',cid,(0.,0.,.42),0.,0.)
        self.assertTrue(preview['ready'])
        self.assertIsNone(index.observation_model.floor_attempt)
        before=a.observation_task(b'',1,'validate_fast_view',cid,(0.,0.,.42),0.,0.)
        self.assertTrue(before['ready'],before)
        index.floor_query=None;index.floor_query_members={}
        for operation in ('floor_view_available','validate_fast_view'):
            # An unrelated map commit must not lose a retained proposal either.
            checked=a.observation_task(b'',2,operation,cid,(0.,0.,.42),0.,0.)
            self.assertTrue(checked['ready'],checked)
            self.assertEqual(checked['gain'],before['gain'])
        committed=a.observation_task(b'',1,'floor_attempt',cid,(0.,0.,.42),0.,0.)
        self.assertTrue(committed['ready'])
        attempt=index.observation_model.floor_attempt
        self.assertTrue(attempt.local_search);self.assertEqual(set(attempt.members),keys)
        self.assertFalse(index.observation_model.preview_attempts)

    def test_retained_view_still_rejects_a_new_real_wall_after_query_replacement(self):
        m=room();keys=members(m);a=OnlinePct(str(PCT));a.map=m;a.prepare(b'',1)
        self.addCleanup(a.close)
        index=m.frontier_index;cid=index.task_id(next(iter(keys)));pose=(0.,0.,.42)
        index.floor_query_members[cid]=keys
        index.floor_query=(FLOOR,lambda key:True,True,0,2,False)
        index.floor_query_local=True
        self.assertTrue(a.observation_task(b'',1,'floor_preview_attempt',cid,pose,0.,0.)['ready'])
        self.assertTrue(a.observation_task(b'',1,'validate_fast_view',cid,pose,0.,0.)['ready'])
        index.floor_query=None;index.floor_query_members={}
        m.integrate([(.6,y*.1,z*.1) for y in range(-4,5) for z in range(2,17)],
                    sensor_origin=(0.,0.,.42));m.build()
        for operation in ('floor_view_available','validate_fast_view'):
            checked=a.observation_task(b'',2,operation,cid,pose,0.,0.)
            self.assertFalse(checked['ready'],checked)
            self.assertEqual(checked['reason'],'no_visible_frontier')

    def test_missing_proposal_scope_is_not_reported_as_occlusion(self):
        m=room();keys=members(m);a=OnlinePct(str(PCT));a.map=m;a.prepare(b'',1)
        self.addCleanup(a.close)
        index=m.frontier_index;cid=index.task_id(next(iter(keys)))
        index.floor_query=None;index.floor_query_members={}
        for operation in ('floor_view_available','validate_fast_view'):
            checked=a.observation_task(b'',1,operation,cid,(0.,0.,.42),0.,0.)
            self.assertFalse(checked['ready'],checked)
            self.assertEqual(checked['reason'],'floor_candidate_context_missing')
        self.assertEqual(index.probe_failure_count(keys,FLOOR,2),0)

    def test_many_retained_routes_share_scope_and_survive_an_unrelated_commit(self):
        m=room();keys=members(m);a=OnlinePct(str(PCT));a.map=m;a.prepare(b'',1)
        index=m.frontier_index;cid=index.task_id(next(iter(keys)))
        index.floor_query_members[cid]=keys
        index.floor_query=(FLOOR,lambda key:True,True,0,2,False)
        index.floor_query_local=True
        for n in range(40):
            self.assertTrue(a.observation_task(b'',1,'floor_preview_attempt',cid,(n*.01,0.,.42),.1,0.)['ready'])
        previews=index.observation_model.preview_attempts
        self.assertEqual(len(previews),40)
        self.assertEqual(len({id(attempt) for attempt in previews.values()}),1)
        index.floor_query=None;index.floor_query_members={}
        committed=a.observation_task(b'',2,'floor_attempt',cid,(0.,0.,.42),.1,0.)
        self.assertTrue(committed['ready'])
        saved=index.observation_model.floor_attempt
        self.assertTrue(saved.local_search)
        self.assertEqual({k[1:3] for k in saved.local},{k[1:3] for k in keys})
        self.assertFalse(index.observation_model.preview_attempts)

    def test_retained_scope_cannot_resurrect_a_resolved_frontier(self):
        m=room();keys=members(m);a=OnlinePct(str(PCT));a.map=m;a.prepare(b'',1)
        index=m.frontier_index;cid=index.task_id(next(iter(keys)))
        index.floor_query_members[cid]=keys
        index.floor_query=(FLOOR,lambda key:True,True,0,2,False)
        index.floor_query_local=True
        self.assertTrue(a.observation_task(b'',1,'floor_preview_attempt',cid,(0.,0.,.42),0.,0.)['ready'])
        index.floor_query=None;index.floor_query_members={}
        m.integrate([(1.3,0.,.1),(1.3,0.,2.8)],sensor_origin=(0.,0.,.42));m.build()
        for operation in ('floor_view_available','validate_fast_view'):
            checked=a.observation_task(b'',2,operation,cid,(0.,0.,.42),0.,0.)
            self.assertFalse(checked['ready'],checked)
            self.assertEqual(checked['reason'],'frontier_resolved')
        committed=a.observation_task(b'',2,'floor_attempt',cid,(0.,0.,.42),0.,0.)
        self.assertFalse(committed['ready'])

    def test_comparison_direction_does_not_reject_a_feasible_view_or_consume_attempt(self):
        from legbot_exploration.pct_frontier_index import FloorViewSearch
        m=room();keys=members(m);index=m.frontier_index
        a=OnlinePct(str(PCT));a.map=m;a.prepare(b'',1)
        cid=index.task_id(next(iter(keys)))
        search=FloorViewSearch(cid,FLOOR,{k:index.nodes[k] for k in keys})
        search.direction_poses=((0.,0.,.1),(-.2,0.,.1))
        index.floor_view_searches[cid]=search
        target=(*m.position(next(iter(keys))[:3]),index.nodes[next(iter(keys))].height)
        blocked=[[*target,0],[0.,0.,.1,0]]
        result=a.observation_task(b'',1,'floor_compare_view',cid,(0.,0.,.42),0.,.5,blocked)
        self.assertTrue(result['ready'],result)
        self.assertEqual(result['region'],[-.2,0.,.1])
        self.assertGreater(result['gain'],0)
        self.assertFalse(search.rejected);self.assertFalse(search.tested_poses)
        self.assertEqual(search.elapsed,0.)
        self.assertIsNone(index.observation_model.floor_attempt)
        with patch.object(a,'observation_poses',side_effect=AssertionError('expired comparison did work')):
            self.assertFalse(a.observation_task(b'',1,'floor_compare_view',cid,(0.,0.,.42),0.,0.,blocked)['ready'])

    def test_safe_current_stance_precedes_any_moving_candidate_extraction(self):
        m=room();keys=members(m);cache=m.frontier_index.observer_cache
        with patch.object(cache,'candidates',side_effect=AssertionError('moving poses searched before safe current pose')):
            self.assertEqual(select(m,keys),[list(BASE)])
        self.assertGreaterEqual(cache.last_views[BASE]['gain'],1)

    def test_current_stance_with_known_occlusion_is_rejected(self):
        m=room()
        m.integrate([(.6,y*.1,z*.1) for y in range(-2,3) for z in range(2,16)],sensor_origin=(0.,0.,.42));m.build()
        views=select(m,members(m))
        self.assertNotIn(list(BASE),views)
        self.assertTrue(views,'a rejected current stance must still allow safe moving observers')

    def test_blind_area_unknown_cannot_be_bypassed_by_already_standing_there(self):
        m=room(((13,0),(6,0)))
        stop=m.frontier_index.observation_model.pose_search._arrival_area((0.,0.,.42),.15,None)
        self.assertTrue(stop['ready'])
        blind=m.frontier_index.observation_model.pose_search._arrival_area((0.,0.,.42),.15,0.)
        self.assertFalse(blind['ready'])
        views=select(m,members(m))
        self.assertNotIn(list(BASE),views)
        self.assertTrue(views,'a rejected current stance must still allow safe moving observers')

    def test_same_station_may_observe_a_different_physical_boundary(self):
        m=room(((13,0),(14,0)));index=m.frontier_index
        previous=next(iter(members(m,(14,0))))
        record=(*BASE,0.,-3.1416,3.1416)
        index.completed_views[record]=((previous,.1),)
        self.assertEqual(select(m,members(m),(record,)),[list(BASE)])
        self.assertNotIn(list(BASE),select(m,{previous},(record,)))

    def test_resolved_dispatch_does_not_retarget_surviving_cluster_members(self):
        m=room(((13,0),(14,0)));original=members(m)
        a,cid=dispatched(m,original);model=m.frontier_index.observation_model
        pin=model.dispatched_attempt
        self.assertEqual(set(pin.members),original)
        m.integrate([(1.3,0.,z) for z in (.1,2.8)],sensor_origin=(0.,0.,.42))
        self.assertEqual(a.commit_pending(b'',2),cid)
        self.assertIsNone(model.floor_attempt)
        self.assertIs(model.dispatched_attempt,pin)
        self.assertEqual(a.commit_pending(b'',2),0)
        remaining=members(m,(14,0));self.assertTrue(remaining)
        m.frontier_index.floor_query_members[cid]=remaining
        answer=a.observation_task(b'',2,'begin_floor',cid,(0.,0.,.42),0.,0.)
        self.assertFalse(answer['ready']);self.assertEqual(answer['reason'],'frontier_resolved')
        self.assertEqual(answer['floor_attempt'],'progress')
        self.assertFalse(m.frontier_index.floor_failures)
        self.assertTrue(remaining<=m.frontier_index.nodes.keys())

    def test_mutable_query_range_cannot_replace_unresolved_dispatch(self):
        m=room(((13,0),(30,0)));original=members(m)
        a,cid=dispatched(m,original)
        m.frontier_index.floor_query_members[cid]=members(m,(30,0))
        answer=a.observation_task(b'',1,'begin_floor',cid,(0.,0.,.42),0.,0.)
        self.assertTrue(answer['ready'],answer)
        self.assertEqual({k[1:3] for k in m.frontier_index.observation_model.task['members']},
                         {k[1:3] for k in original})


if __name__=='__main__':unittest.main()
