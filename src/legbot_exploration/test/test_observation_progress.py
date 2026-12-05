"""Qualified observation destination first; partial movement never completes it."""
import unittest
from unittest.mock import patch
import numpy as np
from test_goal_progress import GoalProgressTest
from test_floor_search_scopes import mapping,query,HOLES


class ObservationProgressTest(unittest.TestCase):
    def adapter(self):
        a=GoalProgressTest().adapter();self.addCleanup(a.close)
        self.points=[(x*.1,y*.1,z) for x in range(-20,41) if x<=0 or x>=18
                     for y in range(-12,13) for z in (0.,1.5)]
        a.integrate(np.asarray(self.points,np.float32).tobytes());a.prepare(b'',1)
        return a

    def test_safe_observer_beyond_unknown_gap_keeps_original_destination(self):
        a=self.adapter();start=(-1.,0.,.32);target=(3.,0.,.32)
        r,path,meta=a.plan_navigation(b'',1,start,target,dict(require_observation=True,heading=0.))
        self.assertEqual(r,'pct_partial_route',meta)
        self.assertEqual(meta['final_target'],list(target))
        self.assertNotEqual(meta['segment_target'],list(target))
        self.assertTrue(meta['partial_admission']['ready'])
        self.assertTrue(a._arrival_area(path[-1],.15,None)['ready'])
        # Once actual ground/clearance evidence closes the gap, retry exactly
        # the same stance and obtain a complete route rather than a new hint.
        gap=[(x*.1,y*.1,z) for x in range(1,18) for y in range(-12,13) for z in (0.,1.5)]
        a.integrate(np.asarray(gap,np.float32).tobytes());a.prepare(b'',2)
        r,path,meta=a.plan_navigation(b'',2,start,target,dict(require_observation=True,heading=0.))
        self.assertEqual(r,'ok',meta);np.testing.assert_allclose(path[-1],target,atol=.02)

    def test_selection_only_compares_complete_routes_then_target_navigation_handles_prefix(self):
        a=self.adapter();start=(-1.,0.,.32);target=(3.,0.,.32)
        r,path,meta=a.plan_navigation(b'',1,start,target,
            dict(require_observation=True,heading=0.,allow_partial=False))
        self.assertEqual(r,'pct_route_disconnected',meta)
        self.assertFalse(path)
        self.assertEqual(meta['navigation_outcome'],'blocked')
        self.assertNotIn('partial_admission',meta)
        # Selecting the same destination enables only the common navigator's
        # native complete-first / safe-prefix logic. No cluster prefix exists.
        r,path,meta=a.plan_navigation(b'',1,start,target,
            dict(require_observation=True,heading=0.,allow_partial=True))
        self.assertEqual(r,'pct_partial_route',meta)
        self.assertEqual(meta['final_target'],list(target))
        self.assertTrue(path)

    def test_unknown_or_unsafe_observation_stance_cannot_trigger_approach(self):
        a=self.adapter()
        with patch.object(a,'plan',wraps=a.plan) as planner:
            r,path,meta=a.plan_navigation(b'',1,(-1.,0.,.32),(.9,0.,.32),dict(require_observation=True,heading=0.))
            self.assertEqual(r,'observation_target_unqualified',meta)
            self.assertFalse(path);planner.assert_not_called()

    def test_known_wall_rejects_progress_without_erasing_destination(self):
        a=self.adapter()
        wall=[(.1,y*.1,z) for y in range(-14,15) for z in np.arange(0.,1.51,.05)]
        a.integrate(np.asarray(wall,np.float32).tobytes());a.prepare(b'',2)
        r,path,meta=a.plan_navigation(b'',2,(-1.,0.,.32),(3.,0.,.32),dict(require_observation=True,heading=0.))
        self.assertNotIn(r,('ok','pct_partial_route'),meta);self.assertFalse(path)
        self.assertFalse(a.map.frontier_index.floor_retired_routes)

    def test_compute_timeout_with_partial_candidate_never_dispatches_it(self):
        a=self.adapter()
        with patch.object(a,'plan',return_value=('pct_partial_route',[[-.3,0.,.32]],
                dict(anchor_search=dict(timed_out=True),unknown_blockers=[[.1,0.,0.,1]]))):
            r,path,meta=a.plan_navigation(b'',1,(-1.,0.,.32),(3.,0.,.32),dict(require_observation=True,heading=0.))
        self.assertEqual(r,'pct_planning_timeout');self.assertFalse(path)
        self.assertNotIn('partial_admission',meta)

    def test_failed_route_suppresses_only_its_station_across_query_reset(self):
        m=mapping(HOLES);index=m.frontier_index;result=query(index)
        row=next(c for c in result['clusters'] if c['observations']);cid=row['id']
        ground=tuple(row['observations'][0]);members=index.task_cluster(cid)['members']
        self.assertTrue(index.reject_floor_route(cid,ground,(-1.,0.,.32)))
        self.assertTrue(index.failed_floor_stance(members,ground))
        other=(ground[0]+.4,ground[1],ground[2])
        self.assertFalse(index.failed_floor_stance(members,other))
        index.floor_query=None;index.floor_query_members={}
        index.observation_model.preview_attempts.clear()
        query(index)
        self.assertTrue(index.failed_floor_stance(members,ground))
        self.assertFalse(index.floor_retired_routes)
        self.assertFalse(index.completed_views)
        # Repeated geometry is stable; a concrete dependency change reopens
        # this station through the existing physical-evidence history.
        original=index.observation_model.ray_evidence
        deps=next(iter(next(iter(index.floor_failed_views.values())).values()))
        changed=next(iter(next(iter(deps.values()))))
        with patch.object(index.observation_model,'ray_evidence',side_effect=lambda k:
                ('changed',) if k==changed else original(k)):
            self.assertFalse(index.failed_floor_stance(members,ground))


if __name__=='__main__':unittest.main()
