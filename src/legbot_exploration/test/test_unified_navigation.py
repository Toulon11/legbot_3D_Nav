"""Every task uses complete-first navigation and the same maximum-progress policy."""
import math
import unittest
from unittest.mock import patch
import numpy as np
import test_goal_progress as goal_fixture


class UnifiedNavigationTest(unittest.TestCase):
    def adapter(self,end=40):
        fixture=goal_fixture.GoalProgressTest();a=fixture.adapter();fixture.patch(a,-20,end,1)
        return a

    def blind_adapter(self,wall=False):
        fixture=goal_fixture.GoalProgressTest();a=fixture.adapter()
        points=[(x*.1,y*.1,z) for x in range(-35,36) for y in range(-25,26)
                for z in (0.,1.5) if math.hypot(x*.1,y*.1)>=.8]
        if wall:points += [(.4,y*.1,z) for y in range(-8,9) for z in np.arange(0.,1.51,.05)]
        a.integrate(np.asarray(points,np.float32).tobytes());a.prepare(b'',1)
        return a

    def test_blind_start_uses_scan_without_fabricating_pct_support(self):
        a=self.blind_adapter();before=(a.map.surface_records,a.map.revision)
        options=dict(startup_contacts=[[-.2,-.1,0.],[-.2,.1,0.],[.2,-.1,0.],[.2,.1,0.]])
        reason,path,meta=a.plan_navigation(b'',1,(0.,0.,.32),(1.5,0.,.32),options)
        self.assertEqual(reason,'pct_startup_escape',meta)
        self.assertEqual(meta['navigation_outcome'],'start_recovery')
        self.assertFalse(meta['path_validated'])
        self.assertEqual(path,[[1.5,0.,.32]])
        self.assertEqual(before,(a.map.surface_records,a.map.revision))
        self.assertFalse(a._admission((0.,0.,.32))['ready'])
        self.assertEqual(a.plan_navigation(b'',1,(0.,0.,.32),(1.5,0.,.32))[0],'pct_unsafe_start')

    def test_blind_start_requires_stable_contacts_standing_body_and_local_flat_goal(self):
        a=self.blind_adapter();contacts=[[0.,0.,0.]]*4
        for start,target,feet in [((0,0,.32),(1.5,0,.32),contacts[:3]),
                ((0,0,.32),(1.5,0,.32),contacts[:3]+[[0,0,.12]]),
                ((0,0,.08),(1.5,0,.32),contacts),
                ((0,0,.32),(2.5,0,.32),contacts),
                ((0,0,.32),(1.5,0,.45),contacts)]:
            reason,path,meta=a.plan_navigation(b'',1,start,target,dict(startup_contacts=feet))
            self.assertEqual(reason,'pct_unsafe_start',meta);self.assertEqual(path,[])

    def test_blind_start_cannot_bypass_a_known_corridor_wall(self):
        a=self.blind_adapter(wall=True)
        reason,path,meta=a.plan_navigation(b'',1,(0,0,.32),(1.5,0,.32),
                                          dict(startup_contacts=[[0.,0.,0.]]*4))
        self.assertEqual(reason,'pct_unsafe_start',meta);self.assertEqual(path,[])
        self.assertEqual(meta['startup_escape']['reason'],'startup_known_corridor_conflict')

    def test_task_independent_complete_route_wins_over_partial_only_constraints(self):
        a=self.adapter()
        for task in ('flat','ascent','home','observer','corner'):
            reason,path,meta=a.plan_navigation(b'',1,(-1.,0.,.32),(3.,0.,.32),dict(
                task=task,minimum_stop_ground=.05,partial_stop_validator=lambda p:False))
            self.assertEqual(reason,'ok',meta)
            self.assertEqual(meta['navigation_outcome'],'complete')
            np.testing.assert_allclose(path[-1],(3.,0.,.32),atol=.02)

    def test_partial_constraint_selects_next_safe_stop_inside_the_native_search(self):
        a=self.adapter(end=12)
        reason,path,meta=a.plan_navigation(b'',1,(-1.,0.,.32),(3.,0.,.32),dict(
            partial_stop_validator=lambda p:p[0]<=.3+1e-7))
        self.assertEqual(reason,'pct_partial_route',meta)
        self.assertEqual(meta['navigation_outcome'],'partial')
        self.assertAlmostEqual(path[-1][0],.3)
        self.assertEqual(meta['final_target'],[3.,0.,.32])

    def test_complete_goal_rejection_reuses_search_tree_without_second_astar(self):
        a=self.adapter()
        # Desired observation heading is valid, but the actual approach's
        # outer observation disk fails. Parking at an earlier point is valid.
        def arrival(body,tolerance,heading=0.):
            return dict(ready=abs(heading-math.pi/2)<.1,
                        reason='arrival_area_ready' if abs(heading-math.pi/2)<.1 else 'arrival_unknown_blind_area')
        native=[];original=a.plan
        def capture(*args,**kwargs):
            result=original(*args,**kwargs);native.append(result);return result
        with patch.object(a,'_arrival_area',side_effect=arrival),patch.object(a,'plan',side_effect=capture):
            reason,path,meta=a.plan_navigation(b'',1,(-1.,0.,.32),(3.,0.,.32),dict(
                require_observation=True,heading=math.pi/2,
                partial_stop_validator=lambda p:p[0]<=2.+1e-7))
        self.assertEqual(native[0][0],'pct_partial_route',meta)
        self.assertAlmostEqual(native[0][1][-1][0],2.)
        # The synthetic heading rejection supplies no real unknown gap.
        # Native fallback is allowed to search, but common admission must not
        # dispatch a partial route without that required physical evidence.
        self.assertEqual(reason,'pct_partial_without_unknown_evidence',meta)
        self.assertEqual(path,[])
        self.assertEqual(len(meta['anchor_search']['attempts']),1)
        self.assertTrue(meta['anchor_search']['attempts'][0]['found'])
        self.assertEqual(meta['anchor_search']['complete_failure'],'goal_acceptance')

    def test_stop_validator_applies_to_both_full_and_partial_parking(self):
        a=self.adapter()
        native=[];original=a.plan
        def capture(*args,**kwargs):
            result=original(*args,**kwargs);native.append(result);return result
        with patch.object(a,'plan',side_effect=capture):
            reason,path,meta=a.plan_navigation(b'',1,(-1.,0.,.32),(3.,0.,.32),dict(
                stop_validator=lambda p:p[0]<=.5+1e-7))
        self.assertEqual(native[0][0],'pct_partial_route',meta)
        self.assertAlmostEqual(native[0][1][-1][0],.5)
        self.assertEqual(reason,'pct_partial_without_unknown_evidence',meta)
        self.assertEqual(path,[])
        self.assertFalse(meta['target_parking']['ready'])

    def test_invalid_start_is_not_replaced_with_a_fake_progress_anchor(self):
        a=self.adapter(end=12)
        reason,path,meta=a.plan_navigation(b'',1,(3.,0.,.32),(0.,0.,.32))
        self.assertEqual(reason,'pct_unsafe_start')
        self.assertEqual(path,[])
        self.assertEqual(meta['navigation_outcome'],'invalid_start')

    def test_no_safe_stop_and_timeout_remain_distinct_results(self):
        a=self.adapter(end=12)
        reason,path,meta=a.plan_navigation(b'',1,(-1.,0.,.32),(3.,0.,.32),dict(
            partial_stop_validator=lambda p:False))
        self.assertEqual(path,[])
        self.assertEqual(meta['navigation_outcome'],'blocked')
        reason,path,meta=a.plan_navigation(b'',1,(-1.,0.,.32),(3.,0.,.32),dict(budget=0.))
        self.assertEqual(path,[])
        self.assertEqual(meta['navigation_outcome'],'retry')


if __name__=='__main__':unittest.main()
