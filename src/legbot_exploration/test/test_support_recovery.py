"""Upward hints must not bypass parking conflicts or reset physical gap budgets."""
import unittest
from unittest.mock import patch
import numpy as np
import test_goal_progress as goal_fixture


class SupportRecoveryTest(unittest.TestCase):
    def adapter(self):
        a=goal_fixture.GoalProgressTest().adapter()
        goal_fixture.GoalProgressTest.patch(a,-10,10,1)
        return a

    def test_full_disk_finds_wall_even_with_missing_ground_and_early_rejection(self):
        a=self.adapter()
        a.integrate(np.asarray([(-.2,0.,z) for z in np.arange(0.,1.51,.05)],np.float32).tobytes())
        a.prepare(b'',2)
        # Outer disk extends beyond the known map; the wall must dominate
        # the classification even when centre admission reports missing.
        body=(0.,1.,.32)
        # Put a wall into the same outer disk while keeping its centre free.
        a.integrate(np.asarray([(-.2,1.,z) for z in np.arange(0.,1.51,.05)],np.float32).tobytes())
        a.prepare(b'',3)
        result=a._support_recovery().requirement(body)
        self.assertTrue(result['missing']);self.assertTrue(result['unsafe'])
        hint=(0.,1.,0.)
        with patch.object(a.map.support_targets,'candidates',return_value=[(1.,0.,0.,hint,1)]), \
             patch.object(a,'_arrival_area',return_value=dict(ready=False,reason='arrival_unknown_footprint',
                 unknown_blockers=[[0.,1.1,0.,1]])):
            views,blockers,pending=a._support_views((-.7,1.,-.13),.25,-.05,allow_partial=True)
        self.assertEqual(views,[]);self.assertEqual(blockers,[]);self.assertFalse(pending)
        self.assertEqual(a.metadata['support_search']['rejected'][0]['recovery_reason'],
                         'known_parking_conflict')

    def test_neighbour_stance_shares_two_unproductive_reviews(self):
        a=self.adapter();state=a._support_recovery();gap=[[1.2,0.,0.,1]]
        state.begin(gap)
        self.assertFalse(state.note(gap)['ready'])
        second=state.note([[1.3,0.,0.,1]])
        self.assertEqual(second['reason'],'support_gap_exhausted')
        self.assertFalse(state.available([[1.3,.1,0.,1]]))
        self.assertTrue(state.available([[1.3,.1,3.,13]]))
        self.assertTrue(state.available([[-1.3,0.,0.,1]]))

    def test_unrelated_hits_and_new_ceiling_do_not_reopen_gap(self):
        a=self.adapter();state=a._support_recovery();gap=[[1.2,0.,0.,1]]
        state.begin(gap);state.note(gap,exhausted=True)
        goal_fixture.GoalProgressTest.patch(a,-10,10,2)
        a.integrate(np.asarray([(1.2,0.,4.),(-.5,0.,3.),(-.5,0.,4.5)],np.float32).tobytes())
        a.prepare(b'',3)
        self.assertFalse(state.available(gap))
        a.integrate(np.asarray([(1.2,0.,0.),(1.2,0.,1.5)],np.float32).tobytes());a.prepare(b'',4)
        self.assertTrue(state.available(gap))

    def test_erasing_blocker_list_does_not_erase_original_missing_requirement(self):
        a=self.adapter();state=a._support_recovery();body=(1.2,0.,.32)
        state.begin(state.points(body,[[1.2,0.,0.,1]]))
        state.note(state.points(body,[[1.2,0.,0.,1]]))
        result=state.note(state.points(body,[]))
        self.assertEqual(result['reason'],'support_gap_exhausted')
        self.assertFalse(state.available(state.points((1.3,0.,.32),[])))

    def test_partial_dispatch_requires_actual_forward_progress_and_no_descent(self):
        a=self.adapter();state=a._support_recovery();target=(1.2,0.,0.);start=(-.5,0.,.32)
        self.assertTrue(state.permit(start,target,(.5,0.,0.),[])['ready'])
        self.assertFalse(state.permit(start,target,(-.5,0.,0.),[])['ready'])
        self.assertFalse(state.permit(start,target,(-.5,.5,0.),[])['ready'])
        self.assertFalse(state.permit(start,target,(.5,0.,-.1),[])['ready'])

    def test_bad_final_parking_and_scan_budget_do_not_veto_a_safe_progress_stop(self):
        a=self.adapter();state=a._support_recovery()
        # The route caller has admitted the intermediate stop. The bad
        # original target is classified separately and must be replaced later.
        with patch.object(state,'requirement',return_value=dict(unsafe=[(12,0)],missing=[])), \
             patch.object(state,'available',return_value=False):
            result=state.permit((-.5,0.,.32),(1.2,0.,0.),(.5,0.,0.),[])
        self.assertTrue(result['ready'],result)
        self.assertTrue(result['target_parking_conflict'])
        self.assertTrue(result['target_gap_exhausted'])

    def test_public_recovery_rechecks_original_stop_and_accepts_actual_repair(self):
        a=self.adapter();body=(1.2,0.,.32)
        call=lambda op,version=1,gaps=None:a.observation_task(b'',version,'support_recovery_'+op,
            0,body,0.,0.,gaps)
        call('begin',gaps=[[1.2,0.,0.,1]])
        self.assertFalse(call('note',gaps=[])['ready'])
        self.assertEqual(call('note',gaps=[])['reason'],'support_gap_exhausted')
        goal_fixture.GoalProgressTest.patch(a,11,20,2)
        self.assertTrue(a.observation_task(b'',2,'navigation_arrival',0,body,0.,.15)['ready'])
        self.assertEqual(call('note',2,[])['reason'],'support_parking_ready')

    def test_exhausted_scans_do_not_hide_a_measured_goal_from_safe_route_search(self):
        a=goal_fixture.GoalProgressTest().adapter()
        a.configure(dict(robot_radius=.15,safety_margin=0.,maturity_min_points=1,
                         traversability_kernel_size=3,inflation_kernel_size=1))
        low,high=4.027,4.166
        cloud=np.asarray([(x*.1,y*.1,z) for x in range(-20,7) for y in range(-12,13)
                          for z in (low if x<4 else high,6.)],np.float32)
        a.integrate(cloud.tobytes());a.prepare(b'',1)
        point=(.6,0.,float(a.map.observed_cell((17,6,0))['G']))
        row=(1.,0.,-point[2],point,17)
        with patch.object(a.map.support_targets,'candidates',return_value=[row]):
            views,_,_=a._support_views((-1.,0.,low),.25,low+.08,allow_partial=True)
            self.assertTrue(views)
            body=(*point[:2],point[2]+.32);state=a._support_recovery();gaps=state.points(body)
            state.begin(gaps);state.note(gaps);state.note(gaps)
            views,blockers,_=a._support_views((-1.,0.,low),.25,low+.08,allow_partial=True)
            self.assertTrue(views)
            self.assertFalse(blockers, 'the exhausted scan must not be requested again')
            self.assertFalse(state.available(gaps), 'route search must not reset scan history')
            # A hint is not a route permit: the native planner must still
            # admit both the complete prefix and its stopping footprint.
            reason,path,meta=a.plan_navigation(b'',1,(-1.,0.,low+.32),body,
                dict(xy_tolerance=.15,allow_partial=True,minimum_stop_ground=low-.05))
            self.assertEqual(reason,'pct_partial_route',meta)
            self.assertTrue(meta['partial_admission']['ready'])
            self.assertTrue(a.observation_task(b'',1,'navigation_arrival',0,path[-1],0.,.15)['ready'])
            self.assertLess(path[-1][0],point[0])
            self.assertFalse(state.available(gaps))


if __name__=='__main__':unittest.main()
