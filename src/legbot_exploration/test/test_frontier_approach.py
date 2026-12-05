"""Frontier navigation is not observation success or permission to cross walls."""
import unittest
from unittest.mock import patch
import numpy as np
import test_goal_progress as goal_fixture
from test_floor_search_scopes import mapping,query,FLOOR,HOLES


class FrontierApproachTest(unittest.TestCase):
    def adapter(self,end=12):
        fixture=goal_fixture.GoalProgressTest();a=fixture.adapter();fixture.patch(a,-20,end,1)
        self.addCleanup(a.close);return a

    def test_direct_frontier_hint_uses_native_partial_only_for_large_unknown_gap(self):
        a=self.adapter()
        reason,path,meta=a.plan_navigation(b'',1,(-1.,0.,.32),(3.,0.,.32),dict(require_observation=False))
        self.assertEqual(reason,'pct_partial_route',meta)
        self.assertTrue(meta['partial_admission']['ready'])
        self.assertTrue(meta['partial_admission']['gap_certificates'])
        self.assertLess(path[-1][0],3.)
        self.assertTrue(a._arrival_area(path[-1],.15,None)['ready'])

    def test_known_target_wall_cannot_be_relabelled_unknown_progress(self):
        a=self.adapter(40)
        wall=[(3.,y*.1,z) for y in range(-12,13) for z in np.arange(0.,1.51,.05)]
        a.integrate(np.asarray(wall,np.float32).tobytes());a.prepare(b'',2)
        reason,path,meta=a.plan_navigation(b'',2,(-1.,0.,.32),(3.,0.,.32),dict(require_observation=False))
        self.assertFalse(path,meta)
        self.assertNotIn(reason,('ok','pct_partial_route'))

    def test_one_unknown_cell_does_not_authorize_partial_approach(self):
        fixture=goal_fixture.GoalProgressTest();a=fixture.adapter();self.addCleanup(a.close)
        points=[(x*.1,y*.1,z) for x in range(-20,41) for y in range(-12,13)
                for z in (0.,1.5) if not(x==30 and y==0 and z==0.)]
        a.integrate(np.asarray(points,np.float32).tobytes());a.prepare(b'',1)
        reason,path,meta=a.plan_navigation(b'',1,(-1.,0.,.32),(3.,0.,.32),dict(require_observation=False))
        self.assertFalse(path,meta)
        self.assertEqual(reason,'pct_partial_unknown_gap_insufficient',meta)
        index=a.map.frontier_index
        cid=next(cid for cid,c in index.physical_tasks()[0].items()
                 if any(key[1:3]==(30,0) for key in c['members']))
        result=a.observation_task(b'',1,'floor_retire:'+reason,cid,(-1.,0.,.32),0.,0.)
        self.assertTrue(result['ready'],result)
        self.assertGreater(result['retired_members'],0)
        self.assertTrue(index.floor_retired_routes)

    def test_cached_downstairs_route_is_rejected_for_an_upstairs_task(self):
        a=self.adapter(40)
        points=[(x*.1,y*.1,z) for x in range(-20,41) for y in range(-12,13)
                for z in (0.,1.5,3.)]
        a.integrate(np.asarray(points,np.float32).tobytes());a.prepare(b'',2)
        start=(-1.,0.,1.82)
        self.assertTrue(a._admission(start,floor=(1.5,.08))['ready'])
        # XY-valid and supported downstairs does not make a cached route
        # relevant to this upstairs task, even when the endpoint XY is close.
        self.assertFalse(a.route_ready(b'',2,start,[start,[-.9,0.,.32]],floor=(1.5,.08)))
        self.assertEqual(a.route_validation_reason,'route_height_outside_floor')

    def test_zero_motion_does_not_reopen_failed_observations(self):
        a=self.adapter()
        with patch.object(a.map.frontier_index,'retry_after_approach') as retry:
            result=a.observation_task(b'',1,'floor_approach_arrived',17,(0.,0.,.32),0.,.15,
                                      [[.02,0.,.32,0]])
            self.assertFalse(result['ready']);retry.assert_not_called()

    def test_safe_new_stance_reopens_only_selected_task_without_completing_it(self):
        m=mapping(HOLES | {(12,y) for y in range(-2,3)});index=m.frontier_index
        result=query(index)
        ids=[c['id'] for c in result['clusters']]
        self.assertGreaterEqual(len(ids),2)
        for cid in ids:
            for key in index.task_cluster(cid)['members']:
                index.floor_blacklist.setdefault(key[1:3],set()).add((FLOOR,index.nodes[key]))
        keep={key[1:3] for key in index.task_cluster(ids[1])['members']}
        completed=dict(index.completed_views);records=m.surface_records
        self.assertGreater(index.retry_after_approach(ids[0]),0)
        self.assertTrue(all(xy in index.floor_blacklist for xy in keep))
        self.assertEqual(index.completed_views,completed)
        self.assertEqual(m.surface_records,records)


if __name__=='__main__':unittest.main()
