"""The production interface permits partials only for concrete unknown gaps."""
import unittest
from unittest.mock import patch
import numpy as np
from test_goal_progress import GoalProgressTest
from legbot_exploration.partial_progress import gap_component


class PartialProgressPolicyTest(unittest.TestCase):
    # Reuse map builders, not the legacy low-level API's broader semantics.
    adapter=GoalProgressTest.adapter
    patch=staticmethod(GoalProgressTest.patch)

    def gap_map(self,holes,walls=(),radius=.25):
        a=self.adapter();a.configure(dict(resolution=.2,robot_radius=radius,safety_margin=0.,maturity_min_points=1))
        cloud=[(x*.2,y*.2,z) for x in range(-8,9) for y in range(-8,9)
               if (x,y) not in holes and (x,y) not in walls for z in (0.,1.5)]
        cloud.extend((x*.2,y*.2,z*.05) for x,y in walls for z in range(31))
        a.integrate(np.asarray(cloud,np.float32).tobytes());a.prepare(b'',1)
        return a.map

    def test_one_unknown_voxel_is_not_a_robot_sized_gap(self):
        m=self.gap_map({(0,0)})
        result=gap_component(m,(0.,0.,0.),{})
        self.assertFalse(result['ready'],result)
        self.assertEqual(result['reason'],'gap_component_too_small')
        self.assertEqual(result['cells'],1)

    def test_large_but_one_voxel_wide_unknown_slit_between_walls_is_rejected(self):
        m=self.gap_map({(0,y) for y in range(-7,8)},
                       {(x,y) for x in (-1,1) for y in range(-7,8)})
        result=gap_component(m,(0.,0.,0.),{})
        self.assertFalse(result['ready'],result)
        self.assertEqual(result['reason'],'gap_opening_too_narrow')

    def test_diagonal_unknown_voxels_do_not_inflate_connected_area(self):
        m=self.gap_map({(0,0),(1,1)},radius=.15)
        result=gap_component(m,(0.,0.,0.),{})
        self.assertFalse(result['ready'],result)
        self.assertEqual(result['cells'],1)

    def test_broad_unknown_component_can_justify_observation_progress(self):
        m=self.gap_map({(x,y) for x in range(-3,4) for y in range(-3,4)})
        result=gap_component(m,(0.,0.,0.),{})
        self.assertTrue(result['ready'],result)
        self.assertEqual(result['cells'],result['required_cells'])
    def test_missing_strip_has_a_concrete_partial_certificate(self):
        for resolution in (.1,.2):
            with self.subTest(resolution=resolution):
                a=self.adapter();a.configure(dict(resolution=resolution,robot_radius=.15,safety_margin=0.,maturity_min_points=1))
                self.patch(a,-20,12,1)
                reason,path,metadata=a.plan_navigation(b'',1,(-1.,0.,.32),(3.,0.,.32))
                self.assertEqual(reason,'pct_partial_route',metadata)
                self.assertTrue(metadata['partial_admission']['ready'])
                self.assertTrue(metadata['partial_admission']['unknown_blockers'])
                self.assertTrue(path)

    def test_ordinary_floor_native_partial_keeps_its_floor_and_gap_evidence(self):
        a=self.adapter();self.addCleanup(a.close);self.patch(a,-20,12,1)
        reason,path,meta=a.plan_navigation(b'',1,(-1.,0.,.32),(3.,0.,.32),
                                         dict(floor=(0.,.08),require_observation=False))
        self.assertEqual(reason,'pct_partial_route',meta)
        self.assertTrue(path)
        self.assertTrue(all(abs(p[2]-.32)<=.08 for p in path))
        self.assertTrue(meta['partial_admission']['gap_certificates'])
        self.assertTrue(all(abs(p[2])<=.08 for p in meta['partial_admission']['unknown_blockers']))

    def test_upstairs_frontier_cannot_use_a_downstairs_safe_partial(self):
        a=self.adapter();self.addCleanup(a.close);self.patch(a,-20,40,1)
        # Reproduce the bad task: frontier G=1.48 m, segment body Z=.336 m.
        path=[[-1.,0.,1.80],[0.,0.,.336]]
        with patch.object(a,'plan',return_value=('pct_partial_route',path,{})) as planner:
            reason,result,meta=a.plan_navigation(b'',1,(-1.,0.,1.80),(3.,0.,1.80),
                                                dict(floor=(1.48,.08),require_observation=False))
        self.assertEqual(planner.call_args.args[4],(1.48,.08))
        self.assertEqual(result,[],meta)
        self.assertEqual(reason,'pct_partial_route_outside_floor')
        self.assertEqual(meta['unknown_blockers'],[])

    def test_same_floor_endpoint_cannot_hide_a_downstairs_intermediate_route(self):
        a=self.adapter();self.addCleanup(a.close);self.patch(a,-20,40,1)
        path=[[-1.,0.,1.80],[0.,0.,.336],[1.,0.,1.80]]
        with patch.object(a,'plan',return_value=('pct_partial_route',path,{})):
            reason,result,meta=a.plan_navigation(b'',1,(-1.,0.,1.80),(3.,0.,1.80),
                                                dict(floor=(1.48,.08)))
        self.assertEqual(result,[],meta)
        self.assertEqual(reason,'pct_partial_route_outside_floor')

    def test_other_floor_unknown_patch_cannot_authorize_same_floor_progress(self):
        a=self.adapter();self.addCleanup(a.close);self.patch(a,-20,40,1)
        meta=dict(unknown_blockers=[[.5,0.,-1.5]])
        with patch.object(a,'plan',return_value=('pct_partial_route',[[-1.,0.,.32],[0.,0.,.32]],meta)):
            reason,path,result=a.plan_navigation(b'',1,(-1.,0.,.32),(3.,0.,.32),dict(floor=(0.,.08)))
        self.assertFalse(path,result)
        self.assertEqual(reason,'pct_partial_without_unknown_evidence')
        self.assertEqual(result['unknown_blockers'],[])

    def test_known_target_wall_does_not_authorize_a_safe_prefix(self):
        a=self.adapter();self.patch(a,-20,40,1)
        a.integrate(np.array([(3.,y*.1,z*.05) for y in range(-5,6) for z in range(31)],np.float32).tobytes())
        a.prepare(b'',2)
        reason,path,metadata=a.plan_navigation(b'',2,(-1.,0.,.32),(3.,0.,.32))
        self.assertEqual(path,[],metadata)
        self.assertEqual(reason,'pct_partial_goal_known_obstacle',metadata)
        self.assertFalse(metadata['partial_admission']['ready'])
        self.assertEqual(metadata['unknown_blockers'],[])

    def test_closed_known_wall_does_not_keep_advancing_toward_it(self):
        a=self.adapter();self.patch(a,-20,40,1)
        a.integrate(np.array([(1.5,y*.1,z*.05) for y in range(-14,15) for z in range(31)],np.float32).tobytes())
        a.prepare(b'',2)
        reason,path,metadata=a.plan_navigation(b'',2,(-1.,0.,.32),(3.,0.,.32))
        self.assertEqual(path,[],metadata)
        self.assertNotEqual(reason,'pct_partial_route')
        if 'partial_admission' in metadata:self.assertFalse(metadata['partial_admission']['ready'])

    def test_a_wall_across_the_straight_line_does_not_reject_a_complete_detour(self):
        a=self.adapter();self.patch(a,-20,40,1)
        a.integrate(np.array([(1.,y*.1,z*.05) for y in range(-3,4) for z in range(31)],np.float32).tobytes())
        a.prepare(b'',2)
        reason,path,metadata=a.plan_navigation(b'',2,(-1.,0.,.32),(3.,0.,.32))
        self.assertEqual(reason,'ok',metadata)
        self.assertTrue(path)
        self.assertFalse(metadata.get('partial',False))
        self.assertNotIn('partial_admission',metadata)

    def test_timeout_alone_is_not_a_partial_certificate(self):
        a=self.adapter();self.patch(a,-20,40,1)
        meta=dict(anchor_search={'timed_out':True},unknown_blockers=[])
        with patch.object(a,'plan',return_value=('pct_partial_route',[[-1.,0.,.32],[0.,0.,.32]],meta)):
            reason,path,metadata=a.plan_navigation(b'',1,(-1.,0.,.32),(3.,0.,.32))
        self.assertEqual(path,[])
        self.assertEqual(reason,'pct_planning_timeout')
        self.assertTrue(metadata['partial_candidate_rejected'])
        self.assertNotIn('partial_admission',metadata)


if __name__=='__main__':unittest.main()
