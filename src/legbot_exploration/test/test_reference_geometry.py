import math
import time
import unittest
from types import SimpleNamespace
import numpy as np
from legbot_exploration.reference_geometry import GeometryOptions,refine_geometry
from legbot_exploration.literature_metrics import path_geometry
from legbot_exploration.online_pct import OnlinePct


class ReferenceGeometryTest(unittest.TestCase):
    corner=[(-.8,0.,.32),(-.4,0.,.32),(0.,0.,.32),(0.,.4,.32),(0.,.8,.32)]

    def optimize(self,path=None,clearance=lambda p:.15,safe=lambda a,b:True,**settings):
        return refine_geometry(path or self.corner,clearance,safe,.2,.03,GeometryOptions(budget_ms=1000.,**settings))

    def test_open_corner_smooths_without_changing_endpoint_height_or_trust_region(self):
        result,stats=self.optimize()
        self.assertTrue(stats['accepted'],stats)
        self.assertEqual(result[0],list(self.corner[0]));self.assertEqual(result[-1],list(self.corner[-1]))
        self.assertEqual([p[2] for p in result],[p[2] for p in self.corner])
        self.assertLess(path_geometry(result)['max_curvature_m_inv'],path_geometry(self.corner)['max_curvature_m_inv'])
        self.assertLess(stats['objective'],stats['baseline_objective'])
        self.assertLessEqual(np.linalg.norm(np.asarray(result)[:,:2]-np.asarray(self.corner)[:,:2],axis=1).max(),.2+1e-9)

    def test_soft_clearance_moves_straight_reference_away_from_wall(self):
        path=[(i*.2,.5,.32) for i in range(11)]
        result,stats=self.optimize(path,clearance=lambda p:p[1]-.45)
        self.assertTrue(stats['accepted'],stats)
        self.assertGreater(max(p[1] for p in result),.5)
        self.assertGreaterEqual(stats['min_extra_clearance_lower_bound_m'],stats['baseline_min_extra_clearance_lower_bound_m']-1e-7)

    def test_soft_preference_does_not_close_narrow_corridor(self):
        path=[(i*.2,0.,.32) for i in range(8)]
        result,stats=self.optimize(path,clearance=lambda p:.03-abs(p[1]),
            safe=lambda a,b:abs(a[1])<=.03 and abs(b[1])<=.03)
        self.assertEqual(result,[list(p) for p in path]);self.assertEqual(stats['reason'],'no_improvement')

    def test_segment_validator_blocks_cutting_inside_corner(self):
        def allowed(p):return p[0]<=1e-8 or p[1]>=-1e-8
        path=[(-.8,-.8,.32),(-.4,-.8,.32),(0.,-.8,.32),(0.,-.4,.32),(0.,0.,.32),(.4,0.,.32),(.8,0.,.32)]
        def segment(a,b):
            return all(allowed(np.asarray(a)+(np.asarray(b)-a)*t) for t in np.linspace(0,1,101))
        result,stats=self.optimize(path,safe=segment)
        self.assertTrue(all(segment(a,b) for a,b in zip(result[:-1],result[1:])),stats)

    def test_step_approach_departure_and_all_heights_are_fixed(self):
        path=[(-.6,0.,.32),(-.4,.1,.32),(-.2,0.,.32),(0.,0.,.44),(.2,.1,.44),(.4,0.,.44)]
        result,stats=self.optimize(path)
        self.assertEqual(result,[list(p) for p in path]);self.assertEqual(stats['locked_points'],len(path))

    def test_expired_budget_or_missing_evidence_returns_original(self):
        def slow(p):raise TimeoutError()
        for query,reason in ((slow,'budget_exhausted'),(lambda p:None,'missing_clearance_evidence')):
            result,stats=self.optimize(clearance=query)
            self.assertEqual(result,[list(p) for p in self.corner]);self.assertFalse(stats['accepted'])
            self.assertEqual(stats['reason'],reason)

    def test_final_revalidation_failure_rolls_back_all_updates(self):
        # The fixed first endpoint is read once during baseline inspection,
        # once for vertex costs, and again only during final full inspection.
        calls=[0]
        def gap(p):
            if p==self.corner[0]:calls[0]+=1
            if calls[0]>=3:raise TimeoutError()
            return .15
        result,stats=self.optimize(clearance=gap)
        self.assertEqual(result,[list(p) for p in self.corner]);self.assertFalse(stats['accepted'])
        self.assertGreater(stats['accepted_updates'],0)
        self.assertEqual(stats['reason'],'budget_exhausted')

    def test_adapter_clearance_uses_physical_wall_and_subtracts_envelope_once(self):
        a=OnlinePct.__new__(OnlinePct)
        s=SimpleNamespace(robot_radius=.35,safety_margin=.05,resolution=.2,step_max=.16,
            minimum_clearance=.5,surface_noise_tolerance=.03)
        a.reference_height=.32;a.prepare=lambda *args:None
        a.map=SimpleNamespace(settings=s,indices=lambda p:(0,0),position=lambda key:np.array([key[1]*.2,key[2]*.2]),
            body_obstacle=lambda xy,g:(0.,2.) if xy==(3,0) else None)
        a._admission=lambda p,**kwargs:dict(ready=True,ground_z=0.,clearance=2.)
        gap,segment=a.reference_geometry_queries(b'',1,.15)
        self.assertAlmostEqual(gap((0.,0.,.32)),.1)
        self.assertTrue(segment((0.,0.,.32),(.2,0.,.32)))
        self.assertFalse(segment((0.,0.,.32),(.2,0.,1.78)))

    def test_soft_clearance_regression_inside_segment_rejects_entire_proposal(self):
        def gap(p):return .1 if -.24<p[0]<-.16 and .04<p[1]<.2 else .15
        result,stats=self.optimize(clearance=gap)
        self.assertEqual(result,[list(p) for p in self.corner])
        self.assertEqual(stats['reason'],'clearance_regression');self.assertFalse(stats['accepted'])


class NativeMapReferenceGeometryTest(unittest.TestCase):
    def adapter(self,wall=False,step=False):
        from ament_index_python.packages import get_package_share_directory
        a=OnlinePct(get_package_share_directory('pct_planner'))
        a.configure(dict(resolution=.2,compute_backend='cpu',slice_update_workers=1,
            maturity_min_points=1,robot_radius=.35,safety_margin=.05,
            traversability_kernel_size=5,inflation_kernel_size=7))
        points=[(x*.2,y*.2,z) for x in range(-16,17) for y in range(-16,17)
                for z in ((.12 if step and x>=0 else 0.),2.)]
        if wall:points += [(x*.2,0.,z) for x in range(-12,13) for z in np.arange(0.,1.81,.05)]
        a.integrate(np.asarray(points,np.float32).tobytes());a.prepare(b'',1)
        return a

    def test_real_committed_map_improves_open_corner_without_export_or_mutation(self):
        a=self.adapter();path=ReferenceGeometryTest.corner
        before=(a.map.revision,a.map.surface_records)
        result,stats=a.optimize_reference(b'',1,path[0],path,dict(budget_ms=1000.))
        self.assertTrue(stats['accepted'],stats)
        self.assertEqual((a.map.revision,a.map.surface_records),before)
        _,safe=a.reference_geometry_queries(b'',1,.15)
        self.assertTrue(all(safe(x,y) for x,y in zip(result[:-1],result[1:])))

    def test_real_wall_clearance_and_no_floor_borrowing(self):
        a=self.adapter(wall=True)
        path=[(i*.2,.8,.32) for i in range(-7,8)]
        result,stats=a.optimize_reference(b'',1,path[0],path,dict(budget_ms=1000.))
        gap,safe=a.reference_geometry_queries(b'',1,.15)
        self.assertTrue(all(safe(x,y) for x,y in zip(result[:-1],result[1:])),stats)
        self.assertIsNone(gap((0.,0.,.32)))
        self.assertFalse(safe((0.,.8,.32),(0.,.8,1.78)))

    def test_real_steps_keep_tread_transition_geometry(self):
        a=self.adapter(step=True)
        path=[(-.6,0.,.32),(-.4,0.,.32),(-.2,0.,.32),(0.,0.,.44),(.2,0.,.44),(.4,0.,.44)]
        result,stats=a.optimize_reference(b'',1,path[0],path,dict(budget_ms=1000.))
        self.assertEqual(result,[list(p) for p in path]);self.assertFalse(stats['accepted'])


if __name__=='__main__':unittest.main()
