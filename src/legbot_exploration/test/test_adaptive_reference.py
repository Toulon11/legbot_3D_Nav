import math
import time
import unittest
from types import SimpleNamespace
from legbot_exploration.reference_path import adaptive_reference
from legbot_exploration.online_pct import OnlinePct


class AdaptiveReference(unittest.TestCase):
    corner=[(0.,0.,.32),(.2,0.,.32),(.2,.2,.32),(.2,.4,.32),(.2,.6,.32)]
    def prepare(self,points=None,near=lambda p:False,safe=lambda a,b:True,deadline=None):
        return adaptive_reference(points or self.corner,(-.2,0.,.32),.5,20.,near,safe,
                                  time.monotonic()+1. if deadline is None else deadline)
    def test_open_sharp_corner_can_be_removed(self):
        points,stats=self.prepare()
        self.assertNotIn(self.corner[1],points)
        self.assertEqual(points[0],self.corner[0]);self.assertEqual(points[-1],self.corner[-1])
        self.assertEqual(stats['protected_corners'],0)
    def test_near_wall_restores_before_and_after_corner(self):
        points,stats=self.prepare(near=lambda p:True)
        self.assertEqual(points,self.corner)
        self.assertEqual(stats['protected_corners'],1)
    def test_restoration_follows_obstacles_beyond_old_fixed_length(self):
        route=[(-i*.2,0.,.32) for i in range(15,0,-1)]+[(0.,0.,.32)]+[(0.,i*.2,.32) for i in range(1,16)]
        # Near zone extends 2m on both sides; old 0.8m restoration lost points.
        result,stats=self.prepare(route,near=lambda p:math.hypot(p[0],p[1])<2.)
        for point in route:
            if math.hypot(point[0],point[1])<=2.:self.assertIn(point,result)
        self.assertLess(len(result),len(route))
        self.assertEqual(stats['protected_corners'],1)

    def test_first_raw_corner_includes_actual_pose_direction(self):
        points=self.corner[1:]
        result,stats=adaptive_reference(points,(0.,0.,.32),.8,20.,lambda p:True,lambda a,b:True,time.monotonic()+1.)
        self.assertEqual(result,points);self.assertEqual(stats['protected_corners'],1)
    def test_unsafe_or_unknown_shortcut_restores_original_points(self):
        shallow=[(0.,0.,.32),(.2,0.,.32),(.4,.02,.32),(.6,.06,.32),(.8,.12,.32)]
        points,stats=self.prepare(shallow,safe=lambda a,b:False)
        self.assertEqual(points,shallow);self.assertGreater(stats['restored_segments'],0)
    def test_height_transition_not_erased(self):
        stairs=[(i*.2,0.,.32+i*.1) for i in range(8)]
        self.assertEqual(self.prepare(stairs)[0],stairs)
    def test_floor_noise_does_not_mark_every_point_as_a_stair(self):
        points=[(i*.1,0.,.32+((i%2)*.0005)) for i in range(21)]
        result,stats=adaptive_reference(points,(-.1,0.,.32),.5,20.,lambda p:False,
            lambda a,b:True,time.monotonic()+1.,height_epsilon=.03)
        self.assertLess(len(result),len(points)/2)
        self.assertEqual(result[-1],points[-1])
        stairs=[(i*.2,0.,.32+i*.1) for i in range(8)]
        result,_=adaptive_reference(stairs,(-.1,0.,.32),.5,20.,lambda p:False,
            lambda a,b:True,time.monotonic()+1.,height_epsilon=.03)
        self.assertEqual(result,stairs)

    def test_budget_and_probe_timeout_keep_dense_route(self):
        self.assertEqual(self.prepare(deadline=0.)[0],self.corner)
        def timeout(p):raise TimeoutError()
        points,stats=self.prepare(near=timeout)
        self.assertEqual(points,self.corner);self.assertTrue(stats['budget_exhausted'])
    def test_real_adapter_batches_checks_without_map_export(self):
        backend=OnlinePct.__new__(OnlinePct)
        backend.map=SimpleNamespace(settings=SimpleNamespace(resolution=.2,step_max=.16,minimum_clearance=.5,robot_radius=.35,safety_margin=.05,surface_noise_tolerance=.03))
        backend.map.footprint_cells=lambda p,r:[(0,0,0)]
        backend.map.footprint_support=lambda layer,x,y,g:dict(unknown=False,solid=False)
        backend.prepare=lambda buffer,version:None
        backend._admission=lambda p,**kw:dict(ready=True,ground_z=0.,clearance=2.,layer=1)
        options=dict(spacing=.5,corner_degrees=20.,obstacle_margin=.2,budget_ms=1000.)
        points,stats=backend.prepare_reference(b'',17,(0.,0.,.32),self.corner,options)
        self.assertLess(len(points),len(self.corner));self.assertEqual(stats['map_version'],17)
        self.assertGreater(stats['checked_positions'],0)
        backend._admission=lambda p,**kw:dict(ready=not (.07<p[0]<.13 and .24<p[1]<.36),ground_z=0.,clearance=2.,layer=1)
        # The diagonal shortcut passes this obstacle; raw L-shape remains safe.
        points,stats=backend.prepare_reference(b'',18,(0.,0.,.32),self.corner,options)
        self.assertEqual(points,self.corner);self.assertGreater(stats['restored_segments'],0)

if __name__=='__main__':unittest.main()
