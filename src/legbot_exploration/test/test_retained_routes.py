"""A suspended comparison must revalidate geometry without another search."""
from pathlib import Path
from unittest.mock import patch
import unittest
import numpy as np
from legbot_exploration.online_pct import OnlinePct

PCT=Path(__file__).resolve().parents[3]/'install/pct_planner/share/pct_planner'

class RetainedRoutesTest(unittest.TestCase):
    def fixture(self,stairs=False):
        a=OnlinePct(str(PCT))
        a.configure({'robot_radius':.10,'safety_margin':0.,'maturity_min_points':1})
        points=np.asarray([(x*.1,y*.1,z) for x in range(-15,16) for y in range(-8,9)
            for z in ((.13 if stairs and x>=0 else 0.),1.5)]*3,dtype='float32')
        a.integrate(points.tobytes());a.prepare(b'',1)
        return a

    def test_complete_route_preserves_native_start_cell_for_offgrid_body(self):
        a=self.fixture();start=(-.73,.03,.32);target=(.7,.5,.32)
        reason,path,_=a.plan_navigation(b'',1,start,target,{'allow_partial':False})
        self.assertEqual(reason,'ok')
        anchor=a.map.position((0,*a.map.indices(start)))
        # Native A* does not export the start vertex. The adapter must restore
        # it, or the body is connected diagonally straight to the next vertex.
        np.testing.assert_allclose(path[0][:2],anchor,atol=1e-7)
        self.assertTrue(a.route_ready(b'',1,start,path),a.route_validation_reason)

    def test_cached_geometry_and_actual_connection_are_checked_without_astar(self):
        a=self.fixture();start=(-.7,0.,.32);target=(.7,0.,.32)
        reason,path,_=a.plan_navigation(b'',1,start,target)
        self.assertEqual(reason,'ok')
        with patch.object(a.planner,'plan',side_effect=AssertionError('second A* search')):
            self.assertTrue(a.route_ready(b'',1,start,path))
        wall=np.asarray([(0.,y*.1,z*.05) for y in range(-8,9) for z in range(31)]*3,dtype='float32')
        a.integrate(wall.tobytes());a.prepare(b'',2)
        self.assertFalse(a.route_ready(b'',2,start,path))

    def test_retained_route_preserves_real_step_geometry(self):
        a=self.fixture(stairs=True);start=(-.7,0.,.32);target=(.7,0.,.45)
        reason,path,_=a.plan_navigation(b'',1,start,target)
        self.assertEqual(reason,'ok')
        self.assertTrue(a.route_ready(b'',1,start,path))
        self.assertFalse(a.route_ready(b'',1,(0.,0.,1.32),path))

if __name__=='__main__':unittest.main()
