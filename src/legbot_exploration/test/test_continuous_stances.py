"""Real interval-map admission and native A* for sub-cell parking stances."""
from pathlib import Path
import unittest
from dataclasses import replace
from unittest.mock import patch
import numpy as np
from legbot_exploration.online_pct import OnlinePct
from legbot_exploration.continuous_stances import refine_stances,terminal_connection

PCT=Path(__file__).resolve().parents[3]/'install/pct_planner/share/pct_planner'


def corridor(res=.2, height=None):
    a=OnlinePct(str(PCT))
    a.configure(dict(continuous_stances=True,resolution=res,robot_radius=.35,safety_margin=.05,
                     maturity_min_points=1,traversability_kernel_size=3,inflation_kernel_size=1))
    n=round(1.4/res)
    points=[(x*res,y*res,z) for x in range(n+1) for y in range(-round(2.4/res),round(2.4/res)+1)
            for z in ((height(x*res) if height else .13),2.8)]
    points += [(x,y*res,z) for x in (0.,1.4) for y in range(-round(2.4/res),round(2.4/res)+1)
               for z in np.arange(.13,2.8,.05)]
    a.integrate(np.asarray(points,'float32').tobytes());a.prepare(b'',1)
    return a


class ContinuousStancesTest(unittest.TestCase):
    def backend(self,*args,**kwargs):
        a=corridor(*args,**kwargs);self.addCleanup(a.close);return a

    def test_midpoint_passes_original_parking_disk_that_rejects_both_grid_centers(self):
        a=self.backend()
        for x in (.6,.8):self.assertFalse(a._arrival_area((x,0.,.45),.15,None)['ready'])
        extra=refine_stances(a.map,(.6,0.,.13),a.reference_height)
        self.assertIn((.7,0.,.13),extra)
        check=a._arrival_area((.7,0.,.45),.15,None)
        self.assertTrue(check['ready'],check);self.assertAlmostEqual(check['stop_radius'],.55)
        # A larger task tolerance is not silently replaced with 15 cm.
        self.assertFalse(a._arrival_area((.7,0.,.45),.25,None)['ready'])

    def test_native_route_preserves_continuous_target_and_validates_connector(self):
        a=self.backend();target=(.7,0.,.45)
        reason,path,metadata=a.plan(b'',1,(.6,-1.,.45),target,navigation_options={'xy_tolerance':.15})
        self.assertEqual(reason,'ok',metadata)
        np.testing.assert_allclose(path[-1],target,rtol=0,atol=1e-9)
        self.assertAlmostEqual(path[-2][0],.6)
        self.assertTrue(metadata['target_parking']['ready'])
        self.assertTrue(a.route_ready(b'',1,(.6,-1.,.45),path,tolerance=.15),a.route_validation_reason)

    def test_failed_connector_does_not_poison_neighbor_target_in_same_grid_cell(self):
        a=self.backend();start=(.6,-1.,.45)
        self.assertEqual(tuple(a.map.indices((.62,0))),tuple(a.map.indices((.69,0))))
        reason,_,_=a.plan(b'',1,start,(.62,0.,.45),navigation_options={'xy_tolerance':.15})
        self.assertNotEqual(reason,'ok')
        reason,path,metadata=a.plan(b'',1,start,(.69,0.,.45),navigation_options={'xy_tolerance':.15})
        self.assertEqual(reason,'ok',metadata);self.assertFalse(metadata['anchor_search'].get('cached_disconnection',False))
        self.assertAlmostEqual(path[-1][0],.69)

    def test_refinement_does_not_average_adjacent_stair_heights(self):
        a=self.backend(height=lambda x:.13 if x<.7 else .26)
        extra=refine_stances(a.map,(.6,0.,.13),a.reference_height)
        self.assertFalse(any(abs(p[0]-.7)<1e-7 for p in extra))
        self.assertTrue(all(p[2]==.13 for p in extra))

    def test_half_grid_offsets_adapt_to_resolution(self):
        for res in (.1,.2):
            a=self.backend(res)
            extra=refine_stances(a.map,(.6,0.,.13),a.reference_height)
            self.assertTrue(extra)
            self.assertTrue(all(abs(p[0]-.6)<=res*.5+1e-7 and abs(p[1])<=res*.5+1e-7 for p in extra))
            self.assertTrue(any(abs(p[0]-(.6+res*.5))<1e-7 for p in extra))

    def test_support_search_returns_fully_admitted_midpoint_with_task_tolerance(self):
        a=self.backend();seed=(0.,0.,0.,(.6,0.,.13),1)
        with patch.object(a.map.support_targets,'candidates',return_value=[seed]):
            views,_,pending=a._support_views((.6,-1.,0.),.25,.08,budget=1.,tolerance=.15)
        self.assertTrue(views);self.assertTrue(any(abs(p[0]-.7)<1e-7 for p in views))
        self.assertGreater(a.metadata['support_search']['continuous_candidates'],0)
        self.assertEqual(a.metadata['support_search']['xy_tolerance'],.15)
        for p in views:self.assertTrue(a._arrival_area((*p[:2],p[2]+.32),.15,None)['ready'])

    def test_connector_checks_interior_and_never_crosses_a_known_conflict(self):
        a=self.backend();original=a.map.point_safe_check
        def check(point,*args,**kwargs):
            if .62<float(point[0])<.68:return dict(ready=False,reason='known_obstacle')
            return original(point,*args,**kwargs)
        with patch.object(a.map,'point_safe_check',side_effect=check):
            self.assertFalse(terminal_connection(a.map,(.6,0.,.13),(.7,0.,.13)))
        self.assertFalse(terminal_connection(a.map,(.6,0.,.13),(1.,0.,.13)))

    def test_frontier_band_search_validates_and_returns_continuous_observers(self):
        a=self.backend();a.map.settings=replace(a.map.settings,floor_observation_band_search=True)
        result=a.frontiers(b'',1,(.6,-1.,.45),.3,query_budget=.3,floor=(.13,.08),
            floor_selection=(.15,1.5,1.5,False,4,.16,.08))
        found=[c for c in result['clusters'] if c.get('observations')]
        self.assertTrue(found)
        for cluster in found:
            self.assertTrue(cluster['band_search'])
            self.assertEqual(len(cluster['observations']),len(cluster['observation_band_scores']))
            for pose in cluster['observations']:
                self.assertAlmostEqual(pose[0],.7)
                self.assertTrue(a._arrival_area((*pose[:2],pose[2]+.32),.15,None)['ready'])


if __name__=='__main__':unittest.main()
