"""Slice roles and physical route retirement must survive query/cursor changes."""
import math
import unittest
import numpy as np
from legbot_exploration.fixed_layer_map import MapSettings
from legbot_exploration.interval_map import IntervalLayerMap


def make(native=False, holes=()):
    m=IntervalLayerMap(MapSettings(maturity_min_points=1,robot_radius=0.,safety_margin=0.,
        compute_backend='cpu',traversability_kernel_size=3,inflation_kernel_size=1),native_updates=native)
    m.integrate([(x*.1,y*.1,z) for x in range(-8,9) for y in range(-8,9)
                 if (x,y) not in holes for z in (0.,1.5)])
    m.build()
    return m


class SliceOwnershipRetirementTest(unittest.TestCase):
    def test_sensor_z_does_not_reclassify_lower_passage_as_upper_support(self):
        for native in (False,True):
            m=make(native,holes={(0,0)})
            # Measured lower G and an underside C, no upper-surface return.
            m.integrate([(0.,0.,0.),(0.,0.,1.5)],sensor_origin=(0.,0.,.8),body_height=.32)
            m.integrate([(0.,0.,3.)],sensor_origin=(0.,0.,2.3),body_height=1.82)
            m.set_frontier_query_height(2.3);m.build()
            self.assertIsNotNone(m.observed_cell((1,0,0)))
            k=m.surface_observation.first_ground_slice(1.5)
            self.assertIsNone(m.observed_cell((k,0,0)))
            raw=m.cell((k,0,0))
            self.assertTrue(raw is None or not raw['solid'])
            self.assertFalse(m.surface_observation.has_frontier_ground((0,0),1.5,layer=k))
            self.assertIsNone(m.frontier_cell(k,(0,0)))
            # A genuine hit from above may establish that slice's own G.
            m.integrate([(0.,0.,1.5)],sensor_origin=(0.,0.,2.3),body_height=1.82);m.build()
            self.assertAlmostEqual(m.observed_cell((k,0,0))['G'],1.5)
            self.assertAlmostEqual(m.observed_cell((1,0,0))['G'],0.)
            self.assertIsNone(m.observed_cell((k+1,0,0)))

    def test_upper_terrain_cannot_borrow_lower_flat_gradient(self):
        for native in (False,True):
            m=make(native)
            low=m.observed_cell((1,0,0)).copy()
            # Upper support exists only at centre: lower neighbors do not
            # make its missing same-slice gradient become flat/safe.
            m.integrate([(0.,0.,1.5),(0.,0.,3.)]);m.build()
            k=m.surface_observation.first_ground_slice(1.5)
            upper=m.cell((k,0,0))
            self.assertFalse(upper['feature_valid'])
            self.assertFalse(upper['solid'])
            self.assertEqual(m.observed_cell((1,0,0))['G'],low['G'])

    def test_retirement_is_physical_and_not_reset_by_comparison_or_map_frames(self):
        for reason in ('pct_partial_goal_known_obstacle','pct_partial_known_barrier',
                       'pct_partial_without_unknown_evidence','pct_partial_unknown_gap_insufficient'):
            m=make(holes={(0,0)});index=m.frontier_index
            cid=next(cid for cid,c in index.physical_tasks()[0].items()
                     if any(k[1:3]==(0,0) for k in c['members']))
            members=dict((k,index.nodes[k]) for k in index.task_cluster(cid)['members'])
            self.assertGreater(index.retire_floor_route(cid,reason),0)
            for window in (None,(1.,1.,1.)):
                result=index.query((0.,0.,0.),window_size=window,floor=(0.,.08),
                                   selection_layer=1,evaluate_observers=False)
                self.assertNotIn(cid,{c['id'] for c in result['clusters']})
            self.assertTrue(all(index.route_retired(None,k) for k in members))
            for _ in range(3):
                m.set_frontier_query_height(.8);m.build()
                index.retry_after_approach(cid)
                self.assertTrue(all(index.route_retired(None,k) for k in members))
            m.integrate([(40.,40.,0.),(40.,40.,1.5)]);m.build()
            self.assertTrue(index.floor_route_retirements)
            # Rebuild gives new component IDs; history follows physical evidence.
            m._rebuild_pending=True;m.build()
            current=index.remaining_floor_members(members)
            self.assertTrue(current)
            self.assertTrue(all(index.route_retired(None,k) for k in current))
            # Genuine nearby new support reopens; it does not erase obstacles.
            m.integrate([(0.,0.,0.),(0.,0.,1.5)]);m.build()
            self.assertFalse(index.floor_route_retirements)
            self.assertFalse(index.floor_retired_routes)

    def test_improved_clearance_reopens_without_inventing_a_new_ground(self):
        m=IntervalLayerMap(MapSettings(maturity_min_points=1,robot_radius=0.,safety_margin=0.,
            compute_backend='cpu',traversability_kernel_size=3,inflation_kernel_size=1),native_updates=False)
        for x in range(-4,5):
            for y in range(-4,5):
                m.integrate([(x*.1,y*.1,0.)],sensor_origin=(x*.1,y*.1,.8),body_height=.32)
        m.build();i=m.frontier_index
        cid=next(iter(i.physical_tasks()[0]))
        self.assertGreater(i.retire_floor_route(cid,'pct_partial_without_unknown_evidence'),0)
        m.integrate([],sensor_origin=(0.,0.,.8),free_rays=[(0.,0.,1.2)])
        m.build()
        self.assertFalse(i.floor_route_retirements)
        self.assertEqual(m.observed_cell((1,0,0))['G'],0.)
        self.assertTrue(math.isnan(m.cell((1,0,0))['C']))

    def test_timeout_never_retires_a_cluster(self):
        m=make(holes={(0,0)});i=m.frontier_index
        cid=next(iter(i.physical_tasks()[0]))
        self.assertEqual(i.retire_floor_route(cid,'pct_planning_timeout'),0)
        self.assertFalse(i.floor_retired_routes)


if __name__=='__main__':unittest.main()
