"""Physical clearance/terrain must not depend on the slice grid phase."""
import unittest
import math
import numpy as np
from legbot_exploration.fixed_layer_map import MapSettings
from legbot_exploration.interval_map import IntervalLayerMap


def mapping(native=True, **options):
    args=dict(resolution=.2,maturity_min_points=1,robot_radius=.35,safety_margin=.05,
              compute_backend='cpu',traversability_kernel_size=7,inflation_kernel_size=13)
    args.update(options)
    return IntervalLayerMap(MapSettings(**args),native_updates=native)


def phase_cloud():
    return [(x*.2,y*.2,z) for x in range(-8,9) for y in range(-8,9)
            for z in (2.86,3.02 if (x,y)==(0,0) else 2.98,4.34)]


def owner(m,xy):return min(m.column_layers[xy])


class PhysicalPassageTest(unittest.TestCase):
    def test_flat_floor_crossing_address_boundary_is_phase_invariant(self):
        for native in (False,True):
            outcomes=[]
            for origin in (0.,.1):
                m=mapping(native,origin_z=origin);m.integrate(phase_cloud());m.build()
                states=[]
                for xy in ((-1,0),(0,0),(1,0)):
                    k=owner(m,xy);row=m.cell((k,*xy));state=m.planning_state((k,*xy))
                    self.assertEqual(state[1],'ready',state)
                    self.assertFalse(row['solid']);states.append(state[0])
                    # Comparisons never allocate a copy of this node in the other cut.
                    self.assertEqual(len(m.column_layers[xy]),1)
                outcomes.append(states)
            np.testing.assert_allclose(*outcomes,atol=1e-8)

    def test_actual_wall_and_floating_beam_still_block_body(self):
        for native in (False,True):
            for low,high in ((2.98,4.3),(3.23,3.40)):
                m=mapping(native);m.integrate(phase_cloud());m.build()
                m.integrate([(0.,y*.2,z) for y in range(-6,7) for z in np.arange(low,high+.001,.025)])
                m.build();xy=(-1,0);state=m.planning_state((owner(m,xy),*xy))
                self.assertEqual(state[1],'known_obstacle_footprint',state)

    def test_normal_steps_do_not_need_a_fixed_number_of_flat_neighbors(self):
        for native in (False,True):
            m=mapping(native,robot_radius=0.,safety_margin=0.)
            m.integrate([(x*.2,y*.2,z) for x in range(-10,11) for y in range(-8,9)
                         for z in (2.6+max(x,0)//3*.13,5.)]);m.build()
            for x in range(-6,9):
                k=owner(m,(x,0));row=m.cell((k,x,0))
                self.assertTrue(row['feature_valid'],(x,k))
                self.assertLessEqual(row['terrain_cost'],20,(x,k,row))
                self.assertFalse(row['solid'])
                self.assertLessEqual(m.planning_cost((k,x,0)),20)

    def test_missing_gradient_is_not_an_entity_and_steep_terrain_does_not_inflate(self):
        for native in (False,True):
            m=mapping(native,robot_radius=0.,safety_margin=0.)
            m.integrate([(x*.2,y*.2,z) for x in range(-8,9) for y in range(-8,9)
                         for z in (2.76 if x<=0 else 2.98,4.34)]);m.build()
            k=owner(m,(1,0));edge=m.cell((k,1,0));flat=m.cell((k,3,0))
            self.assertEqual(edge['relief_cost'],50)
            self.assertFalse(edge['solid'])
            self.assertEqual(flat['terrain_cost'],0)
            self.assertEqual(flat['inflated_terrain_cost'],0)
            self.assertEqual(m.planning_state((k,1,0))[1],'terrain_limit')
            sparse=mapping(native,robot_radius=0.,safety_margin=0.)
            sparse.integrate([(0.,0.,2.98),(0.,0.,4.34)]);sparse.build()
            row=sparse.cell((owner(sparse,(0,0)),0,0))
            self.assertEqual(row['terrain_cost'],-1)
            self.assertFalse(row['solid'])

    def test_footprint_cannot_span_height_beyond_single_step(self):
        for native in (False,True):
            m=mapping(native)
            m.integrate([(x*.2,y*.2,z) for x in range(-8,9) for y in range(-8,9)
                         for z in (2.98+x*.14,6.)]);m.build()
            key=(owner(m,(0,0)),0,0)
            self.assertEqual(m.planning_state(key)[1],'terrain_limit')
            self.assertFalse(m.cell(key)['solid'])

    def test_thin_entity_update_invalidates_physical_footprint_cache(self):
        for native in (False,True):
            m=mapping(native)
            m.integrate([(x*.2,y*.2,z) for x in range(-8,9) for y in range(-8,9)
                         if (x,y)!=(0,0) for z in (2.98,4.34)]);m.build()
            m.integrate([(0.,0.,z) for z in (3.08,3.10,3.12)],sensor_origin=(0.,0.,2.5));m.build()
            key=(owner(m,(-1,0)),-1,0)
            self.assertFalse(m.obstacle_footprint(key))
            m.integrate([(0.,0.,3.18)],sensor_origin=(0.,0.,2.5));m.build()
            self.assertTrue(m.obstacle_footprint(key))
            self.assertEqual(m.planning_state(key)[1],'known_obstacle_footprint')

    def test_multistorey_evidence_is_not_used_as_neighbor_ground(self):
        for native in (False,True):
            m=mapping(native,robot_radius=0.,safety_margin=0.)
            m.integrate([(x*.2,y*.2,z) for x in range(-5,6) for y in range(-5,6)
                         if (x,y)!=(0,0) for z in (0.,1.5)])
            m.integrate([(0.,0.,1.5),(0.,0.,3.)]);m.build()
            upper=owner(m,(0,0));row=m.cell((upper,0,0))
            self.assertTrue(math.isnan(m.comparison_ground(upper,1,0,1.5)))
            self.assertFalse(row['feature_valid'])
            self.assertFalse(row['solid'])
            self.assertIsNone(m.observed_cell((1,0,0)))


if __name__=='__main__':unittest.main()
