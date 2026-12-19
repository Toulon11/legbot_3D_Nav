"""Moving primary-LiDAR queries never manufacture or forget support nodes."""
import math
import unittest
from unittest.mock import patch

from legbot_exploration.fixed_layer_map import MapSettings
from legbot_exploration.interval_map import IntervalLayerMap


def mapping(native=False):
    return IntervalLayerMap(MapSettings(maturity_min_points=1,robot_radius=0.,safety_margin=0.,
        traversability_kernel_size=3,inflation_kernel_size=1),native_updates=native)


def room(heights=(0.,2.), missing=()):
    return [(x*.1,y*.1,z) for x in range(-3,4) for y in range(-3,4)
            if (x,y) not in missing for z in heights]


class RadarHeightFrontiersTest(unittest.TestCase):
    def test_same_floor_query_includes_real_sources_on_both_sides_of_cut(self):
        m=mapping()
        m.integrate([(x*.1,y*.1,z) for x in range(-15,16) for y in range(-12,13)
            if (x,y) not in {(-8,0),(8,0)}
            for z in ((.24 if x<0 else .26),2.,3.5)])
        m.build();index=m.frontier_index
        self.assertTrue({1,2}.issubset({key[0] for key in index.nodes}))
        def members(result):
            return {tuple(row['frontier'][:2]) for row in result['clusters']}
        expected=members(index.query(base=(-.5,0.,.25),floor=(.25,.08),evaluate_observers=False))
        actual=members(index.query(base=(-.5,0.,.25),floor=(.25,.08),selection_layer=1,
                                   evaluate_observers=False))
        self.assertIn((.8,0.),actual)
        self.assertEqual(actual,expected)
        self.assertTrue(all(abs(row['frontier'][2]-.25)<=.08 for row in
            index.query(base=(-.5,0.,.25),floor=(.25,.08),selection_layer=1,evaluate_observers=False)['clusters']))
        # Only the second cut retains work: a completed first cut must not
        # suppress this physical floor's remaining tasks or borrow upper G/C.
        for key in list(index.nodes):
            if key[0]==1:
                index.floor_blacklist.setdefault(key[1:3],set()).add(((.25,.08),index.nodes[key]))
        self.assertTrue(index.floor_work_available((.25,.08),selection_layer=1))

    def test_each_own_ground_has_an_independent_frontier_topology(self):
        m=mapping();m.integrate(room((0.,1.5,3.,4.5),missing={(0,0)}));m.build()
        self.assertEqual({k for k,i in m.frontier_index.slices.items() if i.nodes},{1,7,13})
        self.assertTrue(m.frontier_observed(1,(0,1)))
        self.assertFalse(m.frontier_observed(2,(0,1)))
        low=m.frontier_index.query(selection_layer=1,evaluate_observers=False)
        high=m.frontier_index.query(selection_layer=13,evaluate_observers=False)
        self.assertTrue(low['clusters']);self.assertTrue(high['clusters'])
        self.assertTrue({c['id'] for c in low['clusters']}.isdisjoint(c['id'] for c in high['clusters']))

    def test_upper_room_update_preserves_lower_node_and_planning_dependency(self):
        m=mapping();m.integrate(room((0.,1.5,3.,4.5)));m.set_frontier_query_height(.6);m.build()
        low=m._interval_nodes[0,0][1];low_cell=m.cell((1,0,0)).copy()
        version=m.planning_block_versions[1,0,0]
        m.integrate([(0.,0.,3.1)]);m.build()
        self.assertIs(m._interval_nodes[0,0][1],low)
        self.assertEqual(m.cell((1,0,0)).tobytes(),low_cell.tobytes())
        self.assertEqual(m.planning_block_versions[1,0,0],version)
        self.assertAlmostEqual(m._interval_nodes[0,0][13].ground,3.1,places=6)

    def test_sensor_height_never_aliases_a_passage_into_other_cuts(self):
        for native in (False,True):
            m=mapping(native);m.integrate(room((0.,1.03)));m.build()
            before=len(m.blocks),m.surface_records,m._interval_node_count
            for height in (.917,1.04,3.):
                m.set_frontier_query_height(height);m.build()
                row=m.frontier_cell(1,(0,0))
                self.assertAlmostEqual(float(row['G']),0.)
                self.assertAlmostEqual(float(row['C']),1.03,places=6)
                for k in (-3,4,20):self.assertIsNone(m.frontier_cell(k,(0,0)))
            self.assertEqual(before,(len(m.blocks),m.surface_records,m._interval_node_count))

    def test_height_crossing_does_not_relabel_frontiers_without_new_evidence(self):
        for native in (False,True):
            m=mapping(native)
            m.integrate([(x*.1,y*.1,z) for x in range(-3,4) for y in range(-3,4)
                         for z in ((0.,.8) if (x,y)==(0,0) else (1.,2.5))]);m.build()
            before=dict(m.frontier_index.nodes)
            for height in (.4,1.4,.4):
                m.set_frontier_query_height(height);m.build()
                self.assertTrue(m.frontier_observed(1,(0,0)))
                self.assertFalse(m.frontier_observed(5,(0,0)))
                self.assertEqual(before,m.frontier_index.nodes)

    def test_reuses_both_real_treads_without_new_ground_hits(self):
        m=mapping()
        m.integrate([(x*.1,y*.1,z) for x in range(-3,4) for y in range(-3,4)
                     for z in ((.12,2.) if x>0 else (0.,2.))])
        m.set_frontier_query_height(.7);m.build()
        count=m.accepted_frames
        m.set_frontier_query_height(.82);m.build()
        self.assertEqual(count,m.accepted_frames)
        self.assertAlmostEqual(float(m.frontier_cell(1,(-1,0))['G']),0.)
        self.assertAlmostEqual(float(m.frontier_cell(1,(1,0))['G']),.12,places=6)
        self.assertFalse(any(k[1:3] in ((-1,0),(1,0)) for k in m.frontier_index.nodes))

    def test_open_query_is_bounded_by_actual_clearance_and_strict_endpoints(self):
        m=mapping()
        m.integrate([(0.,0.,0.)],sensor_origin=(0.,0.,.9),body_height=.32)
        m.set_frontier_query_height(.8);m.build()
        node=next(iter(m._interval_nodes[0,0].values()))
        self.assertTrue(math.isnan(node.ceiling))
        self.assertIsNotNone(m.frontier_cell(1,(0,0)))
        self.assertIsNone(m.frontier_cell(10,(0,0)))
        self.assertIsNone(m.observed_at_height((0,0),node.clear_to,layer_hint=1))
        m.set_frontier_query_height(node.clear_to);m.build()
        self.assertIsNotNone(m.frontier_cell(1,(0,0)))
        self.assertTrue(math.isnan(m.cell((1,0,0))['C']))

    def test_real_hit_clears_owned_frontier_in_same_commit(self):
        m=mapping(True);m.integrate(room(missing={(0,0)}))
        m.set_frontier_query_height(.6);m.build()
        self.assertTrue(any(k[1:3]==(0,0) for k in m.frontier_index.nodes))
        before=len(m.blocks)
        self.assertTrue(m.cell((1,0,0))['unknown'],'allocated placeholder remains unknown')
        m.integrate([(0.,0.,0.),(0.,0.,2.)]);m.build()
        self.assertFalse(any(k[1:3]==(0,0) for k in m.frontier_index.nodes))
        self.assertEqual(before,len(m.blocks))

    def test_pending_surface_and_empty_allocated_cell_are_not_known(self):
        m=mapping();m.integrate(room(missing={(0,0)}))
        m.integrate([(0.,0.,2.82),(0.,0.,4.35)],sensor_origin=(0.,0.,2.),body_height=1.78)
        m.set_frontier_query_height(3.3);m.build()
        self.assertIsNone(m.frontier_cell(1,(0,0)))
        self.assertFalse(m._interval_nodes[0,0])
        self.assertTrue(m._pending_ground[0,0])

    def test_wall_and_its_eight_neighbors_cannot_be_frontiers(self):
        m=mapping(True);m.integrate(room(missing={(0,0),(1,0)}))
        m.integrate([(0.,0.,i*.1) for i in range(21)])
        m.set_frontier_query_height(.83);m.build()
        self.assertTrue(m.frontier_cell(5,(0,0))['solid'])
        self.assertTrue(math.isnan(m.frontier_cell(5,(0,0))['G']))
        self.assertFalse(any(k[1:3] in ((0,0),(1,0)) for k in m.frontier_index.nodes))

    def test_no_endpoint_crossing_does_not_scan_map_or_restart_clusters(self):
        m=mapping();m.integrate(room(missing={(0,0)}))
        m.set_frontier_query_height(.6);m.build()
        revision=m.frontier_index.revision;ids=set(m.frontier_index.clusters)
        with patch.object(m,'iter_cells',side_effect=AssertionError('whole map scan')):
            m.set_frontier_query_height(4.601);m.build()
        self.assertEqual(m.stats['frontier_height_changed_columns'],0)
        self.assertEqual(m.frontier_index.revision,revision)
        self.assertEqual(ids,set(m.frontier_index.clusters))
        self.assertAlmostEqual(m.frontier_query_height,4.601)


if __name__=='__main__':unittest.main()
