"""Source-specific known tread matching without materializing slice aliases."""
import math
import unittest
import numpy as np
from legbot_exploration.fixed_layer_map import MapSettings
from legbot_exploration.interval_map import IntervalLayerMap
from legbot_exploration.pct_frontier_index import rebuild_frontiers


def mapping(native=True,block_size=32,holes=(),query_height=None,**options):
    settings=dict(resolution=.2,maturity_min_points=1,robot_radius=0.,safety_margin=0.,
                  traversability_kernel_size=3,inflation_kernel_size=1,
                  compute_backend='cpu',block_size=block_size)
    settings.update(options)
    m=IntervalLayerMap(MapSettings(**settings),native_updates=native)
    if query_height is not None:m.set_frontier_query_height(query_height)
    m.integrate([(x*.2,y*.2,z) for x in range(-7,8) for y in range(-5,6)
                 if (x,y) not in holes for z in (.24 if x<=0 else .37,2.)])
    m.build();return m


def owner(m,xy):return min(m.column_layers[xy])


class FrontierStepReuseTest(unittest.TestCase):
    def test_known_treads_across_slice_seam_do_not_generate_frontiers(self):
        for native in (False,True):
            with self.subTest(native=native):
                m=mapping(native,query_height=.8);lower=owner(m,(0,0));upper=owner(m,(1,0))
                self.assertNotEqual(lower,upper)
                for k,xy,height in ((lower,(1,0),.24),(upper,(0,0),.37)):
                    self.assertIsNone(m.frontier_cell(k,xy))
                    self.assertTrue(m.frontier_step_observed(k,xy,height))
                    self.assertNotIn(xy,m.layers[k].frontiers.by_column)
                self.assertTrue(m.frontier_index.nodes,'unmeasured outer boundary remains')
                self.assertEqual(dict(m.frontier_index.nodes),dict(rebuild_frontiers(m).nodes))
                if native:self.assertEqual(m.query_batch_stats.get('backend'),'native_interval_queries')

    def test_matching_never_allocates_or_changes_gc_or_planning_admission(self):
        m=mapping();k=owner(m,(0,0));xy=(1,0)
        before={key:block.tobytes() for key,block in m.blocks.items()}
        owners={p:set(v) for p,v in m.column_layers.items()}
        state=m.planning_state((k,*xy))
        for _ in range(3):self.assertTrue(m.frontier_step_observed(k,xy,.24))
        self.assertEqual(before,{key:block.tobytes() for key,block in m.blocks.items()})
        self.assertEqual(owners,m.column_layers)
        self.assertEqual(state,m.planning_state((k,*xy)))
        self.assertIsNone(m.observed_cell((k,*xy)))
        self.assertTrue(math.isnan(m.cell((k,*xy))['G']))

    def test_real_unknown_hole_still_generates_a_frontier(self):
        for native in (False,True):
            m=mapping(native,holes={(4,0)});k=owner(m,(3,0))
            self.assertFalse(m.frontier_step_observed(k,(4,0),.37))
            self.assertIn((4,0),m.layers[k].frontiers.by_column)

    def test_new_measured_step_retires_existing_seam_frontier_incrementally(self):
        for native in (False,True):
            m=mapping(native,holes={(1,0)});k=owner(m,(0,0))
            self.assertIn((1,0),m.layers[k].frontiers.by_column)
            m.integrate([(.2,0.,.37),(.2,0.,2.)]);m.build()
            self.assertIsNone(m.frontier_cell(k,(1,0)))
            self.assertNotIn((1,0),m.layers[k].frontiers.by_column)
            self.assertEqual(dict(m.frontier_index.nodes),dict(rebuild_frontiers(m).nodes))

    def test_match_is_per_source_not_a_column_wide_known_flag(self):
        m=mapping();k=owner(m,(1,0));xy=(0,0)
        self.assertTrue(m.frontier_step_observed(k,xy,.37))
        self.assertFalse(m.frontier_step_observed(k,xy,.49))
        sources=[(1,0,.37,1),(0,1,.49,2)]
        found=m.layers[k].frontiers._qualified_boundary(xy,sources)
        self.assertEqual(len(found),1)
        boundary=next(iter(found.values()))
        self.assertEqual(boundary.sources,((0,1,.49,2),))

    def test_known_other_floor_and_ceiling_never_supply_a_tread(self):
        for native in (False,True):
            m=mapping(native);k=owner(m,(1,0))
            self.assertFalse(m.frontier_step_observed(k,(0,0),1.5))
            # C=2.0 is measured, but is not evidence for an upper tread at 2.01.
            self.assertFalse(m.frontier_step_observed(k,(0,0),2.01))
            self.assertEqual(len(m.column_layers[0,0]),1)

    def test_actual_entity_and_insufficient_common_clearance_do_not_match(self):
        for native in (False,True):
            m=mapping(native);k=owner(m,(0,0))
            m.integrate([(.2,0.,z) for z in np.arange(.55,1.31,.025)]);m.build()
            self.assertFalse(m.frontier_step_observed(k,(1,0),.24))
            low=mapping(native)
            row=low.cell((owner(low,(1,0)),1,0))
            row['C']=.80  # Below the common body band for source G=.37.
            self.assertFalse(low.frontier_step_observed(k,(1,0),.37))

    def test_storage_block_size_does_not_change_physical_frontiers(self):
        results=[]
        for size in (16,32,64):
            m=mapping(block_size=size,holes={(4,0)})
            results.append(dict(m.frontier_index.nodes))
        self.assertEqual(results[0],results[1]);self.assertEqual(results[1],results[2])


if __name__=='__main__':unittest.main()
