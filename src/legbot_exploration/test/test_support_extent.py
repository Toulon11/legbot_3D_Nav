"""Known narrow tops are not repairable gaps; real step chains remain usable."""
import unittest
from unittest.mock import patch
import numpy as np
from legbot_exploration.fixed_layer_map import MapSettings
from legbot_exploration.interval_map import IntervalLayerMap
from legbot_exploration.pct_frontier_index import rebuild_frontiers


def mapping(native=True):
    m=IntervalLayerMap(MapSettings(resolution=.2,maturity_min_points=1,robot_radius=.35,
        safety_margin=.05,compute_backend='cpu',traversability_kernel_size=7,inflation_kernel_size=13),
        native_updates=native)
    m.set_frontier_query_height(2.5)
    return m


def rail(native=True,lower_ceiling=3.,unknown_sides=False):
    m=mapping(native)
    if not unknown_sides:
        m.integrate([(x*.2,y*.2,z) for x in range(-7,9) for y in range(-8,9)
                     for z in (0.,lower_ceiling)],sensor_origin=(1.,1.,.8))
    m.integrate([(x*.2,y*.2,float(z)) for x in (0,1) for y in range(-6,7)
                 for z in np.arange(.025,1.551,.025)],sensor_origin=(1.,1.,2.5))
    m.integrate([(x*.2,y*.2,3.) for x in (0,1) for y in range(-6,7)],sensor_origin=(1.,1.,2.5))
    m.build();return m


def top(m,xy=(0,0)):
    return next((k,*xy) for k,row in m.layers_at(*xy) if abs(float(row['G'])-1.55)<.02)


class SupportExtentTest(unittest.TestCase):
    def test_known_narrow_top_neither_seeds_frontiers_nor_becomes_upward_target(self):
        for native in (False,True):
            m=rail(native);key=top(m);row=m.cell(key)
            self.assertLessEqual(row['terrain_cost'],20)
            self.assertEqual(m.planning_state(key)[1],'missing_footprint')
            self.assertTrue(m.known_support_drop(key))
            offered=m.support_targets.candidates((1.,0.,1.),1.5,1.6,radius=3.)
            self.assertFalse(offered,offered)
            self.assertNotIn((-1,0),m.layers[key[0]].frontiers.by_column)
            self.assertNotIn((2,0),m.layers[key[0]].frontiers.by_column)
            self.assertEqual(dict(m.frontier_index.nodes),dict(rebuild_frontiers(m).nodes))

    def test_unknown_sides_are_not_invented_as_known_drops(self):
        for native in (False,True):
            m=rail(native,unknown_sides=True);key=top(m)
            self.assertFalse(m.known_support_drop(key))
            self.assertTrue(m.support_targets.candidates((1.,0.,1.),1.5,1.6,radius=3.))
            self.assertIn((-1,0),m.layers[key[0]].frontiers.by_column)

    def test_lower_ceiling_does_not_prove_the_space_above_it_empty(self):
        for native in (False,True):
            m=rail(native,lower_ceiling=1.2);key=top(m)
            self.assertFalse(m.known_support_drop(key))

    def test_several_connected_real_steps_under_body_are_not_a_narrow_top(self):
        for native in (False,True):
            m=mapping(native)
            m.integrate([(x*.2,y*.2,z) for x in range(-7,8) for y in range(-7,8)
                         for z in (1.04+(x+7)*.13,4.)]);m.build()
            key=(min(m.column_layers[0,0]),0,0)
            self.assertFalse(m.known_support_drop(key))
            g=float(m.cell(key)['G'])
            self.assertTrue(m.support_targets.candidates((1.,0.,g-.1),g-.01,g+.01,radius=3.))

    def test_query_preserves_map_and_unrelated_geometry_keeps_cached_extent(self):
        m=rail();key=top(m);blocks={k:v.tobytes() for k,v in m.blocks.items()}
        self.assertTrue(m.known_support_drop(key));cached=m._support_extent_cache[key]
        with patch.object(m,'physical_step_support',side_effect=AssertionError('unchanged extent recomputed')):
            self.assertTrue(m.known_support_drop(key))
        self.assertIs(cached,m._support_extent_cache[key])
        self.assertEqual(blocks,{k:v.tobytes() for k,v in m.blocks.items()})
        m.integrate([(20.,20.,0.),(20.,20.,3.)]);m.build()
        with patch.object(m,'physical_step_support',side_effect=AssertionError('remote change invalidated extent')):
            self.assertTrue(m.known_support_drop(key))
        self.assertIs(cached,m._support_extent_cache[key])

    def test_new_actual_support_reopens_the_candidate_without_copying_gc(self):
        for native in (False,True):
            m=rail(native);key=top(m);self.assertTrue(m.known_support_drop(key))
            m.integrate([(x*.2,y*.2,z) for x in range(-5,7) for y in range(-6,7)
                         for z in (1.55,3.)],sensor_origin=(1.,1.,2.5));m.build()
            self.assertFalse(m.known_support_drop(key))
            self.assertTrue(m.support_targets.candidates((1.,0.,1.),1.5,1.6,radius=3.))
            self.assertEqual(dict(m.frontier_index.nodes),dict(rebuild_frontiers(m).nodes))

    def test_partial_hint_cannot_keep_chasing_a_proven_narrow_top(self):
        from test_goal_progress import GoalProgressTest
        a=GoalProgressTest().adapter();self.addCleanup(a.close);a.map=rail();a.prepare(b'',1)
        state=a._support_recovery()
        answer=state.permit((1.,0.,1.32),(0.,0.,1.55),(.4,0.,1.2),[])
        self.assertFalse(answer['ready'],answer)
        self.assertEqual(answer['reason'],'support_known_drop')
        for operation in ('support_recovery_begin','support_recovery_available'):
            checked=a.observation_task(b'',1,operation,0,(0.,0.,1.87),0.,0.)
            self.assertFalse(checked['ready'],checked)
            self.assertEqual(checked['reason'],'support_known_drop')

    def test_outer_footprint_evidence_refreshes_source_even_if_cost_stays_missing(self):
        m=mapping()
        m.integrate([(x*.2,y*.2,z) for x in range(-6,7) for y in range(-6,7)
                     if (x,y)!=(0,1) for z in ((0.,3.) if (x,y)==(-2,0) else (1.55,3.))])
        m.build();key=top(m);index=m.layers[key[0]].frontiers
        self.assertTrue(m.known_support_drop(key))
        self.assertFalse(index.frontier_inputs[0,0][1])
        self.assertEqual(m.planning_state(key)[1],'missing_footprint')
        m.integrate([(-.4,0.,1.55)],sensor_origin=(0.,0.,2.5));m.build()
        self.assertFalse(m.known_support_drop(key))
        self.assertTrue(index.frontier_inputs[0,0][1])
        self.assertEqual(m.planning_state(key)[1],'missing_footprint')


if __name__=='__main__':unittest.main()
