"""Native query batching must preserve the scalar map's evidence and safety."""
import unittest
import numpy as np
from legbot_exploration.fixed_layer_map import MapSettings,CELL_DTYPE
from legbot_exploration.interval_map import IntervalLayerMap


class IntervalQueriesTest(unittest.TestCase):
    def pair(self, **options):
        values=dict(compute_backend='cpu',maturity_min_points=1,slice_update_workers=1,
                    robot_radius=.15,safety_margin=.025)
        values.update(options)
        a,b=[IntervalLayerMap(MapSettings(**values)) for _ in range(2)]
        self.assertIsNotNone(a._interval_query_backend,'native extension must be rebuilt')
        b._interval_query_backend=None
        b._native_query_type=None
        return a,b

    @staticmethod
    def cloud(bound=10, holes=(), floors=(0.,1.6,2.5,4.)):
        return np.asarray([(x*.1,y*.1,z) for x in range(-bound,bound+1)
                           for y in range(-bound,bound+1) if (x,y) not in holes
                           for z in floors],np.float32)

    def compare(self,a,b):
        self.assertEqual(set(a.blocks),set(b.blocks))
        for key,block in a.blocks.items():
            for field in CELL_DTYPE.names:
                np.testing.assert_array_equal(block[field],b.blocks[key][field],err_msg=f'{key}/{field}')
        self.assertEqual(a.counts,b.counts)
        self.assertEqual(a._column_known_intervals,b._column_known_intervals)
        self.assertEqual(a._support_columns,b._support_columns)
        self.assertEqual(a.support_targets.columns,b.support_targets.columns)
        for key,block in a.blocks.items():
            for floor in (None,(0.,.08),(2.5,.08)):
                np.testing.assert_array_equal(a.traversable_block(key,block,floor),
                    b.traversable_block(key,b.blocks[key],floor),err_msg=str((key,floor)))
        self.assertEqual(a.frontier_index.nodes,b.frontier_index.nodes)
        groups=lambda m:{frozenset(c['members']) for c in m.frontier_index.clusters.values()}
        self.assertEqual(groups(a),groups(b))
        keys=[(k,x,y) for k in range(a.first_layer-1,a.last_layer+2)
              for x in range(-11,12,2) for y in range(-11,12,2)]
        native=a._interval_query_backend.states(keys)
        for key,cost,reason in native:
            key=tuple(key)
            # Compare fresh scalar evaluations; the legacy seam-only cache
            # retained a number but lost its first evaluation's exact reason.
            b._seam_costs.pop(key,None)
            expected=b._compute_planning_state(key)
            self.assertAlmostEqual(cost,expected[0],places=10,msg=str((key,reason,expected)))
            self.assertEqual(reason,expected[1],str(key))
        a.prime_planning_states(keys)
        for key,cost,reason in native:self.assertEqual(a.planning_state(tuple(key)),(cost,reason))

    def test_stacked_rooms_holes_and_height_endpoints(self):
        a,b=self.pair()
        for m in (a,b):m.integrate(self.cloud(holes={(0,0),(4,1),(-3,-2)}))
        for z in (.7,1.6,2.5,3.,4.,.7):
            for m in (a,b):m.set_frontier_query_height(z);m.build()
            self.compare(a,b)

    def test_stairs_walls_and_local_updates(self):
        a,b=self.pair()
        cloud=np.asarray([(x*.1,y*.1,z) for x in range(-10,11) for y in range(-10,11)
                          for z in (max(x,0)//3*.12,1.8)],np.float32)
        wall=np.asarray([(0.,y*.1,z) for y in range(-10,8) for z in np.arange(0.,1.81,.05)],np.float32)
        for points in (cloud,wall,self.cloud(bound=3,floors=(.12,1.8))):
            for m in (a,b):m.integrate(points);m.set_frontier_query_height(.7);m.build()
            self.compare(a,b)

    def test_open_clearance_and_reset(self):
        a,b=self.pair(origin_z=-.3)
        points=self.cloud(bound=10,floors=(0.,))
        for m in (a,b):
            m.integrate(points,sensor_origin=(0.,0.,1.2),body_height=.32)
            m.set_frontier_query_height(.6);m.build()
        self.compare(a,b)
        for m in (a,b):m._rebuild_pending=True;m.build()
        self.compare(a,b)

    def test_range_growth_and_upper_evidence_preserve_lower_room(self):
        a,b=self.pair()
        for points in (self.cloud(),self.cloud(bound=10,floors=(2.62,4.)),
                       np.asarray([(x*.1,y*.1,z) for x in range(-60,-50)
                                   for y in range(-5,6) for z in (0.,1.6)],np.float32)):
            for m in (a,b):m.integrate(points);m.set_frontier_query_height(.7);m.build()
            self.compare(a,b)

    def test_exact_safety_reasons_after_derived_cost_change(self):
        a,b=self.pair()
        for m in (a,b):m.integrate(self.cloud(floors=(0.,1.6)));m.set_frontier_query_height(.7);m.build()
        for value in (-1.,22.,50.,0.):
            for m in (a,b):
                row=m.cell((1,0,0));row['inflated_terrain_cost']=value
                m._planning_states.clear();m._seam_costs.clear();m._obstacle_costs.clear()
            actual=a._interval_query_backend.states([(1,0,0)])[0]
            self.assertEqual(tuple(actual[1:]),b._compute_planning_state((1,0,0)))

    def test_local_change_keeps_distant_safety_cache_in_the_same_storage_block(self):
        a,_=self.pair()
        a.integrate(self.cloud(bound=30,floors=(0.,1.6)));a.set_frontier_query_height(.7);a.build()
        near,far=(1,1,0),(1,25,0)
        a.prime_planning_states([near,far]);saved=a._planning_states[far]
        a._invalidate_auxiliary({(1,0,0)})
        self.assertNotIn(near,a._planning_states)
        self.assertIs(a._planning_states[far],saved)


if __name__=='__main__':unittest.main()
