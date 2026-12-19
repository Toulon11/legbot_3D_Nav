"""Estimated floor warp must not hide its far end or merge a genuine stair."""
import unittest
import numpy as np
from legbot_exploration.interval_map import IntervalLayerMap
from legbot_exploration.fixed_layer_map import MapSettings
from legbot_exploration.pct_platform_evidence import platform_evidence


class PlatformEvidenceTest(unittest.TestCase):
    def mapping(self,native):
        m=IntervalLayerMap(MapSettings(resolution=.1,maturity_min_points=1,robot_radius=0.,
            safety_margin=0.,traversability_kernel_size=3,inflation_kernel_size=1),native_updates=native)
        # .4m accumulated map slope, independent real lower floor, and a
        # .14m step beyond the far end. A separate same-height island too.
        points=[]
        for x in range(-20,21):
            for y in range(-5,6):
                g=.4-(x+20)*.01
                for z in (g,g+1.5,-1.5):
                    if (x,y)!=(15,0):points.append((x*.1,y*.1,z))
        points += [(x*.1,y*.1,z) for x in range(21,29) for y in range(-5,6) for z in (.14,1.64,-1.5)]
        points += [(x*.1,y*.1,z) for x in range(34,41) for y in range(-5,6) for z in (0.,1.5,-1.5)]
        m.integrate(points);m.build();return m

    def test_drifted_frontier_recovered_without_lower_floor_stair_or_island(self):
        for native in (False,True):
            with self.subTest(native=native):
                m=self.mapping(native);before=m.surface_records
                scope=platform_evidence(m,(-1.5,0.,.35),.08)
                self.assertIsNotNone(scope.band)
                self.assertTrue(scope.contains_ground((1.4,0.,.06)))
                self.assertFalse(scope.contains_ground((1.4,0.,-1.5)))
                self.assertFalse(scope.contains_ground((2.2,0.,.14)))
                self.assertFalse(scope.contains_ground((3.5,0.,0.)))
                self.assertEqual(m.surface_records,before)
                old=m.frontier_index.query(base=(-1.5,0.,.35),floor=(.35,.08),evaluate_observers=False)
                new=m.frontier_index.query(base=(-1.5,0.,.35),floor=scope.band,evaluate_observers=False,
                    platform_evidence=scope,floor_identity=(.35,.08))
                def has_gap(q):return any(any(abs(p[0]-1.5)<.01 and abs(p[1])<.01 for p in c['display']) for c in q['clusters'])
                self.assertFalse(has_gap(old));self.assertTrue(has_gap(new))
                self.assertIs(platform_evidence(m,(1.4,.1,.06),.08),scope)
                # A new real obstacle cannot reuse a stale component.
                m.integrate([(0.,y*.1,z) for y in range(-5,6) for z in np.arange(.2,1.71,.04)]);m.build()
                changed=platform_evidence(m,(-1.5,0.,.35),.08)
                self.assertIsNot(changed,scope)
                self.assertFalse(changed.contains_ground((1.4,0.,.06)))


if __name__=='__main__':unittest.main()
