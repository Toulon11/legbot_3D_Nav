"""Stale lower-floor C needs complete current free-ray contradiction, never age."""
import unittest
import numpy as np
from legbot_exploration.interval_map import IntervalLayerMap
from legbot_exploration.fixed_layer_map import MapSettings
from legbot_exploration.surface_retirement import surface_free_masks


def mapping(**settings):
    m=IntervalLayerMap(MapSettings(resolution=.2,maturity_min_points=3,
        robot_radius=0.,safety_margin=0.,traversability_kernel_size=3,
        inflation_kernel_size=1,reliable_observation_range=4.,**settings))
    m.integrate([(0.,0.,z) for z in (0.,1.37,2.7) for _ in range(3)],
                sensor_origin=(0.,0.,.5),body_height=.32)
    m.build()
    return m


def rays(half=False,ground=1.29):
    # Rays that traverse every 5cm XY subcell at the OLD ceiling's height.
    t=(2.-1.37)/(2.-ground)
    return np.array([(x/t,y/t,ground) for x in (-.075,-.025,.025,.075)
                     for y in (-.075,-.025,.025,.075) if not half or x<0],np.float32)


def frame(m,points=None,extra=None):
    p=rays() if points is None else np.asarray(points,np.float32)
    m.integrate(p,sensor_origin=(0.,0.,2.),body_height=1.61,free_rays=extra)
    m.build()


def old_ceiling(m):
    return next((r for r in m.columns[0,0].values() if abs(r.height-1.37)<.01),None)


class SurfaceRetirementTest(unittest.TestCase):
    def test_repeated_complete_free_evidence_retires_old_C_and_restores_measured_G(self):
        m=mapping();old=old_ceiling(m);identity=old.id
        for _ in range(2):
            frame(m);self.assertIsNotNone(old_ceiling(m))
            self.assertFalse(any(n.ground>1 for n in m._interval_nodes[0,0].values()))
        frame(m)
        self.assertIsNone(old_ceiling(m))
        upper=next(n for n in m._interval_nodes[0,0].values() if n.ground>1)
        self.assertAlmostEqual(upper.ground,1.29,places=5)
        self.assertAlmostEqual(upper.ceiling,2.7,places=5)
        self.assertNotEqual(upper.ground_id,identity)
        self.assertEqual(m.surface_retirement.retired,1)
        self.assertEqual(m.surface_records,sum(map(len,m.columns.values())))
        self.assertFalse(any(lo<=1.37<=hi for lo,hi in m.columns[0,0].obstacle_intervals))

    def test_partial_spatial_coverage_keeps_the_whole_old_ceiling(self):
        m=mapping()
        for _ in range(6):frame(m,rays(half=True))
        self.assertIsNotNone(old_ceiling(m))
        self.assertEqual(m.surface_retirement.retired,0)

    def test_stale_C_inside_headroom_is_checked_even_outside_raw_continuity_band(self):
        m=mapping()
        for _ in range(3):frame(m,rays(ground=1.17))
        self.assertIsNone(old_ceiling(m))
        upper=next(n for n in m._interval_nodes[0,0].values() if n.ground>1)
        self.assertAlmostEqual(upper.ground,1.17,places=5)

    def test_conflict_uses_occupied_top_not_frozen_record_mean(self):
        m=mapping()
        m.integrate([(0.,0.,z) for z in (1.35,1.39)],
                    sensor_origin=(0.,0.,.5),body_height=.32);m.build()
        frame(m,rays(ground=1.325))
        # The frozen mean is within 5cm, but the occupied top is not.
        # It must be inspected, while still retained until full proof exists.
        self.assertEqual(m.surface_retirement.last_candidates,1)
        self.assertIsNotNone(old_ceiling(m))

    def test_retirement_removes_obsolete_hard_obstacle_index(self):
        # Put a query address inside the conflicting occupied interval.
        m=mapping(origin_z=-.13)
        frame(m)
        self.assertIn((0,0),m._obstacle_tiles.get((6,0,0),()))
        frame(m);frame(m)
        self.assertIsNone(old_ceiling(m))
        self.assertNotIn((0,0),m._obstacle_tiles.get((6,0,0),()))

    def test_current_hit_resets_old_free_evidence(self):
        m=mapping()
        for _ in range(2):frame(m)
        m.integrate([(0.,0.,1.37)]*3,sensor_origin=(0.,0.,.5),body_height=.32);m.build()
        for _ in range(2):frame(m)
        self.assertIsNotNone(old_ceiling(m))
        frame(m);self.assertIsNone(old_ceiling(m))

    def test_genuine_low_ceiling_hits_and_near_endpoints_do_not_clear_it(self):
        m=mapping()
        for _ in range(6):
            m.integrate(np.vstack([rays(),[(0.,0.,1.37)]*3]),
                        sensor_origin=(0.,0.,1.32),body_height=1.61);m.build()
        self.assertIsNotNone(old_ceiling(m))
        self.assertFalse(any(n.ground>1 for n in m._interval_nodes[0,0].values()))
        # An endpoint only 2cm beyond C has no free-space margin.
        for _ in range(6):frame(m,rays(ground=1.35))
        self.assertIsNotNone(old_ceiling(m))

    def test_free_rays_without_a_new_direct_ground_cannot_create_support(self):
        m=mapping()
        for _ in range(5):
            m.integrate([(1.,1.,.2)]*3,sensor_origin=(0.,0.,2.),
                        body_height=1.61,free_rays=rays());m.build()
        self.assertIsNotNone(old_ceiling(m))
        self.assertFalse(any(n.ground>1 for n in m._interval_nodes[0,0].values()))

    def test_later_crossing_rays_keep_earlier_evidence_without_another_G_hit(self):
        m=mapping()
        frame(m,rays(half=True))
        # Fresh returns elsewhere advance the integration frame. Crossings
        # through this already measured G/C conflict must still count.
        for _ in range(3):
            m.integrate([(1.,1.,.2)]*3,sensor_origin=(0.,0.,2.),
                        body_height=1.61,free_rays=rays());m.build()
        self.assertIsNone(old_ceiling(m))
        upper=next(n for n in m._interval_nodes[0,0].values() if n.ground>1)
        self.assertAlmostEqual(upper.ground,1.29,places=5)

    def test_old_upper_face_and_a_wall_are_never_retirement_candidates(self):
        m=mapping();old=old_ceiling(m);old.orientation=1;old.support_hit_z=old.height
        for _ in range(5):frame(m)
        self.assertIsNotNone(old_ceiling(m))

    def test_rebuilding_a_retired_endpoint_keeps_other_measured_wall_spans(self):
        m=mapping()
        m.integrate([(0.,0.,z) for z in (1.6,1.65,1.7) for _ in range(3)],
                    sensor_origin=(0.,0.,.5),body_height=.32);m.build()
        for _ in range(3):frame(m)
        self.assertIsNone(old_ceiling(m))
        self.assertIsNotNone(m.columns[0,0].obstacle_at(1.65))
        self.assertTrue(any(abs(r.height-1.65)<.051 for r in m.columns[0,0].values()))
        m=mapping()
        # Current hits on the surface take precedence over crossing rays.
        for _ in range(5):frame(m,np.vstack([rays(),[(0.,0.,1.37)]*3]))
        self.assertIsNotNone(old_ceiling(m))

    def test_range_limit_does_not_authorize_clearing(self):
        p=rays();surfaces=[(0,0,1.37)]
        self.assertEqual(surface_free_masks(p,[0,0,2],surfaces,.2,0,0,.5,.05),[0])
        self.assertEqual(surface_free_masks(p,[0,0,2],surfaces,.2,0,0,4.,.05),[65535])

    def test_native_and_reference_masks_agree(self):
        from _legbot_layer_kernels import surface_free_masks as native
        rng=np.random.default_rng(13)
        points=np.vstack([rays(),rng.uniform([-2,-2,0],[2,2,3],(500,3))]).astype(np.float32)
        surfaces=[(x,y,z) for x in range(-2,3) for y in range(-2,3) for z in (1.29,1.37,2.)]
        args=(points,[0.,0.,2.],surfaces,.2,0.,0.,4.,.05)
        self.assertEqual(list(native(*args)),surface_free_masks(*args))


if __name__=='__main__':unittest.main()
