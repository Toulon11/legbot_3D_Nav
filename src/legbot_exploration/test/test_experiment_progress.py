import unittest
from legbot_exploration.experiment_progress import ExperimentProgress


class ProgressTests(unittest.TestCase):
    def test_stationary_replanning_and_sensor_heartbeats_do_not_prevent_failure(self):
        p=ExperimentProgress()
        for t in (0,20,60,119):self.assertFalse(p.observe(t,50,.3,.2,('exploring',)))
        self.assertTrue(p.observe(120,50,.3,.2,('exploring',)))
        self.assertEqual(p.summary()['no_progress_sim_s'],120)

    def test_continuous_motion_has_no_fixed_task_deadline(self):
        p=ExperimentProgress()
        for t in range(1000):self.assertFalse(p.observe(t,t*.05,.3,.2,('exploring',)))

    def test_new_ground_or_wall_evidence_is_real_progress(self):
        for key in ('ground','voxel'):
            p=ExperimentProgress()
            for t in (0,100,200,300):
                self.assertFalse(p.observe(t,0,.3+(t*.00002 if key=='ground' else 0),
                                             .2+(t*.00002 if key=='voxel' else 0),('scan',)))

    def test_cumulative_subthreshold_progress_counts_when_threshold_is_reached(self):
        p=ExperimentProgress();self.assertFalse(p.observe(0,0,0,0,('explore',)))
        self.assertFalse(p.observe(100,.19,0,0,('explore',)))
        self.assertFalse(p.observe(110,.2,0,0,('explore',)))
        self.assertFalse(p.observe(229,.2,0,0,('explore',)))
        self.assertTrue(p.observe(230,.2,0,0,('explore',)))

    def test_return_phase_resets_window_but_does_not_finish_return(self):
        p=ExperimentProgress();p.observe(0,0,.5,.5,('explore',))
        self.assertFalse(p.observe(119,0,.5,.5,('return',)))
        self.assertFalse(p.observe(238,0,.5,.5,('return',)))
        self.assertTrue(p.observe(239,0,.5,.5,('return',)))

    def test_jitter_or_coverage_loss_does_not_reset_window(self):
        p=ExperimentProgress();p.observe(0,0,.5,.5,('explore',))
        self.assertTrue(p.observe(120,.05,.499,.499,('explore',)))

    def test_bad_thresholds_and_clock_reset_are_rejected(self):
        with self.assertRaises(ValueError):ExperimentProgress(timeout_sim_s=0)
        p=ExperimentProgress();p.observe(10,0,0,0,('explore',))
        with self.assertRaises(ValueError):p.observe(9,0,0,0,('explore',))


if __name__=='__main__':unittest.main()
