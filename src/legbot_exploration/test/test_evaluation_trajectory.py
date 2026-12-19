import csv
import tempfile
import unittest
from pathlib import Path
from legbot_exploration.evaluation_trajectory import TrajectoryWriter


class TrajectoryTest(unittest.TestCase):
    def test_measured_samples_preserve_time_phase_and_actual_geometry(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/'trajectory.csv';w=TrajectoryWriter(p)
            w.append(1.,None,[0,0,0],[0,0,0,1],0.,'exploration','map')
            w.append(1.,1.,[0,0,.32],[0,0,0,1],0.,'exploration','map')
            w.append(1.02,1.,[.01,0,.32],[0,0,0,1],.01,'exploration','map')
            w.append(.9,1.,[2,0,.32],[0,0,0,1],2.,'exploration','map')
            w.append(1.1,1.,[0,.1,.32],[0,0,0,1],.1,'return','map')
            w.append(1.2,1.,[float('nan'),0,.32],[0,0,0,1],.1,'return','map')
            w.close();w.close()
            w.append(2.,1.,[1,0,.32],[0,0,0,1],1.,'return','map')
            with p.open() as f:rows=list(csv.DictReader(f))
            self.assertEqual(len(rows),2)
            self.assertEqual(rows[1]['phase'],'return')
            self.assertAlmostEqual(float(rows[1]['elapsed_sim']),.1)
            self.assertAlmostEqual(float(rows[1]['path_length_xy_m']),.1)
            self.assertEqual(rows[1]['frame_id'],'map')
            self.assertTrue(w.summary()['finalized']);self.assertEqual(len(w.summary()['sha256']),64)
            with self.assertRaises(FileExistsError):TrajectoryWriter(p)


if __name__=='__main__':unittest.main()
