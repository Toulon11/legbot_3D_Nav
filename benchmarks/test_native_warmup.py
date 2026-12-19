import unittest
import struct
from native_warmup import Warmup, terrain_map_header


class Tests(unittest.TestCase):
    def test_requires_both_time_and_frames_and_live_input(self):
        g=Warmup()
        for i in range(50):g.add(i*.1,100)
        self.assertFalse(g.ready(True))
        g.add(5.,100)
        self.assertFalse(g.ready(False))
        self.assertTrue(g.ready(True))

    def test_duplicates_empty_and_reverse_stamps_cannot_admit(self):
        g=Warmup(frames=3,seconds=1.)
        g.add(float('nan'),100);g.add(0.,100);g.add(2.,0);g.add(0.,100);g.add(-1.,100)
        self.assertFalse(g.ready(True));self.assertEqual(g.frames,1)
        g.add(1.,100);g.add(2.,100)
        self.assertTrue(g.ready(True))

    def test_invalid_settings_rejected(self):
        for args in ((0,5),(10,float('nan')),(10,-1)):
            with self.assertRaises(ValueError):Warmup(*args)

    def test_native_terrain_wire_prefix_uses_measurement_stamp(self):
        header=struct.pack('<IIII',4,8,250_000_000,3)+b'map'
        body=struct.pack('<ddddII',0.,0.,.3,.2,2,4)
        grid=struct.pack('<Bffff',0,0.,0.,0.,0.)+bytes(38)
        self.assertEqual(terrain_map_header(header+body+grid*4),(8.25,4))
        self.assertIsNone(terrain_map_header(header+body))
        self.assertIsNone(terrain_map_header(header+struct.pack('<ddddII',0.,0.,.3,.2,2,0)))


if __name__=='__main__':unittest.main(verbosity=2)
