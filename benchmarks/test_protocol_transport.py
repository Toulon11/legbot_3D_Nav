import json
import os
from pathlib import Path
import socket
import tempfile
import unittest
from unittest.mock import patch

from wire import send, receive, LIMIT
from stop_trial import stop
from sensor_evidence import free_prefix_sentinels
from frame_evidence import FrameEvidence


class ProtocolTests(unittest.TestCase):
    def test_free_only_frame_is_preserved_and_same_stamp_hits_join(self):
        q=FrameEvidence(delay=.15)
        pose=[0,0,0,0,0,0,1]
        q.put('free',10,['far'],pose,0)
        q.put('hit',10,['near'],pose,.05)
        q.put('free',20,['only_far'],pose,.1)
        self.assertEqual(q.drain(.14),[])
        ready=q.drain(.3)
        self.assertEqual([s for s,_ in ready],[10,20])
        self.assertEqual(ready[0][1]['hit'],['near'])
        self.assertEqual(ready[1][1]['free'],['only_far'])
        q.put('hit',10,['late'],pose,.4)
        self.assertEqual(q.late,1)
        self.assertEqual(q.drain(.8),[])

    def test_sensor_pose_conflict_cannot_be_silently_combined(self):
        q=FrameEvidence();q.put('hit',1,[],[0,0,0,0,0,0,1],0)
        with self.assertRaises(ValueError):
            q.put('free',1,[],[1,0,0,0,0,0,1],.01)

    def test_free_prefix_contains_no_unmeasured_or_near_returns(self):
        import numpy as np
        points=np.array([[8.,0,0],[0,6.,8.],[np.nan,1,1],[np.inf,0,0],[4.,0,0],[0,0,0],[41,0,0]])
        converted=free_prefix_sentinels(points)
        self.assertEqual(converted.shape,(2,3))
        self.assertTrue(np.allclose(np.linalg.norm(converted,axis=1),4.4))
        self.assertTrue(np.allclose(converted[1]/4.4,[0,.6,.8]))
        # Even at the worst voxel-center shift, sentinels remain outside 4m;
        # UFOMap inserts misses only, never a false 4m occupied shell.
        self.assertGreater(4.4-(3**.5)*(.2+.1)/2,4.)

    def test_binary_cloud_roundtrip_preserves_bytes(self):
        a,b=socket.socketpair()
        self.addCleanup(a.close);self.addCleanup(b.close)
        data=bytes(range(256))*16
        send(a,dict(kind='scan',stamp=1234567890,pose=[0,1,2,0,0,0,1]),data)
        header,payload=receive(b)
        self.assertEqual(header['stamp'],1234567890)
        self.assertEqual(payload,data)

    def test_oversized_packet_is_rejected_before_reading_body(self):
        import struct
        a,b=socket.socketpair()
        self.addCleanup(a.close);self.addCleanup(b.close)
        a.sendall(struct.pack('<II',2,LIMIT))
        with self.assertRaises(ValueError):receive(b)

    def test_duplicate_stop_preserves_recorder_settlement(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            pid=os.getpid()
            ticks=Path(f'/proc/{pid}/stat').read_text().split(') ',1)[1].split()[19]
            (root/'processes.json').write_text(json.dumps(dict(partition='test',processes=[
                dict(name='recorder',pid=pid,start_ticks=ticks)])))
            original=Path.read_bytes
            def read(path):
                return b'GZ_PARTITION=test\0' if str(path)==f'/proc/{pid}/environ' else original(path)
            with patch('stop_trial.os.killpg') as kill, patch.object(Path,'read_bytes',read):
                stop(root)
                kill.assert_called_once()
                first=(root/'stop_requested.json').read_bytes()
                stop(root)
                self.assertEqual((root/'stop_requested.json').read_bytes(),first)
                kill.assert_called_once()


if __name__=='__main__':unittest.main()
