"""Input admission only: no frontier, score, goal or completion decisions."""
import json
import math
import struct


def terrain_map_header(payload):
    """Read the ROS1 TerrainMap stamp and grid count without decoding all grids.

    Callers must check the publisher's message type and MD5 first. The wire
    prefix is Header, four float64 values, width, and the grid array length.
    """
    if len(payload) < 16:
        return None
    _, sec, nsec, frame_length = struct.unpack_from('<IIII', payload)
    offset = 16 + frame_length
    if nsec >= 10**9 or len(payload) < offset + 40:
        return None
    width, count = struct.unpack_from('<II', payload, offset + 32)
    if width == 0 or count != width * width or len(payload) == offset + 40:
        return None
    return sec + nsec * 1e-9, count


class Warmup:
    def __init__(self,frames=50,seconds=5.):
        if not isinstance(frames,int) or frames<1 or not math.isfinite(seconds) or seconds<0:
            raise ValueError('Invalid input warmup configuration')
        self.minimum_frames=frames;self.minimum_seconds=seconds
        self.frames=0;self.first=None;self.last=None

    @classmethod
    def from_protocol(cls,path):
        p=json.load(open(path));c=p.get('baseline_warmup',{})
        return cls(c.get('minimum_nonempty_hit_frames',50),c.get('minimum_sensor_seconds',5.))

    def add(self,stamp,points):
        if points<=0 or not math.isfinite(stamp) or (self.last is not None and stamp<=self.last):return
        if self.first is None:self.first=stamp
        self.last=stamp;self.frames+=1

    def ready(self,input_ready):
        return bool(input_ready and self.first is not None and self.frames>=self.minimum_frames and
                    self.last-self.first>=self.minimum_seconds-1e-8)

    def summary(self):
        return dict(nonempty_hit_frames=self.frames,first_sensor_stamp=self.first,
            last_sensor_stamp=self.last,minimum_sensor_seconds=self.minimum_seconds,
            elapsed_sensor_seconds=0. if self.first is None else self.last-self.first)
