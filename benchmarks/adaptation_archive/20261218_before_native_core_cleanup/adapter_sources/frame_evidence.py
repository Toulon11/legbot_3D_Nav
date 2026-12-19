"""Merge optional hit/free streams at identical stamps, without losing free-only frames.

A bounded short transport delay permits the two independent common sensor
streams to arrive in either order. Late arrivals are explicit invalidation
evidence, never silently attached to a different timestamp.
"""
from collections import OrderedDict


class FrameEvidence:
    def __init__(self, delay=.15,capacity=128):
        self.delay,self.capacity=delay,capacity
        self.frames=OrderedDict();self.closed_through=-1;self.late=0;self.evicted=0

    def put(self,kind,stamp,points,pose,now):
        if stamp<=self.closed_through:
            self.late+=1
            return
        frame=self.frames.setdefault(stamp,dict(admitted=now,pose=pose))
        if any(abs(a-b)>1e-6 for a,b in zip(frame['pose'],pose)):
            raise ValueError('paired hit/free poses differ at the same sensor stamp')
        if kind in frame:raise ValueError('duplicate evidence stream at same stamp')
        frame[kind]=points

    def drain(self,now,force=False):
        ready=[]
        # Never feed the native map a newer frame before an older buffered one.
        for stamp in sorted(self.frames):
            frame=self.frames[stamp]
            if not force and now-frame['admitted']<self.delay:
                break
            ready.append((stamp,self.frames.pop(stamp)))
            self.closed_through=stamp
        if len(self.frames)>self.capacity:
            self.evicted+=len(self.frames)-self.capacity
            raise RuntimeError('sensor evidence queue exceeded bounded capacity')
        return ready
