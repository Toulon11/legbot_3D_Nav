"""Independent sampled ground-truth trajectory for reproducible paper plots."""
import csv
import hashlib
import math
from pathlib import Path


class TrajectoryWriter:
    fields=('stamp_sim','elapsed_sim','x','y','z','qx','qy','qz','qw',
            'path_length_xy_m','phase','frame_id')

    def __init__(self,path,period=.1):
        self.path=Path(path);self.period=period
        if not math.isfinite(period) or period<=0:raise ValueError('invalid trajectory sample period')
        self.stream=self.path.open('x',newline='');self.writer=csv.writer(self.stream)
        self.writer.writerow(self.fields);self.stream.flush()
        self.last=None;self.flushed=None;self.rows=0;self.closed=False;self.sha256=None

    def append(self,stamp,start,position,orientation,path_xy,phase,frame_id):
        if self.closed or start is None:return
        values=[stamp,start,*position,*orientation,path_xy]
        if not all(math.isfinite(v) for v in values) or stamp<start:return
        if self.last is not None and stamp-self.last<self.period-1e-8:return
        self.writer.writerow([stamp,stamp-start,*position,*orientation,path_xy,phase,frame_id])
        self.last=stamp;self.rows+=1
        if self.flushed is None or stamp-self.flushed>=1.:
            self.stream.flush();self.flushed=stamp

    def close(self):
        if self.closed:return
        self.closed=True;self.stream.close()
        self.sha256=hashlib.sha256(self.path.read_bytes()).hexdigest()

    def summary(self):
        return dict(file=str(self.path),rows=self.rows,sample_period_sim_seconds=self.period,
            source='independent odometry topic, measured physical body poses',
            finalized=self.closed,sha256=self.sha256)
