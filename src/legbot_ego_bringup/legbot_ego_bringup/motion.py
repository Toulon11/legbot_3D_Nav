"""Bounded auxiliary motion; EGO navigation tracking is not modified."""
import math
import numpy as np


class Axis:
    def __init__(self,speed,acceleration,jerk):
        self.limit=speed;self.acc_limit=acceleration;self.jerk=jerk
        self.v=0.;self.a=0.

    def step(self,wanted,dt):
        wanted=max(-self.limit,min(self.limit,wanted))
        error=wanted-self.v
        desired=math.copysign(min(self.acc_limit,max(0.,math.sqrt(2*self.jerk*abs(error))-.5*self.jerk*dt)),error)
        self.a+=max(-self.jerk*dt,min(self.jerk*dt,desired-self.a))
        self.a=max(-self.acc_limit,min(self.acc_limit,self.a))
        self.v+=self.a*dt
        # Capture zero only after acceleration has also continuously decayed.
        if wanted==0. and abs(self.v)<.001 and abs(self.a)<self.jerk*dt:
            self.v=self.a=0.
        return self.v

    def reference(self,remaining,tolerance):
        # Finite-time braking to the actual target, not asymptotic decay to
        # an arrival-circle boundary. No positive minimum-speed floor.
        d=max(0.,abs(remaining)-tolerance*.5)
        speed=math.sqrt(2*self.acc_limit*d)
        # Reserve distance to ramp acceleration back to zero under jerk.
        speed=max(0.,speed-self.acc_limit*self.acc_limit/(2*self.jerk))
        return math.copysign(min(self.limit,speed),remaining)


def segment_clear(points,start,target,resolution,extra_radius=0.,extra_height=0.):
    """Exact segment/AABB intersection against native inflated voxels.

    Native obstacle inflation is deducted by the caller from the required
    physical envelope. robot_clearance_* in EGO only clears self returns;
    it is not a robot-footprint inflation radius.
    """
    points=np.asarray(points,float).reshape(-1,3)
    if not len(points):return True
    start=np.asarray(start,float);target=np.asarray(target,float)
    half=np.array([resolution*.5+extra_radius,resolution*.5+extra_radius,resolution*.5+extra_height])
    mask=np.all(points+half>=np.minimum(start,target),axis=1)&np.all(points-half<=np.maximum(start,target),axis=1)
    boxes=points[mask]
    if not len(boxes):return True
    lo=np.zeros(len(boxes));hi=np.ones(len(boxes));delta=target-start
    for axis in range(3):
        if abs(delta[axis])<1e-10:
            valid=(start[axis]>=boxes[:,axis]-half[axis])&(start[axis]<=boxes[:,axis]+half[axis])
            hi=np.where(valid,hi,-1.)
        else:
            a=(boxes[:,axis]-half[axis]-start[axis])/delta[axis]
            b=(boxes[:,axis]+half[axis]-start[axis])/delta[axis]
            lo=np.maximum(lo,np.minimum(a,b));hi=np.minimum(hi,np.maximum(a,b))
    return not bool(np.any(lo<=hi))
