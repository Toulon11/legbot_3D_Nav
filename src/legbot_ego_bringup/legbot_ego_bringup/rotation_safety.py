"""Local measured support and stopping budgets for serial in-place turns."""
import math
import numpy as np


class SupportHistory:
    """Small measured-ground cache for the sensor's near-body blind area.

    Keep only nearby actual hit cells, with their own XYZ and age. No inferred
    free ray becomes support, and floors in a shared XY column remain separate.
    """
    def __init__(self,resolution):
        self.resolution=resolution;self.cells={};self.pruned_at=-1.

    def observe(self,points,position,reference_height,height_limit,now):
        a=np.asarray(points,dtype=float).reshape(-1,3);p=np.asarray(position)
        a=a[np.isfinite(a).all(axis=1)]
        a=a[(np.linalg.norm(a[:,:2]-p[:2],axis=1)<2.) &
            (np.abs(a[:,2]-(p[2]-reference_height))<=height_limit)]
        # Z cells are finer than the obstacle voxels, retaining true height.
        if len(a):
            keys=np.floor((a+1e-6)/[self.resolution,self.resolution,.025]).astype(int)
            _,idx=np.unique(keys,axis=0,return_index=True)
            for i in idx:self.cells[tuple(keys[i])]=(a[i].copy(),now)
        if now-self.pruned_at>=1.:
            self.cells={k:v for k,v in self.cells.items() if now-v[1]<=60. and np.linalg.norm(v[0][:2]-p[:2])<3.}
            self.pruned_at=now

    def points(self,now):
        return np.array([v[0] for v in self.cells.values() if now-v[1]<=60.]).reshape(-1,3)


def tilt(q):
    return math.acos(max(-1., min(1., 1.-2.*(q.x*q.x+q.y*q.y))))


def support_patch(points, position, radius, resolution, reference_height, height_limit):
    """Require measured returns over the entire turning disk at this floor.

    Uses uninflated retained EGO hits. No PCT lock, free-space inference,
    cross-floor borrowing or filling unobserved cells. A voxel centre can
    represent only its own XY extent (plus floating point tolerance).
    """
    points=np.asarray(points, dtype=float).reshape(-1,3)
    position=np.asarray(position, dtype=float)
    ground=position[2]-reference_height
    if not len(points):return False
    local=points[(np.linalg.norm(points[:,:2]-position[:2],axis=1)<=radius+resolution) &
                 (np.abs(points[:,2]-ground)<=height_limit)]
    if not len(local):return False
    # Query actual map cells touched by the disk, including its boundary.
    lo=np.floor((position[:2]-radius)/resolution).astype(int)
    hi=np.floor((position[:2]+radius)/resolution).astype(int)
    cells=np.array([(x,y) for x in range(lo[0],hi[0]+1) for y in range(lo[1],hi[1]+1)])
    centres=(cells+.5)*resolution
    nearest=np.maximum(np.abs(centres-position[:2])-resolution*.5,0.)
    cells=cells[np.linalg.norm(nearest,axis=1)<=radius]
    observed=set(map(tuple,np.floor((local[:,:2]+1e-6)/resolution).astype(int)))
    return all(tuple(cell) in observed for cell in cells)


def stopping_time(speed, acceleration, jerk, initial_acceleration=0.):
    # If still accelerating in the direction of motion, first reserve the
    # reversal of that acceleration. Starting the estimate at a=0 undercounts
    # the early yaw ramp, precisely when an in-place stance may start drifting.
    outward_acceleration=max(0.,math.copysign(1.,speed)*initial_acceleration)
    return abs(speed)/acceleration+acceleration/jerk+2.*outward_acceleration/jerk+.04


def drift_budget(position, origin, velocity, tolerance, turn_axis, height_limit):
    """Forecast drift through yaw braking; task XY tolerance is unchanged."""
    position=np.asarray(position);origin=np.asarray(origin);velocity=np.asarray(velocity)
    horizon=stopping_time(turn_axis.v,turn_axis.acc_limit,turn_axis.jerk,turn_axis.a)
    error=position-origin
    xy=np.linalg.norm(error[:2]);speed=np.linalg.norm(velocity[:2])
    # Only outward velocity consumes the remaining displacement budget.
    outward=max(0.,float(error[:2]@velocity[:2])/xy) if xy>1e-6 else speed
    predicted_xy=xy+outward*horizon
    predicted_z=abs(error[2])+abs(velocity[2])*min(horizon,.35)
    return predicted_xy, predicted_z
