"""Bounded PCT reference geometry refinement; no velocity or motion ownership.

Inspired by PCT's smoothness/obstacle objective, not its GPMP implementation.
Hard safety is delegated to the current physical-map segment validator. The
prevalidated input is the fallback on timeout, invalid evidence or regression.
"""
from dataclasses import dataclass
import math
import time
import numpy as np


@dataclass(frozen=True)
class GeometryOptions:
    preferred_clearance: float = .15  # Extra space outside the existing envelope.
    max_offset: float = .20
    budget_ms: float = 50.
    iterations: int = 8

    def validate(self):
        if any(not math.isfinite(v) or v<=0 for v in
               (self.preferred_clearance,self.max_offset,self.budget_ms)):
            raise ValueError('positive finite reference geometry limits required')
        if isinstance(self.iterations,bool) or not isinstance(self.iterations,int) or not 1<=self.iterations<=100:
            raise ValueError('reference geometry iterations must be in [1,100]')


def refine_geometry(points,clearance,connection_safe,resolution,height_epsilon,options=None):
    """Return the original polyline or a fully revalidated XY refinement.

    Endpoints, all Z values and vertices adjacent to measured height changes
    are fixed. Each moving vertex remains in its original trust disk. Checks
    cover whole segments, including final clearance samples, not just vertices.
    A clearance query is distance OUTSIDE the preexisting robot safety envelope,
    capped at preferred_clearance; unknown returns None. No inflated costs are
    reinterpreted as geometric distances. This returns a polyline, not a C2
    trajectory; EGO still generates and checks its own spline.
    """
    options=options or GeometryOptions();options.validate()
    original=np.asarray(points,dtype=float).reshape(-1,3)
    if not np.isfinite(original).all() or not math.isfinite(resolution) or resolution<=0:
        raise ValueError('invalid reference geometry input')
    if not math.isfinite(height_epsilon) or height_epsilon<0:raise ValueError('invalid height epsilon')
    began=time.monotonic();deadline=began+options.budget_ms*.001
    stats=dict(method='bounded_xy_smoothness_and_clearance_v1',accepted=False,reason='unchanged',
        input_points=len(original),output_points=len(original),accepted_updates=0,
        preferred_extra_clearance_m=options.preferred_clearance,
        max_offset_m=options.max_offset,budget_exhausted=False)
    def done(result,reason):
        stats.update(reason=reason,elapsed_ms=1000*(time.monotonic()-began))
        return result.tolist(),stats
    if len(original)<3:return done(original,'short_reference')
    def check_time():
        if time.monotonic()>=deadline:raise TimeoutError()
    def gap(point):
        check_time();d=clearance(tuple(point))
        if d is None or math.isnan(d):raise ValueError('missing_clearance_evidence')
        return min(options.preferred_clearance,float(d))
    sample_step=resolution*.25
    def inspect(path):
        minimum=options.preferred_clearance
        for a,b in zip(path[:-1],path[1:]):
            check_time()
            if not connection_safe(tuple(a),tuple(b)):return None
            n=max(1,math.ceil(float(np.linalg.norm(b-a))/sample_step))
            for i in range(n+1):minimum=min(minimum,gap(a+(b-a)*(i/n)))
        return minimum
    def objective(path,gaps):
        edge=np.diff(path[:,:2],axis=0);length=np.linalg.norm(edge,axis=1)
        if (length<1e-7).any():return math.inf
        tangent=edge/length[:,None]
        smooth=float(np.sum(np.sum(np.diff(tangent,axis=0)**2,axis=1)/
                            np.maximum((length[1:]+length[:-1])*.5,1e-7)))
        weights=np.r_[length[0]*.5,(length[1:]+length[:-1])*.5,length[-1]*.5]
        near=np.maximum(0.,(options.preferred_clearance-np.asarray(gaps))/options.preferred_clearance)
        reference=np.sum((path[:,:2]-original[:,:2])**2,axis=1)/options.max_offset**2
        # Geometry-only objective; coefficients and units are disclosed in docs.
        return .05*smooth+float(weights@(near**2+.1*reference))+.05*float(length.sum())
    try:
        baseline_min=inspect(original)
        if baseline_min is None or baseline_min<0:return done(original,'baseline_not_safe_in_current_map')
        baseline_seconds=time.monotonic()-began
        stats['baseline_inspection_ms']=1000*baseline_seconds
        stats['baseline_min_extra_clearance_lower_bound_m']=baseline_min
        q=original.copy();gaps=[gap(p) for p in q]
        initial=score=objective(q,gaps)
        if not math.isfinite(initial):return done(original,'degenerate_reference')
        stats['baseline_objective']=initial
        locked=np.zeros(len(q),dtype=bool);locked[[0,-1]]=True
        # Preserve the step itself and its immediate approach/departure geometry.
        for i in np.flatnonzero(np.abs(np.diff(original[:,2]))>max(1e-6,height_epsilon)):
            locked[max(0,i-1):min(len(q),i+3)]=True
        stats['locked_points']=int(locked.sum())
        epsilon=min(.05,resolution*.25);step_limit=min(options.max_offset*.25,resolution*.25)
        for iteration in range(options.iterations):
            changed=False
            for i in range(1,len(q)-1):
                check_time()
                # Leave time for the final full-polyline certificate. This is
                # early convergence, not permission to emit unvalidated work.
                if stats['accepted_updates'] and deadline-time.monotonic()<max(.005,baseline_seconds*.75):
                    break
                if locked[i]:continue
                direction=.5*(q[i-1,:2]+q[i+1,:2])-q[i,:2]
                direction-=.1*(q[i,:2]-original[i,:2])
                if gaps[i]<options.preferred_clearance:
                    grad=np.zeros(2)
                    for axis in (0,1):
                        a=q[i].copy();b=a.copy();a[axis]+=epsilon;b[axis]-=epsilon
                        da=clearance(tuple(a));db=clearance(tuple(b));check_time()
                        if da is not None and db is not None and math.isfinite(da) and math.isfinite(db):
                            grad[axis]=(min(da,options.preferred_clearance)-min(db,options.preferred_clearance))/(2*epsilon)
                    direction+=.5*(options.preferred_clearance-gaps[i])*grad
                size=float(np.linalg.norm(direction))
                if size<1e-8:continue
                direction*=min(1.,step_limit/size)
                for fraction in (1.,.5,.25):
                    trial=q.copy();trial[i,:2]+=direction*fraction
                    offset=trial[i,:2]-original[i,:2];distance=float(np.linalg.norm(offset))
                    if distance>options.max_offset:trial[i,:2]=original[i,:2]+offset*(options.max_offset/distance)
                    if not connection_safe(tuple(q[i-1]),tuple(trial[i])) or not connection_safe(tuple(trial[i]),tuple(q[i+1])):
                        continue
                    new_gaps=list(gaps);new_gaps[i]=gap(trial[i]);candidate=objective(trial,new_gaps)
                    if candidate+1e-9<score:
                        q,gaps,score=trial,new_gaps,candidate;changed=True;stats['accepted_updates']+=1
                        break
            stats['iterations']=iteration+1
            if not changed or deadline-time.monotonic()<max(.005,baseline_seconds*.75):break
        if not stats['accepted_updates']:return done(original,'no_improvement')
        # Recheck every output edge after the last update, with the SAME map.
        final_min=inspect(q)
        if final_min is None:return done(original,'final_segment_rejected')
        if final_min+1e-7<baseline_min:return done(original,'clearance_regression')
        check_time()
        stats.update(accepted=True,objective=score,min_extra_clearance_lower_bound_m=final_min,
            max_displacement_m=float(np.linalg.norm(q[:,:2]-original[:,:2],axis=1).max()))
        return done(q,'improved_and_revalidated')
    except TimeoutError:
        stats['budget_exhausted']=True
        return done(original,'budget_exhausted')
    except ValueError as error:
        return done(original,str(error))
