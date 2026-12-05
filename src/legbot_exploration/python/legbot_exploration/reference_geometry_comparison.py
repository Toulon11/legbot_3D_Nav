"""Same committed map/start/goal comparison, including failed refinements."""
import math
import time
import numpy as np
from .literature_metrics import path_geometry
from .reference_geometry import GeometryOptions


def compare_geometry(adapter,version,start,path,options=None,preparation=None):
    cfg=GeometryOptions(**(options or {}));cfg.validate()
    prep=dict(spacing=.5,corner_degrees=20.,obstacle_margin=.2,budget_ms=50.)
    prep.update(preparation or {})
    began=time.perf_counter()
    baseline,prep_stats=adapter.prepare_reference(b'',version,start,path,prep)
    prep_ms=1000*(time.perf_counter()-began)
    optimized,stats=adapter.optimize_reference(b'',version,start,baseline,vars(cfg))
    gap,connection=adapter.reference_geometry_queries(b'',version,cfg.preferred_clearance)
    def measure(points):
        result=path_geometry(points);minimum=cfg.preferred_clearance
        began=time.perf_counter();valid=True;reason='ok'
        # Independently revisit both whole polylines after optimization. The
        # clearance metric is capped, and records a lower bound in open space.
        deadline=time.monotonic()+2.
        try:
            for a,b in zip(points[:-1],points[1:]):
                if time.monotonic()>=deadline:raise TimeoutError()
                if not connection(a,b):valid=False;reason='segment_rejected';break
                n=max(1,math.ceil(math.dist(a,b)/(adapter.map.settings.resolution*.25)))
                for i in range(n+1):
                    if time.monotonic()>=deadline:raise TimeoutError()
                    p=np.asarray(a)+(np.asarray(b)-a)*(i/n);distance=gap(tuple(p))
                    if distance is None:valid=False;reason='missing_evidence';break
                    minimum=min(minimum,distance)
                if not valid:break
        except TimeoutError:valid=False;reason='inspection_budget_exhausted'
        result.update(safety_verified=valid,verification_reason=reason,
            min_extra_clearance_lower_bound_m=minimum if valid else None,
            clearance_cap_m=cfg.preferred_clearance,inspection_ms=1000*(time.perf_counter()-began))
        return result
    return dict(baseline=measure(baseline),optimized=measure(optimized),refinement=stats,
        preparation=prep_stats,preparation_ms=prep_ms,
        baseline_route=baseline,optimized_route=optimized,
        scopes=dict(geometry='same committed map, measured input reference, fixed endpoint and Z',
            timing='native PCT query, reference preparation, refinement and independent measurement are separate',
            clearance='outside existing robot envelope; lower bound capped at preferred clearance',
            no_claim='not GPMP reproduction, not EGO spline or robot physical stability'))
