"""Independent reported metrics, never used to make navigation decisions."""
import math
from collections import Counter
import numpy as np

MEASUREMENT_SCHEMA='public_ray_voxel_surface_and_ground_v3_return_attempt'


def mission_outcomes(comparison,voxel,protocol):
    """Strict exploration-before-return success, independent of final coverage.

    No phase declaration means no demonstrated completed exploration phase.
    A return attempt may succeed after visiting only a subset of the floors;
    it does not make that partial exploration a full mission success.
    """
    phase=comparison.get('exploration_phase') or {}
    phase3d=voxel.get('exploration_phase') or {}
    floors={f['name'] for f in protocol['floors']}
    visited=set(phase.get('physically_visited_floors',[]))
    floor_cover=phase.get('floor_coverage_ratio',{})
    threshold=protocol['success_coverage_ratio']
    per_floor={name:bool(name in visited and floor_cover.get(name) is not None and
        floor_cover[name]+1e-12>=threshold) for name in sorted(floors)}
    valid=bool(comparison.get('measurement_valid') and voxel.get('measurement_valid') and
        phase3d.get('sensor_window_valid'))
    coverage=phase3d.get('coverage_ratio')
    explored=bool(valid and floors<=visited and coverage is not None and coverage+1e-12>=threshold)
    returned=bool(comparison.get('return_attempted') and comparison.get('returned_home'))
    return_ok=returned or not protocol['return_home']
    finalized=comparison.get('finalized',False)
    return dict(exploration_3d_success=explored if finalized else None,
        per_floor_exploration_success=per_floor if finalized else None,
        return_attempted=comparison.get('return_attempted',False),
        return_success=returned if finalized else None,
        strict_task_success=bool(explored and all(per_floor.values()) and return_ok) if finalized else None)


def statistics(values):
    a=np.asarray([v for v in values if v is not None and math.isfinite(v)],dtype=float)
    return dict(count=len(a),mean=float(a.mean()) if len(a) else None,
                std_sample=float(a.std(ddof=1)) if len(a)>1 else None,
                median=float(np.median(a)) if len(a) else None,
                min=float(a.min()) if len(a) else None,max=float(a.max()) if len(a) else None,
                p95=float(np.percentile(a,95)) if len(a) else None)


def path_geometry(points,spacing=.2):
    """Length and curvature of an arclength-resampled 3D polyline.

    Curvature uses the circumcircle of each consecutive triple. This is a
    disclosed discrete estimator, not an undocumented claim of identical paper
    code. It must not be interpreted as executed EGO trajectory curvature.
    """
    p=np.asarray(points,dtype=float).reshape(-1,3)
    if not np.isfinite(p).all():raise ValueError('nonfinite path')
    if not math.isfinite(spacing) or spacing<=0:raise ValueError('positive spacing required')
    if len(p):p=p[np.r_[True,np.linalg.norm(np.diff(p,axis=0),axis=1)>1e-9]]
    lengths=np.linalg.norm(np.diff(p,axis=0),axis=1)
    total=float(lengths.sum())
    result=dict(length_xyz_m=total,length_xy_m=float(np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1).sum()),
                mean_curvature_m_inv=None,max_curvature_m_inv=None,sampling_m=spacing)
    if len(p)<3 or total<2*spacing:return result
    distance=np.r_[0.,np.cumsum(lengths)]
    at=np.linspace(0.,total,max(3,int(np.ceil(total/spacing))+1))
    q=np.column_stack([np.interp(at,distance,p[:,k]) for k in range(3)])
    u=q[1:-1]-q[:-2];v=q[2:]-q[1:-1]
    denominator=np.linalg.norm(u,axis=1)*np.linalg.norm(v,axis=1)*np.linalg.norm(u+v,axis=1)
    valid=denominator>1e-12
    curvature=2*np.linalg.norm(np.cross(u[valid],v[valid]),axis=1)/denominator[valid]
    if len(curvature):result.update(mean_curvature_m_inv=float(curvature.mean()),max_curvature_m_inv=float(curvature.max()))
    return result


class OccupiedHits:
    """Static-scene occupied-hit voxels from matched, range-filtered returns.

    No free-space credit, solid-volume ground-truth claim or temporal clearing.
    This deliberately names its estimator; RAEM's private occupancy integration
    and final-RAEM denominator are not available for exact reproduction.
    """
    def __init__(self,resolution):
        if not math.isfinite(resolution) or resolution<=0:raise ValueError('invalid voxel size')
        self.resolution=resolution;self.keys=set()

    def observe(self,points):
        p=np.asarray(points,dtype=float).reshape(-1,3)
        p=p[np.isfinite(p).all(axis=1)]
        if not len(p):return
        keys=np.unique(np.floor(p/self.resolution).astype('<i8'),axis=0)
        self.keys.update(row.tobytes() for row in keys)

    @property
    def volume(self):return len(self.keys)*self.resolution**3


def pct_summary(events):
    """All ended PCT requests, including failures, timeouts and partial plans."""
    rows=[r for r in events if r.get('planner') in ('layer','recovery_layer')]
    complete=[r for r in rows if r.get('usable') and not r.get('partial')]
    partial=[r for r in rows if r.get('usable') and r.get('partial')]
    searches=[];nodes=[];geometries=[]
    for r in rows:
        search=r.get('backend',{}).get('anchor_search',{})
        attempts=search.get('attempts',[])
        if attempts and all('search_ms' in a for a in attempts):searches.append(sum(a['search_ms'] for a in attempts))
        if attempts:nodes.append(sum(a.get('search_nodes',0) for a in attempts))
        if r.get('usable') and not r.get('partial'):
            geometry=r.get('route_geometry')
            if geometry is None and r.get('route_xyz'):geometry=path_geometry(r['route_xyz'])
            if geometry is not None:geometries.append(geometry)
    return dict(schema=MEASUREMENT_SCHEMA,requests=len(rows),complete_successes=len(complete),partial_usable=len(partial),
        complete_success_rate=len(complete)/len(rows) if rows else None,
        query_total_ms=statistics([r.get('planning_ms') for r in rows]),
        search_only_ms=statistics(searches),native_discovered_nodes=statistics(nodes),
        complete_path_length_xyz_m=statistics([g['length_xyz_m'] for g in geometries]),
        complete_path_mean_curvature_m_inv=statistics([g['mean_curvature_m_inv'] for g in geometries]),
        reasons=dict(Counter(r.get('reason','') for r in rows)),
        geometry_samples=len(geometries),trajectory_optimization_ms=None,
        missing_search_timing_requests=len(rows)-len(searches),
        requests_detail=[dict(goal_id=r.get('goal_id'),attempt_id=r.get('attempt_id'),
            layer_version=r.get('layer_version'),reason=r.get('reason'),
            complete=bool(r.get('usable') and not r.get('partial')),partial=bool(r.get('partial')),
            query_total_ms=r.get('planning_ms'),route_geometry=r.get('route_geometry'),
            search_attempts=r.get('backend',{}).get('anchor_search',{}).get('attempts',[])) for r in rows],
        scopes=dict(query_total='online query including safety/connection checks, excluding result serialization',
                    search_only='native A* invocation, includes native safety callbacks, summed across anchor pairs',
                    curvature='3D global PCT polyline, resampled at 0.2 m; not EGO executed trajectory',
                    optimization='no separate PCT trajectory optimizer in this exploration chain; EGO is a separate stage',
                    nodes='native sparse_nodes allocation count, summed over anchor attempts; not an expanded-node counter'))
