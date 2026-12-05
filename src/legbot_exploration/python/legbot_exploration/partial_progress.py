"""Partial navigation requires unresolved evidence, never a known-wall excuse."""
from collections import deque
import math
import numpy as np
from .navigation_evidence import target_status


def gap_component(m, point, cache):
    """Bounded 4-connected missing component plus a footprint-wide opening.

    Unknown is a reason to observe, never a measured traversability claim.
    Stop the flood as soon as sufficient area is proved; do not scan the map.
    """
    s=m.settings;res=s.resolution;radius=s.robot_radius+s.safety_margin
    seed=tuple(map(int,m.indices(point)));ground=float(point[2])
    required=max(1,math.ceil(math.pi*radius*radius/(res*res)-1e-9))
    span=math.ceil(radius/res+.5)
    def state(xy):
        key=(*xy,round(ground,6))
        if key not in cache:
            p=(*m.position((0,*xy)),ground)
            status=target_status(m,p)
            cache[key]=('obstacle' if m.ground_band_obstacle(xy,ground) or
                        status.get('resolution_reason')=='known_obstacle' else
                        'known' if status['resolved'] else 'missing')
        return cache[key]
    if state(seed)!='missing':
        return dict(ready=False,reason='gap_not_unknown',cells=0,required_cells=required)
    # Intersect the disc with voxel boundaries, not only voxel centers.
    for dx in range(-span,span+1):
        for dy in range(-span,span+1):
            if math.hypot(max(0.,abs(dx)*res-res/2),max(0.,abs(dy)*res-res/2))>radius+1e-7:continue
            if state((seed[0]+dx,seed[1]+dy))=='obstacle':
                return dict(ready=False,reason='gap_opening_too_narrow',cells=0,required_cells=required)
    queue=deque([seed]);seen={seed};count=0
    # An oversized component cannot require an unbounded search: a connected
    # component of n cells contains n cells within n-1 Manhattan steps.
    while queue and count<required:
        xy=queue.popleft();count+=1
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)):
            other=(xy[0]+dx,xy[1]+dy)
            if other not in seen:
                seen.add(other)
                if state(other)=='missing':queue.append(other)
    return dict(ready=count>=required,reason='gap_component_large_enough' if count>=required else
                'gap_component_too_small',cells=count,required_cells=required,
                minimum_area=math.pi*radius*radius,resolution=res)


def admit_partial(adapter, start, target, route, metadata, options=None):
    m=adapter.map;s=m.settings
    floor=(options or {}).get('floor')
    if floor is not None:
        height,slack=map(float,floor)
        if abs(float(target[2])-adapter.reference_height-height)>slack+1e-7:
            return dict(ready=False,reason='partial_target_outside_floor',unknown_blockers=[])
        if any(abs(float(p[2])-adapter.reference_height-height)>slack+1e-7 for p in route):
            return dict(ready=False,reason='partial_route_outside_floor',unknown_blockers=[])
    # This check runs after native complete search. A wall beside a route or
    # across the straight line must not suppress a successful detour.
    tolerance=float((options or {}).get('xy_tolerance',.15))
    parking=m.frontier_index.observation_model.pose_search._arrival_stop(
        target,s.robot_radius+s.safety_margin+tolerance)[2]
    if parking['reason'] in ('arrival_obstacle_footprint','arrival_unsafe_stop_area'):
        return dict(ready=False,reason='partial_goal_known_obstacle',unknown_blockers=[])
    target=np.asarray(target,float)
    end=np.asarray(route[-1],float).copy();end[2]-=adapter.reference_height
    forward=target[:2]-end[:2];distance=float(np.linalg.norm(forward))
    if distance<=1e-7:
        return dict(ready=False,reason='partial_without_unknown_evidence',unknown_blockers=[])
    forward/=distance;side=np.array((-forward[1],forward[0]))
    width=s.robot_radius+s.safety_margin+s.resolution
    limit=max(2.,s.robot_radius+s.safety_margin+s.observation_revisit_radius)
    candidates=list(metadata.get('unknown_blockers',()))
    # Final admission can fail on an unknown stopping footprint even if the
    # native graph reaches its center; preserve those concrete missing cells.
    for name in ('goal_check','target_parking','arrival_area'):
        candidates.extend(metadata.get(name,{}).get('unknown_blockers',()))
    model=m.frontier_index.observation_model
    admitted=[];blocked=0;gap_failures={};states={};certificates=[]
    for point in candidates:
        p=np.asarray(point[:3],float);delta=p[:2]-end[:2]
        # A missing patch downstairs cannot certify progress toward an
        # upstairs frontier sharing its XY. Evidence has the task's height.
        if floor is not None and abs(p[2]-height)>slack+1e-7:continue
        if (np.linalg.norm(delta)>limit or forward@delta<-(s.robot_radius+s.safety_margin) or
                abs(side@delta)>width or
                forward@delta>distance+s.robot_radius+s.safety_margin+tolerance):continue
        # Unknown space beyond the destination's stopping footprint cannot
        # certify a small, unrelated gap at the requested frontier itself.
        if target_status(m,p)['resolved']:continue
        # Test only known geometry between this safe endpoint and its nearby
        # evidence gap, using the physical vertical bands. It does not assume
        # a flat 2-D wall across all floors or treat unknown as measured free.
        a=end.copy();b=p.copy();a[2]+=s.minimum_clearance/2;b[2]+=s.minimum_clearance/2
        if model.ray_blocked(a,b):blocked+=1;continue
        component=gap_component(m,p,states)
        if not component['ready']:
            key=component['reason'];gap_failures[key]=gap_failures.get(key,0)+1;continue
        admitted.append(point)
        certificates.append(dict(position=list(point[:3]),**component))
    if admitted:
        return dict(ready=True,reason='partial_unknown_evidence',
                    unknown_blockers=m.merge_unknown_blockers(admitted,end),gap_certificates=certificates)
    return dict(ready=False,reason='partial_unknown_gap_insufficient' if gap_failures else
                'partial_known_barrier' if blocked else 'partial_without_unknown_evidence',
                unknown_blockers=[],gap_rejections=gap_failures)
