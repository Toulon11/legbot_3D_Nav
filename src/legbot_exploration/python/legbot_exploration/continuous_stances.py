"""Bounded sub-cell stances; measured support and public admission stay mandatory."""
import math
import numpy as np


PARKING_CONFLICTS = frozenset(('arrival_unsafe_stop_area', 'arrival_obstacle_footprint'))


def refine_stances(mapping, point, reference_height, limit=8):
    """Half-grid midpoints between same-height, natively admissible supports.

    Keep the anchor's measured G, never interpolate between stair heights.
    This only proposes geometry; the caller must check the complete arrival
    disk, headroom and observation before accepting any proposed stance.
    """
    m,s=mapping,mapping.settings
    if not s.continuous_stances:return []
    point=np.asarray(point,float);xy=tuple(map(int,m.indices(point)))
    if np.linalg.norm(np.asarray(m.position((0,*xy)))-point[:2])>1e-7:return []
    body=(*point[:2],point[2]+reference_height)
    anchor=m.point_safe_check(body,reference_height,height_tolerance=s.surface_noise_tolerance)
    if not anchor['ready']:return []
    out=[]
    for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
        other=(xy[0]+dx,xy[1]+dy)
        row=m.footprint_support(anchor['layer'],*other,float(point[2]))
        if (row is None or row['unknown'] or row['solid'] or not row['measured'] or not row['g_mature'] or
                abs(float(row['G'])-point[2])>s.surface_noise_tolerance+1e-7 or
                not m.surface_observation.is_ground_source(other,int(row['g_surface_id']))):continue
        target=(*m.position((0,*other)),float(row['G'])+reference_height)
        if not m.point_safe_check(target,reference_height,height_tolerance=s.surface_noise_tolerance)['ready']:continue
        center=(point[:2]+np.asarray(target[:2]))*.5
        out.append((float(center[0]),float(center[1]),float(point[2])))
        if len(out)>=limit:break
    return out


def terminal_connection(mapping, source, target, floor=None):
    """Validate the short native-grid-to-continuous endpoint connection.

    Both arguments are ground coordinates. Every sample uses the original
    body-footprint admission and the same step/shared-clearance predicates.
    """
    m,s=mapping,mapping.settings
    a,b=np.asarray(source,float),np.asarray(target,float)
    if np.linalg.norm(a[:2]-b[:2])>s.resolution/math.sqrt(2.)+1e-6:return False
    n=max(1,int(math.ceil(np.linalg.norm(b[:2]-a[:2])/(s.resolution*.25))))
    previous=None
    for t in np.linspace(0.,1.,n+1):
        point=a*(1-t)+b*t
        check=m.point_safe_check(point,0.,floor=floor,height_tolerance=s.surface_noise_tolerance)
        if not check['ready']:return False
        xy=tuple(map(int,m.indices(point)))
        row=m.observed_cell((check['layer'],*xy))
        ground=float(check['ground_z']);ceiling=float(row['C'])
        if not math.isfinite(ceiling):ceiling=float(row['C_clear'])
        if previous is not None:
            g,c=previous
            if abs(ground-g)>s.step_max+1e-7 or min(ceiling,c)-max(ground,g)+1e-7<s.minimum_clearance:return False
        previous=ground,ceiling
    return True
