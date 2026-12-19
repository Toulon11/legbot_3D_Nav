"""Reject known drops beside narrow tops without rejecting unknown terrain."""
from collections import deque
import math


def known_support_drop(m, key):
    layer,x,y=key;s=m.settings
    row=m.observed_cell(key)
    if row is None or row['unknown'] or row['solid'] or not math.isfinite(row['G']):return False
    ground=float(row['G']);noise=s.surface_noise_tolerance+1e-7
    cells={(x+dx,y+dy) for dx,dy in m._footprint_offset_set}
    signature=(ground,tuple((xy,m._column_frontier_signatures.get(xy,()),
                            m.columns[xy].obstacle_intervals if xy in m.columns else ())
                           for xy in sorted(cells)))
    old=m._support_extent_cache.get(key)
    if old is not None and old[0]==signature:return old[1]

    # A lower passage proves a drop only when its measured clear interval
    # actually covers this height. A ceiling below it is not such evidence.
    drops=set()
    for xy in cells:
        for g,c,_,_,_ in m._column_known_intervals.get(xy,()):
            upper=c if math.isfinite(c) else g+s.open_ceiling_share_height
            if g+s.step_max+noise<ground<upper-noise:
                drops.add(xy);break
    if drops:
        # Real stairs can span several steps under the body. Follow locally
        # connected measured treads instead of requiring one flat G per disk.
        reached={(x,y)};queue=deque([(x,y,ground)])
        seen=set()
        while queue and drops-reached:
            px,py,height=queue.popleft()
            for dx,dy in ((-1,0),(1,0),(0,-1),(0,1)):
                xy=px+dx,py+dy
                if xy not in cells:continue
                support=m.physical_step_support(layer,*xy,height)
                if support is None:continue
                g=float(support['G'])
                upper=float(support['C_clear'] if support['interval_node'] and math.isnan(support['C']) else support['C'])
                token=(*xy,g)
                if token in seen or upper-max(g,height)+1e-7<s.minimum_clearance:continue
                seen.add(token);reached.add(xy);queue.append((*xy,g))
        result=bool(drops-reached)
    else:result=False
    m._support_extent_cache[key]=(signature,result)
    # Slice workers share this bounded cache; another worker may evict the
    # same entry between selecting a key and removing it.
    if len(m._support_extent_cache)>2048:
        m._support_extent_cache.pop(next(iter(m._support_extent_cache),None),None)
    return result
