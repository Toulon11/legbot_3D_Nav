"""Retire stale underside records only after measured free-space contradiction."""
import math
import numpy as np


def surface_free_masks(points, origin, surfaces, resolution, ox, oy, max_range, margin):
    """Reference: 4x4 XY masks at each sampled height of an old surface.

    The return itself and the range boundary are not free observations. A
    ray merely touching the column edge is not assigned to both columns.
    """
    points=np.asarray(points,dtype=float).reshape(-1,3)
    origin=np.asarray(origin,dtype=float)
    delta=points-origin
    distance=np.linalg.norm(delta,axis=1)
    result=[]
    for x,y,z in surfaces:
        with np.errstate(divide='ignore',invalid='ignore'):
            t=(z-origin[2])/delta[:,2]
        valid=(t>0)&(t<1)&(t*distance<max_range-margin)&((1-t)*distance>margin)
        cross=origin[:2]+t[valid,None]*delta[valid,:2]
        local=(cross-[ox+x*resolution,oy+y*resolution])/resolution+.5
        valid=np.all((local>1e-9)&(local<1-1e-9),axis=1)
        cells=np.floor(local[valid]*4).astype(int)
        mask=0
        for i,j in cells:mask |= 1<<int(i+4*j)
        result.append(mask)
    return result


class SurfaceRetirement:
    def __init__(self):
        self.pending={}
        self.retired=0
        self.last_candidates=0
        self.last_ms=0.
        try:
            from _legbot_layer_kernels import surface_free_masks as native
        except ImportError:
            native=surface_free_masks
        self.kernel=native

    def observe(self, mapping, points, rays, origin):
        """New G and old C are not silently treated as a new solid slab.

        They remain blocking until EVERY measured height and XY subcell of
        the old C has independent free-ray observations in several frames.
        An actual hit on C resets that evidence. No G is inferred or moved.
        """
        s=mapping.settings;serial=mapping.integrated_serial
        candidates=[];levels=[];live=set()
        touched=set(map(tuple,mapping.indices_array(points)))
        # Once a new, directly observed G starts a conflict, later rays may
        # pass through that column and terminate elsewhere. They are still
        # valid observations of the OLD surface. Do not require another hit
        # on G in that exact column in every scan, or discard earlier masks
        # merely because a different column was observed in between.
        touched.update(k[:2] for k in self.pending if math.hypot(
            s.origin_x+k[0]*s.resolution-origin[0],
            s.origin_y+k[1]*s.resolution-origin[1])<=s.reliable_observation_range+s.resolution)
        for xy in sorted(touched):
            xy=tuple(map(int,xy));column=mapping.columns.get(xy)
            if column is None:continue
            for old in column.values():
                if old.orientation!=-1 or not old.mature:continue
                token=(*xy,old.id)
                if old.last_seen==serial:
                    self.pending.pop(token,None)
                    continue
                # A stale C inside the required headroom blocks this new G
                # even if it did not merge into the same raw occupied span.
                # A wall/ceiling alone, a new floor elsewhere, or mere ageing
                # cannot initiate retirement.
                fresh=any(g.orientation==1 and g.mature and
                          (g.last_seen==serial or token in self.pending) and
                          g.support_hit_z is not None and
                          s.surface_noise_tolerance<old.high-g.support_hit_z<=
                          s.minimum_clearance+1e-7 for g in column.values())
                if not fresh:continue
                samples=np.linspace(old.low,old.high,max(2,math.ceil(
                    (old.high-old.low)/max(s.surface_noise_tolerance*.5,1e-6))+1))
                signature=(old.last_seen,old.low,old.high)
                counts=self.pending.get(token)
                if counts is None or counts[0]!=signature:
                    counts=(signature,np.zeros((len(samples),16),dtype=np.int32))
                    self.pending[token]=counts
                start=len(levels)
                levels.extend((*xy,float(z)) for z in samples)
                candidates.append((xy,old,token,start,len(levels),counts[1]))
                live.add(token)
        self.last_candidates=len(candidates)
        if not candidates:
            self.pending.clear()
            return set()
        masks=self.kernel(rays,origin,levels,s.resolution,s.origin_x,s.origin_y,
                          s.reliable_observation_range,s.surface_noise_tolerance)
        removed=set()
        for xy,old,token,lo,hi,counts in candidates:
            for row,mask in zip(counts,masks[lo:hi]):
                for bit in range(16):
                    if int(mask)&(1<<bit):row[bit]=min(s.maturity_min_points,row[bit]+1)
            if not np.all(counts>=s.maturity_min_points):continue
            column=mapping.columns[xy]
            column.surfaces.remove(old);column._sort()
            mapping.surface_records-=1
            # Rebuild only from retained measured endpoints; never retain the
            # artificial bridge that was made by the retired endpoint.
            previous=column.obstacle_intervals
            column._obstacle_samples=()
            mapping._remember_obstacles(column,[z for r in column.values() for z in (r.low,r.high)])
            mapping._commit_obstacle_changes({xy:previous})
            self.pending.pop(token,None);self.retired+=1;removed.add(xy)
        # Keep bounded evidence only while a near, touched conflict exists.
        self.pending={k:v for k,v in self.pending.items() if k in live}
        if removed:
            mapping.dirty.update(removed);mapping.export_dirty_columns.update(removed)
            affected=mapping.surface_relations.invalidate(removed)
            mapping.evidence_dirty.update(affected)
            mapping.surface_observation.refresh_relations(affected)
            mapping.evidence_revision+=1
        return removed
