"""Read-only discovery scope over connected, directly measured platform Gs.

This is not traversability: parking and every complete native route retain
their ordinary safety checks. No ceiling, empty cell or inferred G is used.
"""
from collections import deque
import numpy as np

NEIGHBOURS=tuple((x,y) for x in (-1,0,1) for y in (-1,0,1) if x or y)


class PlatformEvidence:
    def __init__(self, mapping, ground, tolerance):
        self.revision=mapping.revision
        self.tolerance=float(tolerance)
        self.members=set()
        self.grounds={}
        self.mapping=mapping
        self.tiles={}
        self.band=None
        size=mapping.settings.block_size
        self.empty=np.zeros((size,size),dtype=bool)
        xy=tuple(map(int,mapping.indices(ground)))
        rows=mapping.support_targets.columns.get(xy,())
        root=min(rows,key=lambda row:abs(row[1]-ground[2]),default=None)
        if root is None or abs(root[1]-ground[2])>mapping.settings.surface_noise_tolerance+1e-7:
            return
        pending=deque([(xy,root)])
        seen={(xy,root[2])}
        low=high=root[1]
        while pending:
            xy,row=pending.popleft()
            if mapping.body_obstacle(xy,row[1]) is not None:continue
            self.members.add((xy,row[2]))
            self.grounds.setdefault(xy,set()).add(row[1])
            low=min(low,row[1]);high=max(high,row[1])
            tile=xy[0]//size,xy[1]//size
            mask=self.tiles.setdefault(tile,np.zeros((size,size),dtype=bool))
            mask[xy[0]%size,xy[1]%size]=True
            for dx,dy in NEIGHBOURS:
                other=xy[0]+dx,xy[1]+dy
                for neighbour in mapping.support_targets.columns.get(other,()):
                    key=other,neighbour[2]
                    if key in seen or abs(neighbour[1]-row[1])>tolerance+1e-7:continue
                    seen.add(key);pending.append((other,neighbour))
        if self.members:self.band=((low+high)/2.,(high-low)/2.+1e-7)

    def contains_source(self, source):
        return (tuple(source[:2]),source[3]) in self.members

    def contains_ground(self, point):
        xy=tuple(map(int,self.mapping.indices(point)))
        return any(abs(height-point[2])<=1e-7 for height in self.grounds.get(xy,()))

    def component(self, xy):
        x,y=map(int,xy);size=self.empty.shape[0]
        return 0 if self.mask((x//size,y//size),0)[x%size,y%size] else None

    def mask(self, tile, component):
        return self.tiles.get(tuple(tile),self.empty)


def platform_evidence(mapping, ground, tolerance):
    """Reuse the finite scope until its measured support/occupancy changes."""
    cache=getattr(mapping,'_platform_evidence',None)
    xy=tuple(map(int,mapping.indices(ground)))
    rows=mapping.support_targets.columns.get(xy,())
    root=min(rows,key=lambda row:abs(row[1]-ground[2]),default=None)
    if (cache is not None and cache.revision==mapping.revision and
            cache.tolerance==tolerance and root is not None and (xy,root[2]) in cache.members):
        return cache
    result=PlatformEvidence(mapping,ground,tolerance)
    mapping._platform_evidence=result
    return result
