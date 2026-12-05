"""Physical parking gaps shared by automatic upward-support recovery tasks."""
from collections import OrderedDict, defaultdict
import math
import weakref
from .navigation_evidence import footprint_status, target_status


class SupportRecovery:
    MAX_GAP_CELLS=512
    def __init__(self, backend):
        self._backend=weakref.ref(backend)
        self.map=backend.map
        self._parking=OrderedDict()
        self.entries=OrderedDict()
        self.index=defaultdict(set)
        self.serial=0

    def known_drop(self, body):
        a=self._backend();height=float(body[2])-a.reference_height;s=self.map.settings
        layer=math.floor((height-s.origin_z)/s.slice_dh+1e-7)+1
        return self.map.known_support_drop((layer,*map(int,self.map.indices(body))))

    def requirement(self, body, tolerance=.15):
        """Inspect the entire stopping disk even if centre admission failed early.

        Missing evidence must never mask a measured wall in another disk cell.
        Keep uncapped physical gaps here; the wire review list may be capped.
        """
        a=self._backend();m=self.map;s=m.settings
        radius,_,stamp=a._arrival_geometry(body,tolerance)
        key=tuple(body),tolerance,stamp
        if key in self._parking:return self._parking[key]
        height=float(body[2])-a.reference_height
        layer=math.floor((height-s.origin_z)/s.slice_dh)+1
        missing=[];unsafe=[]
        for x,y,_ in m.footprint_cells(body,radius):
            xy=(x,y)
            state,row=footprint_status(m,layer,xy,height)
            if m.ground_band_obstacle(xy,height) or state=='unsafe':unsafe.append(xy)
            elif state=='missing':missing.append((*m.position((layer,x,y)),height,layer))
        result=dict(missing=missing,unsafe=unsafe)
        self._parking[key]=result
        while len(self._parking)>1024:self._parking.popitem(last=False)
        return result

    def _key(self, point):
        x,y=map(int,self.map.indices(point))
        return x,y,float(point[2])

    def _bins(self, point, neighbours=False):
        x,y,h=point;band=math.floor(h/max(self.map.settings.surface_noise_tolerance,1e-7))
        for dx in (-1,0,1) if neighbours else (0,):
            for dy in (-1,0,1) if neighbours else (0,):
                for dz in (-1,0,1) if neighbours else (0,):yield x+dx,y+dy,band+dz

    def _state(self, key):
        x,y,h=key;point=(*self.map.position((0,x,y)),h)
        status=target_status(self.map,point)
        if status['resolved']:return (2,status['resolution_reason'])
        if status['resolution_reason']=='missing_continuous_clearance':
            return (1,int(status.get('clearance_lower_bound',0.)/self.map.settings.resolution+1e-6))
        return (0,)

    def _matching(self, points):
        found=set();tol=self.map.settings.surface_noise_tolerance+1e-7
        keys=list(map(self._key,points))
        for key in keys:
            for bucket in self._bins(key,True):found.update(self.index.get(bucket,()))
        return [i for i in found if any(abs(h-g)<=tol and abs(x-u)<=1 and abs(y-v)<=1
                for x,y,h in self.entries[i]['states'] for u,v,g in keys)]

    def _improved(self, entry):
        for key,old in entry['states'].items():
            state=self._state(key)
            if state[0]>old[0] or (old[0]==1 and state[0]==1 and state[1]>old[1]):return True
        return False

    def available(self, points):
        for i in self._matching(points):
            entry=self.entries[i]
            if entry['failures']>=2:
                if not self._improved(entry):return False
                entry['failures']=0
                entry['states']={key:self._state(key) for key in entry['states']}
        return True

    def begin(self, points):
        ids=self._matching(points)
        if ids:i=min(ids)
        else:
            self.serial+=1;i=self.serial
            self.entries[i]=dict(states={},failures=0)
        entry=self.entries[i]
        for other in ids:
            if other==i:continue
            previous=self.entries.pop(other)
            entry['failures']=max(entry['failures'],previous['failures'])
            for key,state in previous['states'].items():
                if key in entry['states'] or len(entry['states'])<self.MAX_GAP_CELLS:
                    entry['states'].setdefault(key,state)
                for bucket in self._bins(key):
                    self.index[bucket].discard(other)
                    if key in entry['states']:self.index[bucket].add(i)
                    if not self.index[bucket]:del self.index[bucket]
        for point in points:
            key=self._key(point)
            if key not in entry['states']:
                if len(entry['states'])>=self.MAX_GAP_CELLS:continue
                entry['states'][key]=self._state(key)
                for bucket in self._bins(key):self.index[bucket].add(i)
        self.entries.move_to_end(i)
        while len(self.entries)>128:
            old,record=self.entries.popitem(last=False)
            for key in record['states']:
                for bucket in self._bins(key):
                    self.index[bucket].discard(old)
                    if not self.index[bucket]:del self.index[bucket]
        return entry

    def note(self, points, exhausted=False):
        if not points:return dict(ready=False,reason='support_gap_unavailable')
        entry=self.begin(points);useful=self._improved(entry)
        entry['failures']=0 if useful else max(entry['failures']+1,2 if exhausted else 0)
        entry['states']={key:self._state(key) for key in entry['states']}
        return dict(ready=useful,reason='support_gap_exhausted' if entry['failures']>=2 else
                    'support_gap_improved' if useful else 'support_gap_no_progress',
                    no_progress=entry['failures'])

    def points(self, body, blockers=()):
        return self.requirement(body)['missing']+[tuple(p[:4]) for p in (blockers or ())]

    def permit(self, start, target, end, blockers):
        a=self._backend();body=(*target[:2],target[2]+a.reference_height)
        check=self.requirement(body);points=check['missing']+list(blockers)
        # The caller has admitted the entire partial route and its own stop.
        # Final-target parking conflicts and exhausted scan budgets do not
        # invalidate a different, safe intermediate stop. Candidate admission
        # and subsequent target retirement still reject the bad final stance.
        ground=(*start[:2],start[2]-a.reference_height)
        known_drop=self.known_drop(body)
        moved=math.dist(ground[:2],end[:2])>=.10
        advances=(math.dist(ground[:2],target[:2])-math.dist(end[:2],target[:2])>=.10 or
                  end[2]-ground[2]>=.05)
        # The caller already validated the entire partial route and stop.
        # Without progress, use the existing safe-view recovery search instead.
        allowed=not known_drop and moved and advances and end[2]>=ground[2]-.05-1e-7
        return dict(ready=allowed,reason='support_known_drop' if known_drop else 'support_safe_progress' if allowed else
                    'support_requires_verified_observer',
                    target_parking_conflict=bool(check['unsafe']),
                    target_gap_exhausted=not self.available(points))
