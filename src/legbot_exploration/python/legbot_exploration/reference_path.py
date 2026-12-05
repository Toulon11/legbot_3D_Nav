"""Obstacle-aware reference thinning. Only selects existing PCT points."""
import math
import time


def adaptive_reference(points,start,spacing,corner_degrees,near_obstacle,connection_safe,deadline,height_epsilon=0.):
    points=[tuple(map(float,p)) for p in points]
    stats=dict(input=len(points),output=len(points),protected_corners=0,restored_segments=0,budget_exhausted=False)
    if len(points)<3:return points,stats
    if not all(math.isfinite(v) for v in (spacing,corner_degrees)) or spacing<=0 or not 0<corner_degrees<180:
        raise ValueError('invalid adaptive reference settings')
    protected=[False]*len(points);protected[0]=protected[-1]=True
    def expired():
        if time.monotonic()>=deadline:stats['budget_exhausted']=True;return True
        return False
    # Keep real vertical transitions, not millimetre-level floor/pose noise.
    # Use the existing PCT surface-noise model instead of another height knob.
    for i in range(1,len(points)):
        if abs(points[i][2]-points[i-1][2])>max(1e-6,height_epsilon):protected[i-1]=protected[i]=True
    near_cache={}
    def near(i):
        if i not in near_cache:
            if expired():raise TimeoutError()
            near_cache[i]=near_obstacle(points[i])
        return near_cache[i]
    try:
        for i,p in enumerate(points[:-1]):
            if expired():return points,stats
            a=points[i-1] if i else start;b=points[i+1]
            incoming=(p[0]-a[0],p[1]-a[1]);outgoing=(b[0]-p[0],b[1]-p[1])
            scale=math.hypot(*incoming)*math.hypot(*outgoing)
            if scale<=1e-12:continue
            angle=math.degrees(math.acos(max(-1.,min(1.,sum(x*y for x,y in zip(incoming,outgoing))/scale))))
            if angle>corner_degrees and near(i):
                stats['protected_corners']+=1
                protected[i]=True
                # Extend through ORIGINAL trajectory neighbours until the first
                # confirmed open point on each side. Include that boundary so
                # the sparse segment cannot bypass the protected region.
                for direction in (-1,1):
                    index=i+direction
                    while 0<=index<len(points):
                        protected[index]=True
                        if not near(index):break
                        index+=direction
        selected=[0]
        for i in range(1,len(points)):
            if expired():
                selected.extend(range(selected[-1]+1,len(points)));break
            previous=selected[-1]
            if not protected[i] and math.dist(points[i],points[previous])<spacing:continue
            if i>previous+1 and not connection_safe(points[previous],points[i]):
                stats['restored_segments']+=1;selected.extend(range(previous+1,i+1))
            else:selected.append(i)
    except TimeoutError:
        stats['budget_exhausted']=True
        return points,stats
    result=[points[i] for i in selected]
    stats['output']=len(result)
    stats['protected_points']=sum(protected);stats['near_queries']=len(near_cache)
    return result,stats
