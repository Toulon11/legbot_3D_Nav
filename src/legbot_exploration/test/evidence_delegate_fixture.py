"""Keep a measured ascent hint deferred while its real missing strip is scanned.

Only candidate scheduling is isolated. Map, gap geometry, observer poses,
parking and route checks run through the native implementations.
"""
def install():
    from legbot_exploration.online_pct import OnlinePct
    original=OnlinePct.frontiers

    def frontiers(self,*args,**kwargs):
        result=original(self,*args,**kwargs)
        blockers=result.get('unknown_blockers',())
        if any(abs(b[0]-2.)<.05 for b in blockers):
            result['upward_support_targets']=[]
            result['support_query_pending']=False
        return result

    OnlinePct.frontiers=frontiers
