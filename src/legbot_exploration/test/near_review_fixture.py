"""Fault injection: hide safe nearby views until the controller's bounded probe.
Real map, admission checks, and all PCT route searches remain in use.
"""
import inspect
from legbot_exploration.online_pct import OnlinePct


def install(mode):
    original=OnlinePct.frontiers
    signature=inspect.signature(original)

    def frontiers(self,*args,**kwargs):
        bound=signature.bind(self,*args,**kwargs);bound.apply_defaults()
        result=original(self,*args,**kwargs)
        if not bound.arguments['floor'] or not bound.arguments['floor_selection']:return result
        if bound.arguments['nearby_review']:
            print('TEST bounded nearby probe entered',flush=True)
            if mode=='pending':
                for cluster in result['clusters']:cluster['observations']=[]
                result.update(query_pending=True,no_view_clusters=[],observer_timeout_clusters=[])
            return result
        hidden=[]
        for cluster in result['clusters']:
            if cluster['frontier'][0]<0 and cluster['observations']:
                cluster.update(observations=[],floor_failure='floor_missing_observation')
                hidden.append(cluster['id'])
                # Inject an unfinished observation, not an actual tested/rejected
                # ray. The real recheck must still find and admit its own pose.
                search=self.map.frontier_index.floor_view_searches.get(cluster['id'])
                if search is not None:
                    search.tested_poses.clear();search.rejected.clear()
        result['no_view_clusters']=list(set(result['no_view_clusters'])|set(hidden))
        return result
    OnlinePct.frontiers=frontiers
