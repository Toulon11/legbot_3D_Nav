"""Fault injection for native ROS controller fairness tests only.

Real PCT constructs the map and ordinary routes. Only the upward query's
completion signal is held pending after reaching the higher measured floor.
No product test hooks, collision bypass, or synthesized motion receipts here.
"""
import inspect
from legbot_exploration.online_pct import OnlinePct


def install(mode):
    original=OnlinePct.frontiers
    signature=inspect.signature(original)
    operation=OnlinePct.observation_task

    def frontiers(self,*args,**kwargs):
        bound=signature.bind(self,*args,**kwargs);bound.apply_defaults()
        active=bound.arguments['seek_ascent'] and bound.arguments['floor'] and bound.arguments['floor'][0]>.10
        if not active:return original(self,*args,**kwargs)
        self._test_pending_ascent=True
        # Obtain a structurally real result at the actual floor. The injected
        # query has no accepted action, and never finishes regardless of maps.
        bound.arguments['seek_ascent']=False
        result=original(*bound.args,**bound.kwargs)
        result.update(clusters=[],query_pending=mode=='query',support_query_pending=mode=='query',
                      support_progress_only=False,upward_support_targets=[],unknown_blockers=[],
                      no_view_clusters=[],observer_timeout_clusters=[])
        return result

    def observation_task(self,buffer,version,op,*args,**kwargs):
        if op=='advance_ascent_slice' and getattr(self,'_test_pending_ascent',False):
            return dict(ready=mode=='slice',reason='test_persistent_next_slice')
        return operation(self,buffer,version,op,*args,**kwargs)

    OnlinePct.frontiers=frontiers
    OnlinePct.observation_task=observation_task
