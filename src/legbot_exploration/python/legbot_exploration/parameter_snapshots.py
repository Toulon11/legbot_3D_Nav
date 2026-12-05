"""Bounded read-only parameter snapshots; no permanently idle RPC clients."""
from collections import Counter
import math
import time
from rcl_interfaces.srv import GetParameters,ListParameters
from rclpy.parameter import parameter_value_to_python


class ParameterSnapshots:
    def __init__(self,node,nodes,values,encode=lambda value:value,timeout=3.,retry=1.,clock=time.monotonic):
        if not all(math.isfinite(v) and v>0 for v in (timeout,retry)):
            raise ValueError('parameter snapshot timeout/retry must be finite and positive')
        self.node,self.nodes,self.values,self.encode=node,tuple(dict.fromkeys(nodes)),values,encode
        self.timeout,self.retry,self.clock=timeout,retry,clock
        self.active={};self.retry_at={};self.stats=Counter();self.closed=False

    def _dispose(self,name,context,retry=False):
        if self.active.get(name) is not context:return
        del self.active[name]  # Ignore late callbacks before cancel/destroy.
        if retry:self.retry_at[name]=self.clock()+self.retry
        future=context.get('future')
        if future is not None:
            context['request_client'].remove_pending_request(future)
            if not future.done():future.cancel()
        for client in context['clients']:self.node.destroy_client(client)

    def _failed(self,name,context):
        if self.active.get(name) is not context:return
        self.stats['errors']+=1;self._dispose(name,context,retry=True)

    def _listed(self,name,context,future):
        if self.active.get(name) is not context:return
        try:
            names=list(future.result().result.names)
            client=context['clients'][1]
            context.update(phase='get',deadline=self.clock()+self.timeout,request_client=client)
            request=client.call_async(GetParameters.Request(names=names));context['future']=request
            request.add_done_callback(lambda result:self._received(name,context,names,result))
        except Exception:self._failed(name,context)

    def _received(self,name,context,names,future):
        if self.active.get(name) is not context:return
        try:
            values=future.result().values
            if len(values)!=len(names):raise ValueError('incomplete parameter response')
            snapshot={key:self.encode(parameter_value_to_python(value)) for key,value in zip(names,values)}
        except Exception:self._failed(name,context);return
        self.values[name]=snapshot;self.stats['completed']+=1
        self._dispose(name,context)

    def tick(self):
        if self.closed:return
        now=self.clock()
        for name in self.nodes:
            if name in self.values:continue
            context=self.active.get(name)
            if context is not None and now>=context['deadline']:
                self.stats['timeouts']+=1
                if context['phase']=='services':self.stats['unavailable']+=1
                self._dispose(name,context,retry=True);continue
            if context is None:
                if now<self.retry_at.get(name,0.):continue
                clients=(self.node.create_client(ListParameters,name.rstrip('/')+'/list_parameters'),
                         self.node.create_client(GetParameters,name.rstrip('/')+'/get_parameters'))
                context=dict(clients=clients,phase='services',deadline=now+self.timeout)
                self.active[name]=context;self.stats['started']+=1
            if context['phase']!='services':continue
            if not all(client.service_is_ready() for client in context['clients']):continue
            try:
                client=context['clients'][0]
                context.update(phase='list',deadline=now+self.timeout,request_client=client)
                future=client.call_async(ListParameters.Request(prefixes=[],depth=0));context['future']=future
                future.add_done_callback(lambda result,n=name,c=context:self._listed(n,c,result))
            except Exception:self._failed(name,context)

    def summary(self):
        return dict(self.stats,live_clients=2*len(self.active),
                    pending_nodes={name:context['phase'] for name,context in self.active.items()})

    def close(self):
        self.closed=True
        for name,context in tuple(self.active.items()):self._dispose(name,context)
