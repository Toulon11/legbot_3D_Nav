"""Lost/late/incomplete replies must retry without leaking idle ROS clients."""
import os,tempfile,time,threading
os.environ['ROS_DOMAIN_ID']=str(150+os.getpid()%65)
os.environ['ROS_LOG_DIR']=tempfile.mkdtemp(prefix='parameter_snapshot_')
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rcl_interfaces.srv import GetParameters,ListParameters
from rcl_interfaces.msg import ParameterValue,ParameterType
from legbot_exploration.parameter_snapshots import ParameterSnapshots

def main():
    rclpy.init();reader=Node('snapshot_reader');server=Node('snapshot_source',start_parameter_services=False)
    counts=dict(list=0,get=0)
    def listed(request,response):
        counts['list']+=1
        if counts['list']==1:
            time.sleep(.8);response.result.names=['stale']
        else:response.result.names=['speed']
        return response
    def received(request,response):
        if request.names==['stale']:
            response.values=[ParameterValue(type=ParameterType.PARAMETER_DOUBLE,double_value=999.)]
        else:
            counts['get']+=1
            if counts['get']>1:
                response.values=[ParameterValue(type=ParameterType.PARAMETER_DOUBLE,double_value=.5)]
        return response
    server.create_service(ListParameters,'/snapshot_source/list_parameters',listed)
    server.create_service(GetParameters,'/snapshot_source/get_parameters',received)
    executor=SingleThreadedExecutor();executor.add_node(server)
    worker=threading.Thread(target=executor.spin);worker.start()
    baseline=len(tuple(reader.clients));values={}
    manager=ParameterSnapshots(reader,['/snapshot_source'],values,timeout=.35,retry=.1)
    def pump(seconds,condition=lambda:False):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            manager.tick();rclpy.spin_once(reader,timeout_sec=.01)
            if condition():return
    try:
        pump(8.,lambda:bool(values))
        assert values=={'/snapshot_source':{'speed':.5}},(values,manager.summary(),counts)
        assert manager.summary()['timeouts']>=1,manager.summary()
        assert manager.summary()['errors']>=1,manager.summary()
        assert manager.summary()['completed']==1,manager.summary()
        pump(.3)
        assert values['/snapshot_source']=={'speed':.5},'late result overwrote a fresh snapshot'
        assert manager.summary()['live_clients']==0 and len(tuple(reader.clients))==baseline
        manager.close()
        manager=ParameterSnapshots(reader,['/snapshot_absent'],{},timeout=.1,retry=.1)
        pump(.35)
        assert manager.summary()['unavailable']>=1,manager.summary()
        manager.close();assert len(tuple(reader.clients))==baseline
        print('PASS bounded retry, late reply isolation, incomplete reply rejection, successful and shutdown client disposal')
    finally:
        manager.close();executor.shutdown();worker.join(timeout=2.)
        reader.destroy_node();server.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
