#!/usr/bin/env python3
"""Wire transport for TARE and its official terrain analysis dependencies."""
import json
import socket
import sys
from pathlib import Path
import threading
import time
import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import PointStamped, TransformStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Float32
from wire import receive, send
from native_warmup import Warmup


def main():
    rospy.init_node('tare_benchmark_transport')
    server=socket.socket();server.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
    server.bind(('127.0.0.1',11379));server.listen(1)
    sock,_=server.accept();lock=threading.Lock()
    def reply(kind,**items):
        with lock:send(sock,dict(kind=kind,sent_wall=time.time(),**items))
    clock=rospy.Publisher('/clock',Clock,queue_size=32)
    start_pub=rospy.Publisher('/start_exploration',Bool,queue_size=1,latch=True)
    gate=Warmup.from_protocol(sys.argv[1]);started=False
    base=rospy.Publisher('/state_estimation',Odometry,queue_size=32)
    scans=rospy.Publisher('/registered_scan',PointCloud2,queue_size=8)
    terrain=rospy.Publisher('/benchmark/terrain_scan',PointCloud2,queue_size=8)
    tf=tf2_ros.TransformBroadcaster()
    position=None
    terrain_seen={name:None for name in ('/terrain_map','/terrain_map_ext')}
    def terrain_output(message,name):
        if message.width*message.height:
            terrain_seen[name]=time.monotonic()
    terrain_subs=[rospy.Subscriber(name,PointCloud2,lambda m,k=name:terrain_output(m,k),queue_size=1)
                  for name in terrain_seen]
    native_clouds={}
    def native_cloud(message,name):
        native_clouds[name]=dict(points=message.width*message.height,stamp=message.header.stamp.to_sec())
    audit_subs=[rospy.Subscriber('/sensor_coverage_planner/'+name,PointCloud2,
        lambda m,k=name:native_cloud(m,k),queue_size=1)for name in
        ('viewpoint_vis_cloud','filtered_frontier_cloud','uncovered_cloud','uncovered_frontier_cloud',
         'occupied_cloud','free_cloud','unknown_cloud')]
    def waypoint(m):
        if m.header.frame_id not in ('map','/map'):
            reply('invalid_reference_frame',frame=m.header.frame_id);return
        if position is not None:
            reply('path',points=[position,[m.point.x,m.point.y,m.point.z]],stamp=m.header.stamp.to_nsec())
    rospy.Subscriber('/way_point',PointStamped,waypoint,queue_size=1)
    finish_audited=False
    def exploration_finished(message):
        nonlocal finish_audited
        if message.data:
            if not finish_audited:
                record=dict(scans=count,gate=gate.summary(),native_clouds=native_clouds.copy())
                (Path(sys.argv[1]).parent/'tare_native_finish_inputs.json').write_text(json.dumps(record,indent=2)+'\n')
                reply('native_finish_input_audit',**record);finish_audited=True
            reply('begin_return')
    rospy.Subscriber('/sensor_coverage_planner/exploration_finish',Bool,exploration_finished,queue_size=1)
    rospy.Subscriber('/benchmark/tare_stopped',Bool,
        lambda m:reply('finished') if m.data else None,queue_size=1)
    rospy.Subscriber('/runtime',Float32,lambda m:reply('planner_runtime',seconds=m.data),queue_size=1)
    count=0;last_parameters=None
    while not rospy.is_shutdown():
        h,raw=receive(sock)
        stamp=rospy.Time(h['stamp']//1000000000,h['stamp']%1000000000)
        if h['kind']=='clock':clock.publish(Clock(clock=stamp))
        elif h['kind']=='base':
            odom=Odometry();odom.header.stamp=stamp;odom.header.frame_id='map';odom.child_frame_id='base_link'
            for k,v in zip('xyz',h['pose'][:3]):setattr(odom.pose.pose.position,k,v)
            for k,v in zip('xyzw',h['pose'][3:]):setattr(odom.pose.pose.orientation,k,v)
            for k,v in zip('xyz',h['linear']):setattr(odom.twist.twist.linear,k,v)
            for k,v in zip('xyz',h['angular']):setattr(odom.twist.twist.angular,k,v)
            base.publish(odom);position=list(h['pose'][:3])
            t=TransformStamped();t.header=odom.header;t.child_frame_id='base_link'
            for k in 'xyz':setattr(t.transform.translation,k,getattr(odom.pose.pose.position,k))
            t.transform.rotation=odom.pose.pose.orientation;tf.sendTransform(t)
        elif h['kind']=='scan':
            points=np.frombuffer(raw,dtype='<f4').reshape(-1,3)
            packed=np.zeros((len(points),7),dtype='<f4');packed[:,:3]=points
            packed[h['hit_count']:,3]=-1.
            if len(points):packed[0,4:]=h['pose'][:3]
            m=PointCloud2();m.header.stamp=stamp;m.header.frame_id='map'
            m.height=1;m.width=len(points);m.fields=[PointField(name=k,offset=i*4,datatype=7,count=1)
                for i,k in enumerate(('x','y','z','intensity','sensor_x','sensor_y','sensor_z'))]
            m.point_step=28;m.row_step=28*len(points);m.is_dense=True;m.data=packed.tobytes()
            scans.publish(m);count+=1
            m.width=h['hit_count'];m.row_step=28*m.width;m.data=packed[:m.width].tobytes();terrain.publish(m)
            gate.add(stamp.to_sec(),h['hit_count'])
            ready=position is not None and all(t is not None and time.monotonic()-t<1. for t in terrain_seen.values())
            if not started and gate.ready(ready):
                reply('native_start_admitted',inputs='fresh_odometry_and_both_native_terrain_maps',**gate.summary())
                start_pub.publish(Bool(data=True));started=True
            if count%50==0:
                if count>=200:
                    missing=[name for name,seen in terrain_seen.items()
                             if seen is None or time.monotonic()-seen>5.]
                    if missing:reply('invalid_native_perception',missing_or_stale=missing)
                parameters={name:rospy.get_param(name,{}) for name in (
                    '/sensor_coverage_planner/tare_planner_node','/terrainAnalysis','/terrainAnalysisExt')}
                if parameters!=last_parameters:
                    reply('native_runtime_parameters',parameters=parameters);last_parameters=parameters
            if count%50==0:reply('transport',scans=count,hit_count=h['hit_count'],
                free_prefix_count=h['free_prefix_count'],
                receive_latency_ms=(time.time()-h['sent_wall'])*1000)


if __name__=='__main__':main()
