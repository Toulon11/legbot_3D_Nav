#!/usr/bin/env python3
"""Actual physical clouds to OctoMap; measured planar projection to HPHS."""
import socket
import threading
import time
import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import PointStamped,TransformStamped
from nav_msgs.msg import Odometry,Path
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2,PointField
from std_msgs.msg import Bool,Float32
from tf.transformations import quaternion_matrix,quaternion_from_euler
from wire import send,receive


def main():
    rospy.init_node('hphs_benchmark_transport')
    server=socket.socket();server.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
    server.bind(('127.0.0.1',11379));server.listen(1);sock,_=server.accept();lock=threading.Lock()
    def reply(kind,**kw):
        with lock:send(sock,dict(kind=kind,sent_wall=time.time(),**kw))
    clock=rospy.Publisher('/clock',Clock,queue_size=32)
    odom_pub=rospy.Publisher('/state_estimation',Odometry,queue_size=32)
    physical=rospy.Publisher('/benchmark/physical_scan',PointCloud2,queue_size=8)
    hits_pub=rospy.Publisher('/benchmark/physical_hits',PointCloud2,queue_size=8)
    projected=rospy.Publisher('/sensor_scan',PointCloud2,queue_size=8)
    tf=tf2_ros.TransformBroadcaster();position=None;count=0;last_parameters=None
    def reference(m):
        if m.header.frame_id not in ('map','/map'):
            reply('invalid_reference_frame',frame=m.header.frame_id);return
        if position is not None and m.poses:
            reply('path',points=[position]+[[p.pose.position.x,p.pose.position.y,position[2]]
                for p in m.poses],stamp=m.header.stamp.to_nsec(),native_geometry='Navfn_prefix_to_native_waypoint')
    rospy.Subscriber('/benchmark/hphs_reference_prefix',Path,reference,queue_size=1)
    def waypoint_only(m):
        if position is not None:
            reply('waypoint',point=[m.point.x,m.point.y,position[2]],stamp=m.header.stamp.to_nsec(),
                native_plan_complete=False,native_geometry='upstream_waypoint_fallback_empty_Navfn')
    rospy.Subscriber('/benchmark/hphs_waypoint_only',PointStamped,waypoint_only,queue_size=1)
    rospy.Subscriber('/benchmark/hphs_finished',Bool,lambda m:reply('finished') if m.data else None,queue_size=1)
    rospy.Subscriber('/runtime',Float32,lambda m:reply('planner_runtime',seconds=m.data),queue_size=1)
    def transform(when,frame,xyz,q):
        t=TransformStamped();t.header.stamp=when;t.header.frame_id='map';t.child_frame_id=frame
        for k,v in zip('xyz',xyz):setattr(t.transform.translation,k,float(v))
        for k,v in zip('xyzw',q):setattr(t.transform.rotation,k,float(v))
        tf.sendTransform(t)
    def cloud(pub,when,frame,xyz,tags):
        packed=np.zeros((len(xyz),4),dtype='<f4');packed[:,:3]=xyz;packed[:,3]=tags
        m=PointCloud2();m.header.stamp=when;m.header.frame_id=frame;m.width=len(xyz);m.height=1
        m.fields=[PointField(name=k,offset=i*4,datatype=7,count=1) for i,k in enumerate(('x','y','z','intensity'))]
        m.point_step=16;m.row_step=16*len(xyz);m.is_dense=True;m.data=packed.tobytes();pub.publish(m)
    while not rospy.is_shutdown():
        h,raw=receive(sock);stamp=rospy.Time(h['stamp']//1000000000,h['stamp']%1000000000)
        if h['kind']=='clock':clock.publish(Clock(clock=stamp))
        elif h['kind']=='base':
            m=Odometry();m.header.stamp=stamp;m.header.frame_id='map';m.child_frame_id='vehicle'
            for k,v in zip('xyz',h['pose'][:3]):setattr(m.pose.pose.position,k,v)
            for k,v in zip('xyzw',h['pose'][3:]):setattr(m.pose.pose.orientation,k,v)
            for k,v in zip('xyz',h['linear']):setattr(m.twist.twist.linear,k,v)
            for k,v in zip('xyz',h['angular']):setattr(m.twist.twist.angular,k,v)
            odom_pub.publish(m);position=list(h['pose'][:3]);transform(stamp,'vehicle',h['pose'][:3],h['pose'][3:])
        elif h['kind']=='scan':
            world=np.frombuffer(raw,dtype='<f4').reshape(-1,3);sensor=np.asarray(h['pose'][:3])
            rotation=quaternion_matrix(h['pose'][3:])[:3,:3]
            body=rotation@quaternion_matrix(quaternion_from_euler(0,-np.pi/4,0))[:3,:3]
            yaw=np.arctan2(body[1,0],body[0,0]);q=quaternion_from_euler(0,0,yaw)
            leveled=quaternion_matrix(q)[:3,:3]
            tags=np.zeros(len(world),dtype='<f4');tags[h['hit_count']:]=-1
            transform(stamp,'livox_link',sensor,h['pose'][3:]);transform(stamp,'sensor',sensor,q)
            cloud(physical,stamp,'livox_link',(world-sensor)@rotation,tags)
            cloud(hits_pub,stamp,'livox_link',(world[:h['hit_count']]-sensor)@rotation,tags[:h['hit_count']])
            cloud(projected,stamp,'sensor',(world-sensor)@leveled,tags)
            count+=1
            if count%100==0:
                parameters={name:rospy.get_param(name,{}) for name in ('/move_base','/octomap_server')}
                if parameters!=last_parameters:
                    reply('native_runtime_parameters',parameters=parameters)
                    last_parameters=parameters
                costmaps=parameters['/move_base']
                problems=[]
                native_resolution=parameters['/octomap_server'].get('resolution',0.)
                if abs(native_resolution-.1)>1e-6:
                    problems.append(dict(map='octomap',resolution=native_resolution,
                        reason='native_frontier_filters_require_original_resolution'))
                for name in ('global_costmap','local_costmap'):
                    p=costmaps.get(name,{})
                    radius=p.get('robot_radius',0.)
                    inflation=p.get('inflation_layer',{}).get('inflation_radius',0.)
                    if abs(p.get('resolution',0.)-.1)>1e-6:
                        problems.append(dict(map=name,resolution=p.get('resolution'),
                            reason='native_map_resolution_mismatch'))
                    if radius<.4-1e-8 or inflation<radius+p.get('footprint_padding',.01)-1e-8:
                        problems.append(dict(map=name,robot_radius=radius,inflation_radius=inflation))
                if problems:reply('invalid_physical_configuration',problems=problems)
            if count%50==0:reply('transport',scans=count,hit_count=h['hit_count'],free_prefix_count=h['free_prefix_count'])


if __name__=='__main__':main()
