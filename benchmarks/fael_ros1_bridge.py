#!/usr/bin/env python3
"""FAEL's original nodes and path executor; only ROS transport is adapted.

The point cloud for UFOMap is transformed back to the actual sensor frame.
Terrain analysis receives the original registered returns. No PCT map, goal,
stair scheduler, hidden geometry or fabricated free returns are supplied.
"""
import json
import math
import socket
import threading
import time
import subprocess
import sys

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry, Path
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Float64, Bool
from tf.transformations import quaternion_matrix, quaternion_from_euler
from wire import send, receive
from native_warmup import Warmup, terrain_map_header
from traversability_analysis.msg import TerrainMap


def main():
    rospy.init_node('baseline_transport', disable_signals=False)
    server = socket.socket()
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(('127.0.0.1', 11379))
    server.listen(1)
    sock, _ = server.accept()
    lock = threading.Lock()

    def reply(kind, **items):
        with lock:
            send(sock, dict(kind=kind, sent_wall=time.time(), **items))

    pubs = {name: rospy.Publisher(topic, typ, queue_size=32) for name, topic, typ in (
        ('clock', '/clock', Clock), ('base', '/base_link/odometry', Odometry),
        ('sensor', '/sensor_to_world/odometry', Odometry),
        ('local', '/jackal/velodyne/velodyne_points', PointCloud2),
        ('world', '/registered_point_cloud', PointCloud2))}
    tf = tf2_ros.TransformBroadcaster()
    static = tf2_ros.StaticTransformBroadcaster()
    protocol=json.load(open(sys.argv[1]))
    init_seconds=protocol.get('fael_init_motion_wait_seconds',2.)
    if not isinstance(init_seconds,(int,float)) or not math.isfinite(init_seconds) or init_seconds<2.:
        raise ValueError('Invalid FAEL native init motion wait')
    profile=protocol['sensor_profile']
    transform = TransformStamped()
    transform.header.frame_id, transform.child_frame_id = 'base_link', 'livox_link'
    for k, v in zip('xyz', profile['mount_xyz']):
        setattr(transform.transform.translation, k, v)
    for k, v in zip('xyzw', quaternion_from_euler(*profile['mount_rpy'])):
        setattr(transform.transform.rotation, k, v)
    # Native UFOMap's robot_height/robot_bottom bounds start at its configured
    # robot frame. Our physical base_link is the body center, so expose a
    # separate fixed ground-reference frame, without altering true cloud poses.
    ground=TransformStamped();ground.header.frame_id='base_link'
    ground.child_frame_id='benchmark_ground_reference'
    ground.transform.translation.z=-protocol['robot_reference_height']
    ground.transform.rotation.w=1.
    static.sendTransform([transform,ground])

    def path(message):
        reply('path', points=[[p.pose.position.x, p.pose.position.y, p.pose.position.z]
                              for p in message.poses], stamp=message.header.stamp.to_nsec())

    rospy.Subscriber('/path_execution_node/local_path', Path, path, queue_size=1)
    rospy.Subscriber('/explorer_node/explorer_finish', Float64,
                     lambda m: reply('finished', native_finish_wall=m.data), queue_size=2)
    rospy.Subscriber('/path_execution_node/stop_move', Bool,
                     lambda m: reply('stop') if m.data else None, queue_size=2)
    count = 0
    last_parameters=None
    gate=Warmup.from_protocol(sys.argv[1]);terrain_seen=None
    def terrain_input(message):
        nonlocal terrain_seen
        connection=message._connection_header
        if (connection.get('type'),connection.get('md5sum'))!=(TerrainMap._type,TerrainMap._md5sum):
            return
        header=terrain_map_header(message._buff)
        if header is not None:
            terrain_seen=(time.monotonic(),*header)
    # This observer only needs the stamp and size. Fully decoding 22,500
    # nested TerrainGrid messages per frame competes with scan/clock forwarding.
    terrain_sub=rospy.Subscriber('/traversability_analysis_node/terrain_map',rospy.AnyMsg,
                                 terrain_input,queue_size=1,buff_size=2**22)
    manager = None
    def shutdown_manager():
        if manager and manager.poll() is None:
            manager.terminate()
    rospy.on_shutdown(shutdown_manager)
    while not rospy.is_shutdown():
        h, raw = receive(sock)
        receive_latency_ms=(time.time()-h['sent_wall'])*1000 if h['kind']=='scan' else None
        stamp = rospy.Time(h['stamp'] // 1000000000, h['stamp'] % 1000000000)
        if h['kind'] == 'clock':
            pubs['clock'].publish(Clock(clock=stamp))
        elif h['kind'] in ('base', 'scan'):
            odom = Odometry()
            odom.header.stamp, odom.header.frame_id = stamp, 'map'
            odom.child_frame_id = 'base_link' if h['kind'] == 'base' else 'livox_link'
            for k, v in zip('xyz', h['pose'][:3]):
                setattr(odom.pose.pose.position, k, v)
            for k, v in zip('xyzw', h['pose'][3:]):
                setattr(odom.pose.pose.orientation, k, v)
            if h['kind'] == 'base':
                for k, v in zip('xyz', h['linear']):
                    setattr(odom.twist.twist.linear, k, v)
                for k, v in zip('xyz', h['angular']):
                    setattr(odom.twist.twist.angular, k, v)
                pubs['base'].publish(odom)
                t = TransformStamped()
                t.header, t.child_frame_id = odom.header, 'base_link'
                for k in 'xyz':
                    setattr(t.transform.translation, k, getattr(odom.pose.pose.position, k))
                t.transform.rotation = odom.pose.pose.orientation
                tf.sendTransform(t)
                continue
            world = np.frombuffer(raw, dtype='<f4').reshape(-1, 3)
            rotation = quaternion_matrix(h['pose'][3:])[:3, :3]
            local = np.asarray((world - h['pose'][:3]) @ rotation, dtype='<f4')
            pubs['sensor'].publish(odom)
            # XYZI also serves native FAEL terrain input (no fake intensity data).
            for name, points, frame in (('local', local, 'livox_link'),
                    ('world', world[:h['hit_count']], 'map')):
                msg = PointCloud2()
                msg.header.stamp, msg.header.frame_id = stamp, frame
                msg.height, msg.width = 1, len(points)
                msg.fields = [PointField(name=k, offset=i*4, datatype=7, count=1)
                              for i, k in enumerate(('x', 'y', 'z', 'intensity'))]
                msg.point_step, msg.row_step, msg.is_dense = 16, 16*len(points), True
                packed = np.zeros((len(points), 4), dtype='<f4')
                packed[:, :3] = points
                msg.data = packed.tobytes()
                pubs[name].publish(msg)
            count += 1
            if count%50==0:
                parameters={name:rospy.get_param(name,{}) for name in
                    ('/topo_planner_node','/traversability_analysis_node','/path_execution_node')}
                if parameters!=last_parameters:
                    reply('native_runtime_parameters',parameters=parameters)
                    last_parameters=parameters
            gate.add(stamp.to_sec(),h['hit_count'])
            terrain=terrain_seen
            ready=(terrain is not None and time.monotonic()-terrain[0]<1. and
                   0.<=stamp.to_sec()-terrain[1]<1.)
            if manager is None and gate.ready(ready):
                reply('native_start_admitted',inputs='fresh_native_terrain_and_paired_sensor_pose',
                      terrain_stamp=terrain[1],terrain_cells=terrain[2],
                      init_motion_wait_seconds=init_seconds,**gate.summary())
                manager = subprocess.Popen(['roslaunch','/integration/fael_explorer.launch',
                                            'init_need_time:='+str(init_seconds)])
                terrain_sub.unregister()
            if manager is None and count%50==0:
                reply('native_warmup_waiting',input_ready=ready,**gate.summary())
            if count % 50 == 0:
                reply('transport', scans=count, points=len(world),
                      hit_count=h['hit_count'],free_prefix_count=h['free_prefix_count'],
                      pair_queue_delay_ms=h.get('pair_queue_delay_ms'),
                      sensor_age_sim_ms=h.get('sensor_age_sim_ms'),
                      receive_latency_ms=receive_latency_ms,
                      round_trip_max_error_m=float(np.max(np.abs(
                          local @ rotation.T + h['pose'][:3] - world))) if len(world) else 0.)


if __name__ == '__main__':
    main()
