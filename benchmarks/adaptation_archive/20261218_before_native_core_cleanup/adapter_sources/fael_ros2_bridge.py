#!/usr/bin/env python3
"""Transport native FAEL references into the existing continuous EGO input.

This is an integration trial adapter, not an alternative exploration planner.
It does not select targets, smooth routes, replan globally or rotate the robot.
"""
import argparse
from collections import OrderedDict, deque
import json
import math
from pathlib import Path as FilePath
import queue
import socket
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, String,Empty
from std_srvs.srv import Trigger
from wire import send, receive
from sensor_evidence import free_prefix_sentinels
from frame_evidence import FrameEvidence


def stamp(m):
    return m.sec * 1000000000 + m.nanosec


def pose_values(p):
    return [getattr(p.position, k) for k in 'xyz'] + [getattr(p.orientation, k) for k in 'xyzw']


class Bridge(Node):
    def __init__(self, output, method='FAEL'):
        super().__init__(method.lower()+'_benchmark_bridge')
        self.method=method
        self.log = FilePath(output).open('w', buffering=1)
        deadline = time.monotonic()+45
        while True:
            try:
                self.sock = socket.create_connection(('127.0.0.1', 11379), timeout=2)
                break
            except ConnectionRefusedError:
                if time.monotonic() >= deadline:
                    raise
                time.sleep(.5)
        self.sock.settimeout(None)
        self.incoming = queue.Queue()
        self.ready = False
        self.clouds={'hit':OrderedDict(),'free':OrderedDict()}
        self.origins={'hit':OrderedDict(),'free':OrderedDict()}
        self.frames=FrameEvidence()
        self.pose = None
        self.finished = None
        self.stopped_since=None;self.settlement_requested=False
        self.stop_pending = False
        self.paths = 0
        self.last_suffix = None
        self.duplicate_references = 0
        self.sent_scans = 0
        self.pair_evictions = 0
        self.unpaired_clouds=0;self.unused_sensor_poses=0
        self.last_cmd = Twist()
        self.last_cmd_wall=None
        self.rx = threading.Thread(target=self.read, daemon=True)
        self.rx.start()
        self.path_pub = self.create_publisher(Path, '/ego/reference_path', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.stop_pub = self.create_publisher(Empty,'/ego/standalone_stop',10)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state = self.create_publisher(String, '/exploration/status', retained)
        self.finish_client=self.create_client(Trigger,'/exploration/benchmark/finish')
        self.create_subscription(Bool, '/go2/demo_ready', self.on_ready, retained)
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/slam/global_odometry_base', self.on_base, qos_profile_sensor_data)
        sensor_qos=QoSProfile(depth=128,reliability=qos_profile_sensor_data.reliability)
        for kind,cloud,origin in (
                ('hit','/slam/global_cloud_registered','/slam/odometry_lidar'),
                ('free','/slam/global_free_rays','/slam/free_ray_origin')):
            self.create_subscription(Odometry,origin,
                lambda m,k=kind:self.on_origin(m,k),sensor_qos)
            self.create_subscription(PointCloud2,cloud,
                lambda m,k=kind:self.on_cloud(m,k),sensor_qos)
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        self.create_timer(.02, self.tick)
        self.event('bridge_started', native_logic_unmodified=False,
            adaptation='physical_lidar_visibility_and_native_completion_wiring',result_scope='integration_trial')

    def event(self, kind, **items):
        record=dict(kind=kind, wall=time.time(),sim=self.get_clock().now().nanoseconds*1e-9, **items)
        self.log.write(json.dumps(record, allow_nan=False)+'\n')
        if kind=='native_runtime_parameters':
            # Capture values AFTER native plugins have migrated/reconfigured
            # parameters; launch XML alone did not catch HPHS's 0.3m override.
            destination=FilePath(self.log.name).parent/'native_runtime_parameters.json'
            temporary=destination.with_suffix('.tmp')
            temporary.write_text(json.dumps(record,indent=2,allow_nan=False)+'\n')
            temporary.replace(destination)

    def read(self):
        try:
            while True:
                h, _ = receive(self.sock)
                self.incoming.put(h)
        except (EOFError, OSError, ValueError) as e:
            self.incoming.put(dict(kind='transport_error', error=str(e)))

    def transmit(self, kind, when, payload=b'', **items):
        send(self.sock, dict(kind=kind, stamp=when, sent_wall=time.time(), **items), payload)

    def on_ready(self, m):
        self.ready = m.data

    def on_command(self,m):
        self.last_cmd=m
        self.last_cmd_wall=time.monotonic()

    def on_clock(self, m):
        self.transmit('clock', stamp(m.clock))

    def on_base(self, m):
        self.pose = m
        self.transmit('base', stamp(m.header.stamp), pose=pose_values(m.pose.pose),
            linear=[getattr(m.twist.twist.linear, k) for k in 'xyz'],
            angular=[getattr(m.twist.twist.angular, k) for k in 'xyz'])

    def on_origin(self, m,kind):
        self.origins[kind][stamp(m.header.stamp)] = m
        self.pair(kind)

    def on_cloud(self, m,kind):
        self.clouds[kind][stamp(m.header.stamp)] = m
        self.pair(kind)

    def pair(self,kind):
        clouds,origins=self.clouds[kind],self.origins[kind]
        for when in list(clouds):
            if when not in origins:
                continue
            cloud,origin=clouds.pop(when),origins.pop(when)
            if cloud.header.frame_id!='map' or origin.header.frame_id!='map':
                raise ValueError('sensor transport frame differs from frozen protocol')
            if not self.ready:
                continue
            values = point_cloud2.read_points(cloud, field_names=('x', 'y', 'z'), skip_nans=True)
            xyz = np.column_stack([values[k] for k in ('x', 'y', 'z')]).astype('<f4')
            if not np.isfinite(xyz).all():
                raise ValueError('non-finite registered cloud')
            pose=pose_values(origin.pose.pose)
            self.frames.put(kind,when,xyz,pose,time.monotonic())
        for index,values in enumerate((clouds,origins)):
            while len(values) > 128:
                values.popitem(last=False)
                self.pair_evictions += 1
                if index==0:self.unpaired_clouds+=1
                else:self.unused_sensor_poses+=1

    def flush_sensor(self):
        for when,frame in self.frames.drain(time.monotonic()):
            pose=frame['pose'];hits=frame.get('hit',np.empty((0,3),dtype='<f4'))
            # Free-only streams already contain only real finite far returns.
            # Range sentinels prevent native quantization from making a hit;
            # they are never sent to terrain analysis or the public evaluator.
            far=frame.get('free',np.empty((0,3),dtype='<f4'))
            sentinels=np.asarray(free_prefix_sentinels(far-pose[:3])+pose[:3],dtype='<f4')
            combined=np.concatenate((hits,sentinels))
            self.transmit('scan',when,combined.tobytes(),pose=pose,
                hit_count=len(hits),free_prefix_count=len(sentinels),
                pair_queue_delay_ms=(time.monotonic()-frame['admitted'])*1000,
                sensor_age_sim_ms=(self.get_clock().now().nanoseconds-when)*1e-6)
            self.sent_scans+=1

    def emit_path(self, points):
        if not points or not self.ready:
            return
        # FAEL repeats its current-position -> same guidance path at 20 Hz.
        # Reinitializing EGO's global timing for each identical suffix prevents
        # acceleration. Keep new targets and every changed interior XY vertex.
        suffix = tuple((round(p[0], 6), round(p[1], 6)) for p in points[1:])
        if len(points) > 1 and suffix == self.last_suffix:
            self.duplicate_references += 1
            return
        self.last_suffix = suffix if len(points) > 1 else None
        msg = Path()
        msg.header.frame_id, msg.header.stamp = 'map', self.get_clock().now().to_msg()
        for xyz in points:
            if len(xyz) != 3 or not all(map(math.isfinite, xyz)):
                raise ValueError('invalid native FAEL reference')
            p = PoseStamped()
            p.header = msg.header
            p.pose.position.x, p.pose.position.y = xyz[:2]
            # Native FAEL local_path is planar at current body height; its last
            # end_pose leaves z at the ROS default 0. Do not command a dive to G.
            p.pose.position.z = self.pose.pose.pose.position.z if self.pose else xyz[2]
            p.pose.orientation.w = 1.
            msg.poses.append(p)
        self.path_pub.publish(msg)
        self.paths += 1
        if self.paths % 50 == 1:
            self.event('reference_forwarded', paths=self.paths, points=len(points), goal=points[-1])

    def emit_goal(self,point):
        if not self.ready:return
        if len(point)!=3 or not all(map(math.isfinite,point)):raise ValueError('invalid native waypoint')
        key=('waypoint',tuple(round(v,6) for v in point[:2]))
        if self.last_suffix==key:return
        self.last_suffix=key
        goal=PoseStamped();goal.header.frame_id='map';goal.header.stamp=self.get_clock().now().to_msg()
        goal.pose.position.x,goal.pose.position.y,goal.pose.position.z=point;goal.pose.orientation.w=1.
        self.goal_pub.publish(goal)
        self.event('native_waypoint_only_forwarded',goal=point,native_global_route_available=False)

    def tick(self):
        self.flush_sensor()
        while not self.incoming.empty():
            h = self.incoming.get_nowait()
            if h['kind'] == 'path' and self.finished is None:
                self.emit_path(h['points'])
            elif h['kind']=='waypoint' and self.finished is None:
                self.emit_goal(h['point'])
            elif h['kind'] in ('finished', 'stop'):
                if h['kind'] == 'finished':
                    self.finished = self.get_clock().now().nanoseconds*1e-9
                # Stop through the sole EGO command owner, never a second cmd_vel publisher.
                self.stop_pub.publish(Empty())
                self.event(h['kind'], native=True)
            else:
                self.event(h['kind'], packet=h, sent_scans=self.sent_scans,
                           pair_evictions=self.pair_evictions,
                           unpaired_clouds=self.unpaired_clouds,
                           unused_sensor_poses=self.unused_sensor_poses,
                           late_evidence=self.frames.late,
                           reverse_latency_ms=(time.time()-h.get('sent_wall', time.time()))*1000)
                if h['kind'] in ('transport_error','invalid_physical_configuration'):
                    self.stop_pub.publish(Empty())
                    raise RuntimeError(h.get('error',str(h.get('problems'))))
        if self.finished is not None:
            now=self.get_clock().now().nanoseconds*1e-9
            stopped=False
            if self.pose:
                v=self.pose.twist.twist
                fresh=0<=now-stamp(self.pose.header.stamp)*1e-9<.5
                stopped=(fresh and self.last_cmd_wall is not None and
                    time.monotonic()-self.last_cmd_wall<.5 and
                    all(getattr(v,k)==0. for v in (self.last_cmd.linear,self.last_cmd.angular) for k in 'xyz') and
                    math.sqrt(v.linear.x**2+v.linear.y**2+v.linear.z**2)<=.05 and
                    math.sqrt(v.angular.x**2+v.angular.y**2+v.angular.z**2)<=.1)
            if stopped:
                if self.stopped_since is None:self.stopped_since=now
            else:self.stopped_since=None
            self.state.publish(String(data=json.dumps(dict(state='baseline_exploration_finished',
                baseline=self.method, native_exploration_finished=True,
                stopped=stopped, task_active=False))))
            if (not self.settlement_requested and self.stopped_since is not None and
                    now-self.stopped_since>=2. and self.finish_client.service_is_ready()):
                self.event('native_complete_independently_stopped',native_finish_sim=self.finished,
                    stop_dwell_sim_seconds=now-self.stopped_since,
                    unpaired_clouds=self.unpaired_clouds,late_evidence=self.frames.late)
                self.settlement_requested=True
                self.finish_client.call_async(Trigger.Request())
        elif self.ready:
            self.state.publish(String(data=json.dumps(dict(state='baseline_exploring', baseline=self.method,
                task_active=True, paused=False))))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    args, ros = parser.parse_known_args()
    rclpy.init(args=ros)
    node = Bridge(args.output)
    try:
        rclpy.spin(node)
    finally:
        node.sock.close()
        node.log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
