"""Gate inputs until stand-up; never generate or publish velocity commands.

The Bspline type conversion is solely for the existing stand/RL sequencer.
No arrival result, terrain constraint, smoothing or SCAN recovery is invented.
"""
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool, String, Empty
from ego_planner.msg import Bspline as EgoBspline
from scan_planner.msg import Bspline as StartupBspline


class NativeInputs(Node):
    def __init__(self):
        super().__init__('ego_native_inputs')
        p = lambda name, value: self.declare_parameter(name, value).value
        self.frame = p('frame_id', 'map')
        self.require_ready = p('require_ready', True)
        self.use_goal_z = p('goal_use_message_z', False)
        self.odom_timeout = float(p('odom_timeout', .5))
        if not math.isfinite(self.odom_timeout) or self.odom_timeout <= 0:
            raise ValueError('odom_timeout must be finite and positive')
        self.ready = not self.require_ready
        self.stop_stamp = None
        self.odom = None
        self.odom_at = None
        self.pending = None
        self.forwarded = 0
        self.latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # The native planner requests a retained reference. A volatile writer
        # cannot match it, so standalone/baseline paths would never be received.
        self.path_pub = self.create_publisher(Path, '/ego/native_reference_path', self.latched)
        self.startup_pub = self.create_publisher(StartupBspline, '/ego/startup/bspline', 10)
        self.plan_pub = self.create_publisher(Bool, '/ego/startup/plan_ready', self.latched)
        self.task_pub = self.create_publisher(Bool, '/ego/startup/task_active', self.latched)
        self.status_pub = self.create_publisher(String, '/ego/native_status', self.latched)
        self.create_subscription(Path, p('reference_topic', '/ego/reference_path'), self.on_path, 10)
        self.create_subscription(Empty,'/ego/standalone_stop',self.on_stop,10)
        self.create_subscription(PoseStamped, p('goal_topic', '/goal_pose'), self.on_goal, 10)
        self.create_subscription(Odometry, p('odom_topic', '/slam/global_odometry_base'),
                                 self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Bool, '/go2/demo_ready', self.on_ready, self.latched)
        self.create_subscription(EgoBspline, '/ego/planning/bspline', self.on_spline, 10)
        self.create_timer(.1, self.tick)
        self.plan_pub.publish(Bool(data=False))
        self.task_pub.publish(Bool(data=False))
        self.report('waiting_for_reference')

    def report(self, state, **details):
        self.status_pub.publish(String(data=json.dumps(dict(
            state=state, backend='ego_native_adapted', forwarded=self.forwarded,
            arrival_feedback_available=False, **details))))

    def on_ready(self, msg):
        self.ready = bool(msg.data) or not self.require_ready

    def on_odom(self, msg):
        xyz = msg.pose.pose.position
        if msg.header.frame_id != self.frame or not all(map(math.isfinite, (xyz.x, xyz.y, xyz.z))):
            return
        self.odom, self.odom_at = msg, self.get_clock().now().nanoseconds

    def on_path(self, msg):
        stamp=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
        if self.stop_stamp is not None and stamp<=self.stop_stamp:
            self.report('reference_rejected',reason='pre_stop_reference')
            return
        if not msg.poses or msg.header.frame_id != self.frame:
            self.report('reference_rejected', reason='empty_or_wrong_frame')
            return
        for pose in msg.poses:
            v = pose.pose.position
            if (pose.header.frame_id and pose.header.frame_id != self.frame) or not all(
                    map(math.isfinite, (v.x, v.y, v.z))):
                self.report('reference_rejected', reason='invalid_point_or_frame')
                return
        self.pending = msg
        self.report('reference_queued', points=len(msg.poses))

    def on_stop(self, _):
        self.stop_stamp=self.get_clock().now().nanoseconds
        self.pending=None
        self.report('standalone_stopped')

    def on_goal(self, msg):
        # A manual point is a native local-navigation test, not a PCT route.
        if msg.header.frame_id != self.frame:
            self.report('reference_rejected', reason='goal_wrong_frame')
            return
        if not self.fresh_odom():
            self.report('reference_rejected', reason='goal_requires_fresh_odometry')
            return
        target = PoseStamped()
        target.header = msg.header
        target.pose.position.x = msg.pose.position.x
        target.pose.position.y = msg.pose.position.y
        target.pose.position.z = (msg.pose.position.z if self.use_goal_z else
                                  self.odom.pose.pose.position.z)
        target.pose.orientation.w = 1.
        route = Path()
        route.header = msg.header
        route.poses = [target]
        self.on_path(route)

    def fresh_odom(self):
        return self.odom_at is not None and 0 <= (
            self.get_clock().now().nanoseconds - self.odom_at) * 1e-9 <= self.odom_timeout

    def command_owner_ready(self):
        owners = self.get_publishers_info_by_topic('/cmd_vel')
        if len(owners) > 1 or any(o.node_name != 'traj_server' for o in owners):
            raise RuntimeError('EGO native entry requires traj_server as sole /cmd_vel publisher; '
                               'stop the other navigation launch first')
        return len(owners) == 1

    def tick(self):
        sole_owner = self.command_owner_ready()
        if self.pending is None:
            return
        if not self.ready or not self.fresh_odom() or not sole_owner:
            return
        if not self.path_pub.get_subscription_count():
            return
        msg, self.pending = self.pending, None
        self.forwarded += 1
        self.task_pub.publish(Bool(data=True))
        self.path_pub.publish(msg)
        self.report('reference_forwarded', points=len(msg.poses))

    def on_spline(self, msg):
        if not self.forwarded:
            return
        out = StartupBspline()
        for field in ('order', 'traj_id', 'start_time', 'knots', 'pos_pts', 'yaw_pts', 'yaw_dt'):
            setattr(out, field, getattr(msg, field))
        self.startup_pub.publish(out)
        pts = msg.pos_pts
        moving = bool(pts) and any(math.dist(
            (pts[0].x, pts[0].y, pts[0].z), (p.x, p.y, p.z)) > .05 for p in pts)
        if moving:
            self.plan_pub.publish(Bool(data=True))
        self.report('native_spline_received', traj_id=msg.traj_id)


def main():
    rclpy.init()
    node = None
    try:
        node = NativeInputs()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
