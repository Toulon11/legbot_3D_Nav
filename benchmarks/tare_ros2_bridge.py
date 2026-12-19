#!/usr/bin/env python3
"""Forward native TARE waypoints; native exploration end starts its return."""
import argparse
import json
import math
import os
from pathlib import Path as FilePath
import time
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Empty,String
from std_srvs.srv import Trigger
from fael_ros2_bridge import Bridge,stamp


class TareBridge(Bridge):
    def __init__(self,output):
        self.returning=False
        protocol=json.loads(FilePath(os.environ['LEGBOT_BENCHMARK_PROTOCOL']).read_text())
        self.stationary_diagnostic=protocol.get('stationary_sensor_diagnostic',False)
        super().__init__(output,method='TARE')
        if self.stationary_diagnostic:
            self.event('stationary_sensor_diagnostic',native_waypoints_recorded_but_not_executed=True)

    def on_base(self,message):
        # Native TARE freezes home at its first odometry. Startup crouching is
        # outside the exploration phase and must not define its home height.
        if self.ready:super().on_base(message)

    def emit_path(self,points):
        if not self.ready or self.pose is None:return
        if len(points)!=2 or not all(math.isfinite(v) for p in points for v in p):
            raise ValueError('Invalid native TARE waypoint')
        if self.stationary_diagnostic:
            self.event('stationary_native_waypoint',points=points)
            return
        # Keep the upstream waypoint, including height. This overlay selects
        # native finite lookahead mode; no visualization tour is substituted.
        suffix=tuple(round(v,6) for v in points[-1])
        if suffix==self.last_suffix:
            self.duplicate_references+=1;return
        self.last_suffix=suffix
        msg=Path();msg.header.frame_id='map';msg.header.stamp=self.get_clock().now().to_msg()
        start=self.pose.pose.pose.position
        for xyz in ([start.x,start.y,start.z],points[-1]):
            p=PoseStamped();p.header=msg.header
            p.pose.position.x,p.pose.position.y,p.pose.position.z=xyz;p.pose.orientation.w=1.
            msg.poses.append(p)
        self.path_pub.publish(msg);self.paths+=1
        if self.paths%25==1:self.event('reference_forwarded',paths=self.paths,goal=points[-1])

    def tick(self):
        self.flush_sensor()
        while not self.incoming.empty():
            h=self.incoming.get_nowait();kind=h['kind']
            if kind=='path' and self.finished is None:self.emit_path(h['points'])
            elif kind=='begin_return':
                if not self.returning:self.event('native_begin_return')
                self.returning=True
            elif kind=='finished':
                if self.finished is None:
                    self.finished=self.get_clock().now().nanoseconds*1e-9
                    pose=self.pose.pose.pose.position if self.pose else None
                    self.event('native_return_stopped',position=None if pose is None else [pose.x,pose.y,pose.z])
                    self.stop_pub.publish(Empty())
            else:
                self.event(kind,packet=h,sent_scans=self.sent_scans,unpaired_clouds=self.unpaired_clouds,
                    late_evidence=self.frames.late)
                if kind in ('transport_error','invalid_native_perception'):
                    self.stop_pub.publish(Empty())
                    raise RuntimeError(h.get('error',str(h)))
        now=self.get_clock().now().nanoseconds*1e-9
        stopped=False
        if self.finished is not None and self.pose:
            v=self.pose.twist.twist
            stopped=(0<=now-stamp(self.pose.header.stamp)*1e-9<.5 and
                self.last_cmd_wall is not None and time.monotonic()-self.last_cmd_wall<.5 and
                all(getattr(v,k)==0. for v in (self.last_cmd.linear,self.last_cmd.angular) for k in 'xyz') and
                math.sqrt(sum(getattr(v.linear,k)**2 for k in 'xyz'))<=.05 and
                math.sqrt(sum(getattr(v.angular,k)**2 for k in 'xyz'))<=.1)
            if stopped:
                if self.stopped_since is None:self.stopped_since=now
            else:self.stopped_since=None
        if self.ready:
            self.state.publish(String(data=json.dumps(dict(
                state='baseline_exploration_finished' if self.returning else 'baseline_exploring',
                baseline='TARE',native_exploration_finished=self.returning,
                mission={'returning':self.returning},task_active=self.finished is None,stopped=stopped))))
        if (not self.settlement_requested and self.stopped_since is not None and
                now-self.stopped_since>=2 and self.finish_client.service_is_ready()):
            pose=self.pose.pose.pose.position if self.pose else None
            self.event('native_complete_independently_stopped',native_finish_sim=self.finished,
                position=None if pose is None else [pose.x,pose.y,pose.z],
                note='transport stop gate; recorder separately verifies fixed spawn, executor acknowledgement and dwell')
            self.settlement_requested=True;self.finish_client.call_async(Trigger.Request())


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);args,ros=p.parse_known_args()
    rclpy.init(args=ros);node=TareBridge(args.output)
    try:rclpy.spin(node)
    finally:
        node.sock.close();node.log.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
