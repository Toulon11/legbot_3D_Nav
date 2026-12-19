"""Actual ROS input queue: late pre-stop references cannot restart a baseline."""
import os
import time
os.environ['ROS_DOMAIN_ID']='220'
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import PoseStamped,Twist
from nav_msgs.msg import Odometry,Path
from std_msgs.msg import Empty
from legbot_ego_bringup.inputs import NativeInputs


def main():
    rclpy.init(args=['--ros-args','-p','require_ready:=false'])
    gate=NativeInputs();fixture=Node('traj_server')
    executor=SingleThreadedExecutor();executor.add_node(gate);executor.add_node(fixture)
    # An isolated ROS domain; the publisher only supplies ownership metadata.
    command_owner=fixture.create_publisher(Twist,'/cmd_vel',10)
    odom=fixture.create_publisher(Odometry,'/slam/global_odometry_base',10)
    refs=fixture.create_publisher(Path,'/ego/reference_path',10)
    stops=fixture.create_publisher(Empty,'/ego/standalone_stop',10)
    received=[]
    fixture.create_subscription(Path,'/ego/native_reference_path',received.append,
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    pose=Odometry();pose.header.frame_id='map';pose.pose.pose.orientation.w=1.
    def spin(seconds):
        until=time.monotonic()+seconds
        while time.monotonic()<until:
            pose.header.stamp=fixture.get_clock().now().to_msg();odom.publish(pose)
            executor.spin_once(timeout_sec=.01)
    try:
        spin(.6)
        path=Path();path.header.frame_id='map';path.header.stamp=fixture.get_clock().now().to_msg()
        point=PoseStamped();point.header=path.header;point.pose.position.x=2.;point.pose.orientation.w=1.
        path.poses=[point];refs.publish(path);spin(.4)
        assert len(received)==1,'initial standalone reference not forwarded'
        stops.publish(Empty());spin(.2)
        refs.publish(path);spin(.4)
        assert len(received)==1,'input gate forwarded a late pre-stop reference'
        path.header.stamp=fixture.get_clock().now().to_msg();refs.publish(path);spin(.4)
        assert len(received)==2,'fresh post-stop reference did not resume'
        print('PASS: real ROS input gate rejects late pre-stop path, accepts fresh path')
    finally:
        executor.remove_node(gate);executor.remove_node(fixture)
        gate.destroy_node();fixture.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
