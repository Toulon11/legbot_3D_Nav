#!/usr/bin/python3
"""Integration consumer trusts one matching SCAN result, never rechecks arrival."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

os.environ['ROS_DOMAIN_ID']=str(150+os.getpid()%35)
os.environ['ROS_LOG_DIR']=tempfile.mkdtemp(prefix='scan_native_completion_')
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point,PoseStamped,Twist
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile,DurabilityPolicy
from scan_planner.msg import Bspline,GoalRequest
from std_msgs.msg import Bool,String


def main():
    adapter,planner,mode=sys.argv[1:4]
    root=Path(__file__).resolve().parents[2]
    config=root/'legbot_bringup/config/scan.yaml'
    rclpy.init();node=rclpy.create_node('native_semantics_test')
    odom_pub=node.create_publisher(Odometry,'/native_test/odom',20)
    goals=node.create_publisher(GoalRequest,'/scan/navigation_admitted' if mode=='planner' else '/scan/goal_request',10)
    requests=node.create_publisher(GoalRequest,'/scan/waypoint_request',10)
    splines=node.create_publisher(Bspline,'/scan/planning/bspline',10)
    completed=node.create_publisher(PoseStamped,'/scan/goal_completed',10)
    commands=[];results=[];failures=[];forwarded=[];states=[];trajectories=[]
    node.create_subscription(Twist,'/cmd_vel',commands.append,100)
    node.create_subscription(PoseStamped,'/scan/goal_completed',results.append,10)
    node.create_subscription(String,'/scan/goal_plan_failed',lambda m:failures.append(m.data),10)
    node.create_subscription(GoalRequest,'/scan/goal_request',forwarded.append,10)
    node.create_subscription(Bspline,'/scan/planning/bspline',trajectories.append,100)
    node.create_subscription(Bool,'/scan/mission_complete',lambda m:states.append(m.data),
        QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    processes=[];logs=[];position=0.
    def start(command):
        log=tempfile.TemporaryFile(mode='w+');logs.append(log)
        processes.append(subprocess.Popen(command,stdout=log,stderr=log,start_new_session=True))
    def pump(seconds):
        until=time.monotonic()+seconds
        while time.monotonic()<until:
            assert all(p.poll() is None for p in processes),'test node exited'
            m=Odometry();m.header.frame_id='map';m.child_frame_id='base'
            m.header.stamp=node.get_clock().now().to_msg();m.pose.pose.position=Point(x=position,z=.32)
            m.pose.pose.orientation.w=1.;m.twist.twist.angular.z=.6
            odom_pub.publish(m);rclpy.spin_once(node,timeout_sec=.005)
    def wait(condition,timeout=8.):
        until=time.monotonic()+timeout
        while not condition() and time.monotonic()<until:pump(.02)
        assert condition(),f'timeout in {mode}: failures={failures}'
    def request(x):
        g=GoalRequest();g.target.header.frame_id='map';g.target.header.stamp=node.get_clock().now().to_msg()
        g.target.pose.position=Point(x=float(x),z=.32);g.target.pose.orientation.w=1.
        g.goal_id=41;g.attempt_id=8;g.has_xy_tolerance=True;g.xy_tolerance=.05
        return g
    def stamp(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
    try:
        state=Path(os.environ['ROS_LOG_DIR'])/'mission.json'
        start([sys.executable,str(root/'legbot_bringup/scripts/scan_waypoint_mission'),
            '--mode','direct','--input-topic','/native_test/input','--odom-topic','/native_test/odom',
            '--frame-id','map','--output',str(state),'--reach-xy','0.01','--reach-z','0.01',
            '--dwell-seconds','99','--max-reach-speed','0.001'])
        wait(lambda:requests.get_subscription_count()>0 and completed.get_subscription_count()>1)
        pump(.2);g=request(2.);requests.publish(g);wait(lambda:bool(forwarded))
        current=forwarded[-1];m=PoseStamped();m.header=current.target.header;m.pose.position=Point(x=-20.,z=3.)
        old=PoseStamped();old.header.frame_id='map';old.header.stamp.sec=m.header.stamp.sec-1
        completed.publish(old);pump(.2);assert not any(states)
        started=time.monotonic();completed.publish(m);wait(lambda:any(states),1.)
        assert time.monotonic()-started<1.,'retired dwell gate still applied'
        assert json.loads(state.read_text())['state']=='direct_goal_complete'
        print('PASS coordinator trusts matching native completion despite distant pose, strict legacy tolerances and long legacy dwell')
    except Exception:
        for log in logs:log.seek(0);print(log.read()[-6000:])
        raise
    finally:
        for process in processes:
            if process.poll() is None:os.killpg(process.pid,signal.SIGINT)
        for process in processes:
            try:process.wait(timeout=3)
            except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
