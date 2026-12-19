"""Real EGO: repeated references inherit measured motion, retain limits."""
import math
import os
import re
import signal
import subprocess
import tempfile
import time
from pathlib import Path as FilePath
os.environ['ROS_DOMAIN_ID']=os.environ.get('LEGBOT_EGO_TEST_DOMAIN','219')
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from nav_msgs.msg import Odometry,Path
from geometry_msgs.msg import PoseStamped,Twist
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header,Empty
from sensor_msgs_py import point_cloud2
from ego_planner.msg import Bspline
from ego_planner.msg import StandaloneState


def main():
    rclpy.init();node=Node('streaming_reference_fixture')
    odom=node.create_publisher(Odometry,'/fixture/odom',10)
    origin=node.create_publisher(Odometry,'/slam/odometry_lidar',10)
    cloud=node.create_publisher(PointCloud2,'/fixture/cloud',10)
    path=node.create_publisher(Path,'/fixture/reference',
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    stop=node.create_publisher(Empty,'/ego/standalone_stop',10)
    commands=[];splines=[];spline_times=[];command_times=[];owner_states=[]
    def on_command(m):
        commands.append(m);command_times.append(time.monotonic())
    def on_spline(m):
        splines.append(m);spline_times.append(time.monotonic())
    node.create_subscription(Twist,'/fixture/cmd',on_command,10)
    node.create_subscription(Bspline,'/fixture/spline',on_spline,10)
    node.create_subscription(StandaloneState,'/ego/standalone_state',owner_states.append,10)
    output=tempfile.TemporaryFile(mode='w+')
    process=subprocess.Popen(['ros2','launch','legbot_ego_bringup','ego.launch.py',
        'task_interface:=false','use_sim_time:=false','frame_id:=map',
        'standalone_preprocess_reference:='+os.environ.get('LEGBOT_TEST_STANDALONE_PREPROCESS','true'),
        'trajectory_speed_timing:=true','max_vel:=1.0','max_acc:=0.5',
        'body_aware_collision:=true','retain_observed_obstacles:=true',
        'odom_topic:=/fixture/odom','cloud_topic:=/fixture/cloud',
        'global_path_topic:=/fixture/reference','bspline_topic:=/fixture/spline',
        'cmd_vel_topic:=/fixture/cmd','map_size_x:=16','map_size_y:=16','map_size_z:=5'],
        stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
    try:
        # Static measured room: a moving synthetic wall would leave retained
        # obstacle ghosts and turn the resume assertion into a collision test.
        rays=[]
        for axis,limits in enumerate(((-3.,7.),(-3.,3.),(0.,3.))):
            other=[i for i in range(3) if i!=axis]
            bounds=((-3.,7.),(-3.,3.),(0.,3.))
            for face in limits:
                for a in range(round(bounds[other[0]][0]*10),round(bounds[other[0]][1]*10)+1,3):
                    for b in range(round(bounds[other[1]][0]*10),round(bounds[other[1]][1]*10)+1,3):
                        xyz=[0.,0.,0.];xyz[axis]=face
                        xyz[other[0]]=a*.1;xyz[other[1]]=b*.1
                        rays.append(xyz)
        began=time.monotonic();last_path=0.;sent=0
        while time.monotonic()-began<8:
            elapsed=time.monotonic()-began
            # Synthetic measured forward motion; no robot or RL is launched.
            position=max(0.,elapsed-3.5)*.3
            message=Odometry();message.header.frame_id='map';message.child_frame_id='base'
            message.header.stamp=node.get_clock().now().to_msg()
            message.pose.pose.position.x=position;message.pose.pose.position.z=.5
            message.pose.pose.orientation.z=math.sin(.25)
            message.pose.pose.orientation.w=math.cos(.25)
            message.twist.twist.linear.x=.3 if elapsed>3.5 else 0.
            odom.publish(message);origin.publish(message)
            header=Header(frame_id='map',stamp=message.header.stamp)
            cloud.publish(point_cloud2.create_cloud_xyz32(header,rays))
            if elapsed>2 and elapsed-last_path>.1:
                reference=Path();reference.header=header
                for x in (position,3.,6.):
                    pose=PoseStamped();pose.header=header
                    pose.pose.position.x=x;pose.pose.position.z=.5;pose.pose.orientation.w=1.
                    reference.poses.append(pose)
                path.publish(reference);last_path=elapsed;sent+=1
            rclpy.spin_once(node,timeout_sec=.025)
        text=os.pread(output.fileno(),8000000,0).decode(errors='replace')
        inherited=[float(v) for v in re.findall(r'streaming=true measured_start_speed=([0-9.]+)',text)]
        assert len(inherited)>=5,text[-5000:]
        assert any(.25<=v<=.35 for v in inherited),inherited
        assert 'executing safe prefix compatible with latest guide' in text,text[-5000:]
        # Repeated fresh references must allow a real acceleration interval;
        # otherwise a positive but perpetually tiny command can still pass.
        assert max(b-a for a,b in zip(spline_times,spline_times[1:]))>.35,spline_times
        assert any(t-began<3.5 and math.hypot(c.linear.x,c.linear.y)>.08
                   for t,c in zip(command_times,commands)),'rest-to-motion ramp kept resetting'
        assert len(splines)>2 and any(math.hypot(c.linear.x,c.linear.y)>.02 for c in commands)
        assert all(math.hypot(c.linear.x,c.linear.y)<=1.0001 for c in commands)
        before=len(splines);stop.publish(Empty())
        until=time.monotonic()+1.5
        message.twist.twist.linear.x=0.
        while time.monotonic()<until:
            message.header.stamp=node.get_clock().now().to_msg();odom.publish(message);origin.publish(message)
            cloud.publish(point_cloud2.create_cloud_xyz32(Header(frame_id='map',stamp=message.header.stamp),rays))
            rclpy.spin_once(node,timeout_sec=.025)
        assert len(splines)>before,'explicit stop failed to replace old trajectory'
        points=splines[-1].pos_pts
        assert points and all(abs(p.x-points[0].x)<1e-9 and abs(p.y-points[0].y)<1e-9 for p in points)
        assert max(abs(commands[-1].linear.x),abs(commands[-1].linear.y),abs(commands[-1].angular.z))<1e-6
        assert owner_states and owner_states[-1].stop_accepted and not owner_states[-1].active_reference
        assert all(getattr(v,k)==0. for v in (owner_states[-1].command.linear,owner_states[-1].command.angular) for k in 'xyz')
        # An old queued/retained reference arriving after stop must not revive
        # motion. A genuinely new, freshly stamped reference below may resume.
        count=len(commands);path.publish(reference)
        until=time.monotonic()+.8
        while time.monotonic()<until:
            message.header.stamp=node.get_clock().now().to_msg();odom.publish(message);origin.publish(message)
            cloud.publish(point_cloud2.create_cloud_xyz32(Header(frame_id='map',stamp=message.header.stamp),rays))
            rclpy.spin_once(node,timeout_sec=.025)
        assert all(max(abs(c.linear.x),abs(c.linear.y),abs(c.angular.z))<1e-6
                   for c in commands[count:]),'a late pre-stop reference revived motion'
        count=len(commands);reference.header.stamp=node.get_clock().now().to_msg()
        reference.poses=[]
        for x in (position,position+.8,position+1.8):
            pose=PoseStamped();pose.header=reference.header
            pose.pose.position.x=x;pose.pose.position.z=.5;pose.pose.orientation.w=1.
            reference.poses.append(pose)
        path.publish(reference)
        until=time.monotonic()+2.5
        while time.monotonic()<until:
            message.header.stamp=node.get_clock().now().to_msg();odom.publish(message);origin.publish(message)
            cloud.publish(point_cloud2.create_cloud_xyz32(Header(frame_id='map',stamp=message.header.stamp),rays))
            rclpy.spin_once(node,timeout_sec=.025)
        assert any(math.hypot(c.linear.x,c.linear.y)>.02 for c in commands[count:]),'new reference could not resume after stop; inspect /tmp/ego_streaming_fixture_planner.log'
        assert not owner_states[-1].stop_accepted and owner_states[-1].active_reference
        # A changed guide must take effect, not merely pass the same-target
        # continuation case. The new goal turns 90 degrees in the static room.
        before=len(splines);reference.header.stamp=node.get_clock().now().to_msg()
        reference.poses=[]
        for y in (0.,.8,1.8):
            pose=PoseStamped();pose.header=reference.header
            pose.pose.position.x=position;pose.pose.position.y=y
            pose.pose.position.z=.5;pose.pose.orientation.w=1.
            reference.poses.append(pose)
        path.publish(reference)
        until=time.monotonic()+1.5
        while time.monotonic()<until:
            message.header.stamp=node.get_clock().now().to_msg();odom.publish(message);origin.publish(message)
            cloud.publish(point_cloud2.create_cloud_xyz32(Header(frame_id='map',stamp=message.header.stamp),rays))
            rclpy.spin_once(node,timeout_sec=.025)
        assert any(any(p.y>.5 for p in s.pos_pts) for s in splines[before:]),'changed guide was ignored'
        # Newly observed physical overlap must invalidate continuation even
        # while the reference writer keeps publishing the same guide.
        before=len(splines)
        blocked=rays+[[position+.3,y*.1,z*.1]
            for y in range(-6,7) for z in range(3,10)]
        until=time.monotonic()+1.2
        while time.monotonic()<until:
            message.header.stamp=node.get_clock().now().to_msg();odom.publish(message);origin.publish(message)
            header=Header(frame_id='map',stamp=message.header.stamp)
            cloud.publish(point_cloud2.create_cloud_xyz32(header,blocked))
            reference.header=header;path.publish(reference)
            rclpy.spin_once(node,timeout_sec=.025)
        assert any(s.pos_pts and all(math.dist((p.x,p.y,p.z),
            (s.pos_pts[0].x,s.pos_pts[0].y,s.pos_pts[0].z))<1e-8 for p in s.pos_pts)
            for s in splines[before:]),'new measured body collision failed to stop the old curve'
        print('PASS: %d updates, %d inherited measured motion; real splines/commands within speed limit'%(sent,len(inherited)))
    finally:
        FilePath('/tmp/ego_streaming_fixture_planner.log').write_bytes(os.pread(output.fileno(),16000000,0))
        os.killpg(process.pid,signal.SIGINT)
        try:process.wait(timeout=10)
        except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=5)
        output.close();node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
