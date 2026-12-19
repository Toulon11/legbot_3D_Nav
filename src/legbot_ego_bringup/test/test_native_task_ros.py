import os,subprocess,time,signal,tempfile
os.environ['ROS_DOMAIN_ID']=os.environ.get('LEGBOT_EGO_TEST_DOMAIN','218')
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry,Path
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header,String
from sensor_msgs_py import point_cloud2
from ego_planner.msg import TaskRequest,TaskEvent,Bspline
rclpy.init();n=Node('native_fixture');events=[];splines=[];commands=[]
from geometry_msgs.msg import Twist
n.create_subscription(TaskEvent,'/ego/task/event',events.append,10)
n.create_subscription(Bspline,'/ego/planning/bspline',splines.append,10)
n.create_subscription(Twist,'/ego/native_cmd_vel',commands.append,10)
origin=n.create_publisher(Odometry,'/slam/odometry_lidar',10)
o=n.create_publisher(Odometry,'/slam/global_odometry_base',10);c=n.create_publisher(PointCloud2,'/slam/global_cloud_registered',10)
t=n.create_publisher(TaskRequest,'/ego/task/request',10);cancel=n.create_publisher(String,'/ego/task/cancel',10)
f=tempfile.TemporaryFile(mode='w+')
p=subprocess.Popen(['ros2','launch','legbot_ego_bringup','ego.launch.py','trajectory_speed_timing:=true','body_aware_collision:=true','retain_observed_obstacles:=true','collision_clearance:=0.15','task_interface:=true','use_sim_time:=false','frame_id:=map','odom_topic:=/slam/global_odometry_base','cloud_topic:=/slam/global_cloud_registered','bspline_topic:=/ego/planning/bspline','cmd_vel_topic:=/ego/native_cmd_vel','map_size_x:=12','map_size_y:=12','map_size_z:=5'],stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
position=0.
def spin(seconds):
 end=time.monotonic()+seconds
 while time.monotonic()<end:
  m=Odometry();m.header.frame_id='map';m.child_frame_id='base';m.header.stamp=n.get_clock().now().to_msg();m.pose.pose.position.x=position;m.pose.pose.position.z=.5;m.pose.pose.orientation.w=1.;o.publish(m)
  origin.publish(m)
  h=Header(frame_id='map',stamp=m.header.stamp)
  c.publish(point_cloud2.create_cloud_xyz32(h,[(4.,y*.1,.5) for y in range(-20,21)]))
  rclpy.spin_once(n,timeout_sec=.025)
try:
 spin(3)
 req=TaskRequest(stamp_ns=100,has_xy_tolerance=True,xy_tolerance=.15,z_tolerance=.25)
 req.reference.header.frame_id='map';pose=PoseStamped();pose.header.frame_id='map';pose.pose.position.x=1.5;pose.pose.position.z=.5;pose.pose.orientation.w=1.;req.reference.poses=[]
 for x,y in ((0.,0.),(.2,.2),(.4,.2),(1.5,0.)):
  item=PoseStamped();item.header.frame_id='map';item.pose.position.x=x;item.pose.position.y=y;item.pose.position.z=.502;item.pose.orientation.w=1.;req.reference.poses.append(item)
 t.publish(req);spin(3)
 assert any(e.stamp_ns==100 and e.phase==TaskEvent.PLANNED for e in events),[(e.phase,e.reason) for e in events]
 assert splines and commands
 position=1.4;spin(1)
 assert any(e.stamp_ns==100 and e.phase==TaskEvent.ARRIVED for e in events),[(e.phase,e.reason) for e in events]
 req.stamp_ns=101;req.reference.poses=[pose];req.reference.poses[0].pose.position.x=1.48
 t.publish(req);spin(.5)
 assert any(e.stamp_ns==101 and e.phase==TaskEvent.ARRIVED for e in events),[(e.stamp_ns,e.phase,e.reason) for e in events]
 cancel.publish(String(data='101'));spin(.3)
 assert any(e.phase==TaskEvent.CANCELLED for e in events)
 req.stamp_ns=102;req.preprocess_reference=True;req.reference.poses=[]
 for x,y in ((1.6,0.),(1.6,.2),(1.8,.2),(2.6,0.)):
  item=PoseStamped();item.header.frame_id='map';item.pose.position.x=x;item.pose.position.y=y;item.pose.position.z=.5;item.pose.orientation.w=1.;req.reference.poses.append(item)
 t.publish(req);spin(1.)
 output=os.pread(f.fileno(),4000000,0).decode(errors='replace')
 assert 'exact_origin=true' in output,output[-5000:]
 assert '[EGO reference] preprocess=false input=4 retained=4' in output,output[-5000:]
 assert '[EGO reference] preprocess=true input=4 retained=2' in output,output[-5000:]
 cancel.publish(String(data='102'));spin(.2)
 # Native rebound rejects <0.2m targets, but this task is still outside its
 # 0.15m arrival tolerance. A burst of local failures must retain this exact
 # reference through local recovery before eventually reporting bounded failure.
 req.stamp_ns=103;req.preprocess_reference=False;req.reference.poses=[pose]
 req.reference.poses[0].pose.position.x=position+.17
 t.publish(req);spin(3.5)
 assert any(e.stamp_ns==103 and e.phase==TaskEvent.RECOVERING for e in events)
 assert not any(e.stamp_ns==103 and e.phase==TaskEvent.FAILED for e in events)
 # Improve the local starting condition without resending the reference.
 # The native planner must resume with stamp 103, not require a new PCT path.
 position-=.3;spin(2.)
 assert any(e.stamp_ns==103 and e.phase==TaskEvent.PLANNED for e in events),[(e.stamp_ns,e.phase,e.reason) for e in events[-15:]]
 assert not any(e.stamp_ns==103 and e.phase==TaskEvent.FAILED for e in events)
 cancel.publish(String(data='103'));spin(.2)
 # A full-length dense return reference must reach native local planning
 # within the execution watchdog interval, without deleting its waypoints.
 req.stamp_ns=104;req.reference.poses=[]
 import math
 for i in range(365):
  item=PoseStamped();item.header.frame_id='map';item.pose.orientation.w=1.
  item.pose.position.x=position+.1*math.sin(.08*i);item.pose.position.y=.2*i;item.pose.position.z=.5
  req.reference.poses.append(item)
 began=time.monotonic();t.publish(req)
 while time.monotonic()-began<3. and not any(e.stamp_ns==104 and e.phase==TaskEvent.PLANNED for e in events):spin(.03)
 assert any(e.stamp_ns==104 and e.phase==TaskEvent.PLANNED for e in events),[(e.stamp_ns,e.phase,e.reason) for e in events[-15:]]
 print('365-point native task planned in',time.monotonic()-began,'seconds')
 cancel.publish(String(data='104'));spin(.2)
 # Flat-floor time optimization must not refit stair/multi-height references.
 req.stamp_ns=105;req.reference.poses=[]
 for i in range(8):
  item=PoseStamped();item.header.frame_id='map';item.pose.orientation.w=1.
  item.pose.position.x=position+.15*i;item.pose.position.z=.5+.03*i
  req.reference.poses.append(item)
 t.publish(req);spin(1.)
 assert any(e.stamp_ns==105 and e.phase==TaskEvent.PLANNED for e in events)
 output=os.pread(f.fileno(),4000000,0).decode(errors='replace')
 assert 'original multi-height reference retained; input=8' in output,output[-5000:]
 cancel.publish(String(data='105'));spin(.2)

 # Persistent local failure remains bounded; successful replanning is not
 # fabricated merely because a task is retained.
 req.stamp_ns=106;req.reference.poses=[pose]
 req.reference.poses[0].pose.position.x=position+.17
 t.publish(req);spin(9.5)
 assert any(e.stamp_ns==106 and e.phase==TaskEvent.FAILED and e.reason=='ego_local_target_too_close' for e in events),[(e.stamp_ns,e.phase,e.reason) for e in events[-20:]]

 print('PASS: real EGO map/planner/traj_server produced spline and command; task tolerance arrival and cancellation events')
finally:
 os.killpg(p.pid,signal.SIGINT)
 try:p.wait(timeout=8)
 except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=3)
 f.close();n.destroy_node();rclpy.shutdown()
