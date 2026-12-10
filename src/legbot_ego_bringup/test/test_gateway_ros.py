import os,sys,time,math
os.environ['ROS_DOMAIN_ID']=os.environ.get('LEGBOT_EGO_TEST_DOMAIN','219')
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import Twist,PoseStamped,Point
from scan_planner.srv import ChooseLocalEscape
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool,String
from scan_planner.msg import GoalRequest,ObservationRequest,ObservationResult
from ego_planner.msg import TaskEvent,TaskRequest
from legbot_ego_bringup.gateway import Gateway
rclpy.init();g=Gateway();n=Node('fixture');ex=SingleThreadedExecutor();ex.add_node(g);ex.add_node(n)
latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
ready=n.create_publisher(Bool,'/go2/demo_ready',latched);odom=n.create_publisher(Odometry,'/slam/global_odometry_base',10)
goal=n.create_publisher(GoalRequest,'/scan/waypoint_request',10);event=n.create_publisher(TaskEvent,'/ego/task/event',10)
raw=n.create_publisher(Twist,'/ego/native_cmd_vel',10);obs=n.create_publisher(ObservationRequest,'/scan/observation/request',10)
requests=[];acks=[];commands=[];results=[]
n.create_subscription(TaskRequest,'/ego/task/request',requests.append,10)
n.create_subscription(PoseStamped,'/scan/goal_completed',acks.append,10)
n.create_subscription(Twist,'/cmd_vel',commands.append,10)
n.create_subscription(ObservationResult,'/scan/observation/result',results.append,latched)
o=Odometry();o.header.frame_id='map';o.pose.pose.orientation.w=1.
# The integration fixture supplies an explicitly measured flat support patch;
# an empty obstacle cloud alone must never authorize a turn.
import numpy as np
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
support=n.create_publisher(PointCloud2,'/ground_lidar/points_registered',10)
floor=point_cloud2.create_cloud_xyz32(Header(frame_id='map'),[(x+.05,y+.05,-.35) for x in np.arange(-2.,2.,.1) for y in np.arange(-2.,2.,.1)])
def spin(seconds):
 end=time.monotonic()+seconds
 while time.monotonic()<end:
  o.header.stamp=n.get_clock().now().to_msg();odom.publish(o);ready.publish(Bool(data=True));g.support_at=time.monotonic();floor.header.stamp=o.header.stamp;support.publish(floor);ex.spin_once(timeout_sec=.01)
spin(.5)
m=GoalRequest();m.target.header.frame_id='map';m.target.header.stamp=n.get_clock().now().to_msg();m.target.pose.position.x=2.;m.target.pose.orientation.w=1.;m.has_xy_tolerance=True;m.xy_tolerance=.15
identity=m.target.header.stamp.sec*10**9+m.target.header.stamp.nanosec
goal.publish(m);spin(.3);assert len(requests)==1 and requests[0].xy_tolerance==.15
assert not requests[0].preprocess_reference,'gateway re-enabled backend thinning'
# Wrong task cannot complete navigation.
event.publish(TaskEvent(stamp_ns=identity+1,phase=TaskEvent.ARRIVED));spin(.1);assert not acks
r=ObservationRequest(xy_tolerance=.15,request_id=1);r.header.frame_id='map';obs.publish(r);spin(.1);assert results[-1].reason=='observation_busy'
event.publish(TaskEvent(stamp_ns=identity,phase=TaskEvent.PLANNED));spin(.1)
v=Twist();v.linear.x=.62;v.angular.z=.17;raw.publish(v);spin(.1);assert any(abs(c.linear.x-.62)<1e-8 and abs(c.angular.z-.17)<1e-8 for c in commands)
event.publish(TaskEvent(stamp_ns=identity,phase=TaskEvent.ARRIVED));spin(.2);assert len(acks)==1 and g.active is None and commands[-1].linear.x==0.
# Observation only from a fresh, clear map; a new map publication is required per view.
assert len(g.support_history.cells)>0,'registered ground LiDAR did not supply support'
g.cloud_at=time.monotonic();r=ObservationRequest(xy_tolerance=.15,request_id=2,headings=[0.],dwell=.1,timeout=2.);r.header.frame_id='map';obs.publish(r);spin(.05)
for _ in range(8):g.cloud_at=time.monotonic();spin(.04)
assert results[-1].request_id==2 and results[-1].success and results[-1].views_completed==1
assert all(abs(c.linear.x)<1e-9 and abs(c.linear.y)<1e-9 for c in commands[-8:])
spin(.3)
# Recovery retains one owner through acquisition, motion, zero and release.
g.require_activation=True;g.points=[]
g.sensor_at=g.cloud_at=time.monotonic()
service=ChooseLocalEscape.Request();service.xy_tolerance=.15;service.origin.header.frame_id='map'
service.origin.pose=o.pose.pose;service.candidates=[Point(x=-.4,y=0.,z=0.)]
response=g.choose_escape(service,ChooseLocalEscape.Response())
assert response.success,response.reason
actions=[];motion_results=[]
n.create_subscription(String,'/scan/recovery_action_state',lambda m:actions.append(m.data),10)
n.create_subscription(String,'/scan/recovery_reverse_result',lambda m:motion_results.append(m.data),10)
shift=n.create_publisher(String,'/scan/recovery_escape_request',10)
enabled=n.create_publisher(String,'/scan/recovery_action_enabled',10)
release=n.create_publisher(String,'/scan/action_release_permit',10)
cancel=n.create_publisher(String,'/scan/recovery_action_cancel',10)
identity=n.get_clock().now().nanoseconds
shift.publish(String(data=f'{identity}|0|0|-.4|0|0|shift|xy_tolerance=0.15'))
spin(.15)
assert g.motion is not None and g.aux['phase']=='acquire'
assert commands[-1].linear.x==0.
enabled.publish(String(data=str(identity+1)));spin(.05)
assert commands[-1].linear.x==0.,'wrong action may not acquire execution'
enabled.publish(String(data=str(identity)))
end=time.monotonic()+7.;previous=time.monotonic()
while time.monotonic()<end and g.motion:
 now=time.monotonic();dt=now-previous;previous=now
 o.pose.pose.position.x+=g.last_command.linear.x*dt
 g.sensor_at=g.cloud_at=now
 spin(.01)
assert g.motion is None,(o.pose.pose.position.x,g.motion)
assert g.aux and g.aux['phase']=='release'
assert not motion_results,'success must wait for ownership release'
assert g.last_command==Twist(),'release began before publishing zero'
spin(.08)  # Drain the independent cmd_vel subscriber after the direct state transition.
assert commands[-1].linear.x==0.
release.publish(String(data=str(identity)));spin(.1)
assert motion_results==[str(identity)+'|succeeded'],motion_results
assert abs(o.pose.pose.position.x+.4)<=.15,o.pose.pose.position.x
assert any('|accepted' in a for a in actions) and any('|finished' in a for a in actions)
# A real full sweep is represented by an unwrapped 2pi target, and cancel
# never reports a completed observation. A missing live sensor cannot start it.
spin(.2);g.sensor_at=g.cloud_at=time.monotonic()
r=ObservationRequest(xy_tolerance=.15,request_id=3,headings=[0.],full_sweep=True,dwell=.1,timeout=30.)
r.header.frame_id='map';obs.publish(r);spin(.05)
assert g.obs and abs(g.obs['headings'][-1]-2*math.pi)<1e-8
enabled.publish(String(data=str(g.aux['id'])));spin(.04)
g.cancel_observation(String(data='3'))
g.sensor_at=g.cloud_at=time.monotonic();spin(.1)
assert g.aux and g.aux['phase']=='release'
release.publish(String(data=str(g.aux['id'])));spin(.1)
assert results[-1].request_id==3 and not results[-1].success and results[-1].reason=='cancelled'
g.sensor_at=0.
r.request_id=4;obs.publish(r);spin(.05)
assert results[-1].reason=='observation_need_safe_stance'
# Repeated native splines/events do not substitute for actual body movement.
failures=[];n.create_subscription(String,'/scan/goal_plan_failed',lambda m:failures.append(m.data),10)
# Waiting for a plan or activation is not failed physical progress. Both
# stages are independently bounded, and execution begins only with fresh cmd.
g.progress_timeout=.10;g.planning_timeout=.8;g.require_activation=True
spin(.2);m.target.header.stamp=n.get_clock().now().to_msg()
identity=m.target.header.stamp.sec*10**9+m.target.header.stamp.nanosec
goal.publish(m);spin(.25)
assert g.active and g.execution_started is None and commands[-1]==Twist()
event.publish(TaskEvent(stamp_ns=identity,phase=TaskEvent.PLANNED));raw.publish(v);spin(.20)
assert g.active and g.execution_started is None and commands[-1]==Twist()
g.activation=identity;raw.publish(v);spin(.04)
assert g.execution_started is not None and commands[-1].linear.x==v.linear.x
spin(.15)
assert g.active is None and failures[-1]==str(identity)+'|ego_execution_no_progress'
spin(.2);g.planning_timeout=.12
m.target.header.stamp=n.get_clock().now().to_msg()
identity=m.target.header.stamp.sec*10**9+m.target.header.stamp.nanosec
goal.publish(m);spin(.20)
assert g.active is None and failures[-1]==str(identity)+'|ego_planning_timeout'
# A valid plan without motion authorization also has a bounded exit.
spin(.2);g.planning_timeout=.8;g.handoff_timeout=.12
m.target.header.stamp=n.get_clock().now().to_msg()
identity=m.target.header.stamp.sec*10**9+m.target.header.stamp.nanosec
goal.publish(m);spin(.04)
event.publish(TaskEvent(stamp_ns=identity,phase=TaskEvent.PLANNED));spin(.20)
assert g.active is None and failures[-1]==str(identity)+'|ego_navigation_activation_timeout'
g.handoff_timeout=8.;g.planning_timeout=15.
g.progress_timeout=.35;g.require_activation=False;g.sensor_at=g.cloud_at=time.monotonic();spin(.2)
m.target.header.stamp=n.get_clock().now().to_msg();m.target.pose.position.x=2.
identity=m.target.header.stamp.sec*10**9+m.target.header.stamp.nanosec
goal.publish(m);spin(.08)
for _ in range(8):
 event.publish(TaskEvent(stamp_ns=identity,phase=TaskEvent.PLANNED));raw.publish(v);spin(.08)
assert g.active is None and any(f==str(identity)+'|ego_execution_no_progress' for f in failures),failures
assert commands[-1].linear.x==commands[-1].linear.y==commands[-1].angular.z==0.
print('PASS: original native commands, task tolerance, serial auxiliary motion and bounded no-progress feedback despite repeated native plans')
ex.shutdown();g.destroy_node();n.destroy_node();rclpy.shutdown()
