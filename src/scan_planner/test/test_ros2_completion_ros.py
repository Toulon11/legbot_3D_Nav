#!/usr/bin/python3
"""ROS2 goal latch plus approved continuous-stop completion, isolated processes.
Fixed/jumped poses test semantics only, not physical robot performance.
"""
import os,signal,subprocess,sys,tempfile,time
from pathlib import Path
os.environ['ROS_DOMAIN_ID']=str(150+os.getpid()%35)
os.environ['ROS_LOG_DIR']=tempfile.mkdtemp(prefix='scan_ros2_completion_')
import rclpy
from geometry_msgs.msg import Point,PoseStamped,Twist
from nav_msgs.msg import Odometry,Path as NavPath
from scan_planner.msg import Bspline,GoalRequest
from std_msgs.msg import String
from rclpy.qos import QoSProfile,DurabilityPolicy

def main():
 adapter,planner,mode=sys.argv[1:4]
 root=Path(__file__).resolve().parents[2];cfg=root/'legbot_bringup/config/scan.yaml'
 rclpy.init();node=rclpy.create_node('ros2_completion_test')
 pubs={k:node.create_publisher(cls,topic,QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL) if k=='path' else 20) for k,cls,topic in (
  ('odom',Odometry,'/main_test/odom'),('path',NavPath,'/main_test/path'),('goal',GoalRequest,'/scan/goal_request'),
  ('spline',Bspline,'/scan/planning/bspline'),('legacy_planner',PoseStamped,'/scan/planner_goal_reached'))}
 commands=[];results=[];planner_results=[];splines=[];failures=[]
 node.create_subscription(Twist,'/cmd_vel',commands.append,100)
 node.create_subscription(PoseStamped,'/scan/goal_completed',results.append,20)
 node.create_subscription(PoseStamped,'/scan/planner_goal_reached',planner_results.append,20)
 node.create_subscription(Bspline,'/scan/planning/bspline',splines.append,100)
 node.create_subscription(String,'/scan/goal_plan_failed',lambda m:failures.append(m.data),20)
 children=[];logs=[];position=.5 if mode=='controller' else 0.
 def start(cmd):
  log=tempfile.TemporaryFile(mode='w+');logs.append(log)
  children.append(subprocess.Popen(cmd,stdout=log,stderr=log,start_new_session=True))
 def pump(seconds):
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   assert all(p.poll() is None for p in children),'node exited'
   m=Odometry();m.header.frame_id='map';m.header.stamp=node.get_clock().now().to_msg()
   m.pose.pose.position=Point(x=position,z=.32);m.pose.pose.orientation.w=1.
   pubs['odom'].publish(m);rclpy.spin_once(node,timeout_sec=.005)
 def wait(fn,timeout=8.):
  end=time.monotonic()+timeout
  while not fn() and time.monotonic()<end:pump(.02)
  assert fn(),f'timeout {mode}, failures={failures}, trajectories={len(splines)}, planner_results={len(planner_results)}'
 def request():
  g=GoalRequest();g.target.header.frame_id='map';g.target.header.stamp=node.get_clock().now().to_msg()
  g.target.pose.position=Point(x=1.,z=.32);g.target.pose.orientation.w=1.
  g.goal_id=41;g.attempt_id=2;g.reference_points=[Point(x=0.,z=.32),Point(x=1.,z=.32)]
  if mode=='chain':g.reference_points=[Point(x=0.,z=.32),Point(x=.2,z=.32),Point(x=.2,y=.2,z=.32),Point(x=1.,z=.32)]
  return g
 def zero(c):return abs(c.linear.x)+abs(c.linear.y)+abs(c.angular.z)<1e-8
 try:
  start([adapter,'--ros-args','--params-file',str(cfg),'-p','body_pose_topic:=/main_test/odom','-r','/initial_path:=/main_test/path'])
  if mode in ('chain','raw_path','nearby'):
   start([planner,'--ros-args','--params-file',str(cfg),'-p','body_pose_topic:=/main_test/odom',
    '-p','grid_map.frame_id:=map','-p','fsm.planning_horizon:=3.0',
    '-p','fsm.navi_mode:='+('1' if mode=='nearby' else '3'),'-p','grid_map.collision_check_enabled:=false',
    '-r','/grid_map/body_pose:=/main_test/odom','-r','/grid_map/sensor_pose:=/main_test/odom',
    '-r','/planning/bspline:=/scan/planning/bspline'])
  wait(lambda:pubs['odom'].get_subscription_count()>0 and pubs['goal'].get_subscription_count()>0 and
       (mode=='controller' or node.count_subscribers('/scan/navigation_admitted')>0),12.)
  pump(.6);g=request()
  if mode=='nearby':
   g.target.pose.position.x=.2;g.reference_points=[]
  if mode=='raw_path':
   path=NavPath();path.header=g.target.header
   for point in g.reference_points:
    pose=PoseStamped();pose.header=path.header;pose.pose.position=point;pose.pose.orientation.w=1.;path.poses.append(pose)
   pubs['path'].publish(path)
  else:pubs['goal'].publish(g)
  pump(.15)
  if mode=='nearby':
   wait(lambda:bool(results),3.);pump(.2)
   assert results[-1].header.stamp==g.target.header.stamp
   assert not splines and len(results)==1
   assert all(zero(c) for c in commands[-8:])
   print('PASS nearby original goal completes after fresh stopped-body evidence without any spline; callback ordering cannot restart planning')
  elif mode=='controller':
   T=1.6;b=Bspline(order=3,traj_id=1,start_time=node.get_clock().now().to_msg(),knots=[0.]*4+[T/3,2*T/3]+[T]*4)
   b.pos_pts=[Point(x=x,z=.32) for x in (0.,0.,.2,.8,1.,1.)]
   pubs['spline'].publish(b);pump(.25)
   assert commands[-1].linear.x>0.,'outside arrival circle failed to track'
   assert not results
   # Inside the 0.4m original-goal circle, without reaching the endpoint or
   # last 0.05 seconds of the local spline; no planner-finished prerequisite.
   position=.95;wait(lambda:bool(results),3.);pump(.12)
   assert all(zero(c) for c in commands[-8:])
   assert results[-1].header.stamp==g.target.header.stamp
   assert abs(results[-1].pose.position.x-.95)<1e-8
   # Locomotion inertia / late splines cannot reopen the original-goal latch.
   position=.45;b.start_time=node.get_clock().now().to_msg();pubs['spline'].publish(b);pump(.2)
   assert len(results)==1 and all(zero(c) for c in commands[-8:])
   print('PASS arrival inside 0.4m -> continuous stop and one result, no local-end/planner gate; drift and late spline cannot restart motion')
  else:
   wait(lambda:bool(splines),15.)
   assert any(max(p.x for p in b.pos_pts)-min(p.x for p in b.pos_pts)>.2 for b in splines),'only an emergency-stop spline was produced'
   assert not failures,failures
   pump(.2);assert not results,'distant reference goal falsely completed'
   position=.95;wait(lambda:bool(results),3.);pump(.12)
   assert results[-1].header.stamp==g.target.header.stamp
   assert abs(results[-1].pose.position.x-.95)<1e-8
   assert all(zero(c) for c in commands[-8:]) and len(results)==1
   # After the matching feedback the planner must not continue an obsolete
   # task while observation rotation owns the actuator output.
   count=len(splines);pump(.25);assert len(splines)==count
   if mode=='chain':
    planner_output=os.pread(logs[1].fileno(),4000000,0).decode(errors='replace')
    assert '[SCAN reference] preprocess=false input=4 retained=4' in planner_output,planner_output[-5000:]
   print('PASS real FSM + executor: arrival latch then stopped-body feedback at nonzero endpoint error; superseded planning cancelled')

 except Exception:
  for log in logs:log.seek(0);print(log.read()[-9000:])
  raise
 finally:
  for p in children:
   if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
  for p in children:
   try:p.wait(timeout=3)
   except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
  node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
