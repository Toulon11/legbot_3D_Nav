#!/usr/bin/python3
"""Real planner regressions: expired reuse, short outside-tolerance goals,
and bounded initialization failure. Fixed poses do not model GO2 locomotion.
"""
import json,os,signal,subprocess,sys,tempfile,time
from pathlib import Path
os.environ['ROS_DOMAIN_ID']=str(150+os.getpid()%35)
os.environ['ROS_LOG_DIR']=tempfile.mkdtemp(prefix='scan_replan_lifecycle_')
import rclpy
from rclpy.parameter_client import AsyncParameterClient
from geometry_msgs.msg import Point,PoseStamped
from nav_msgs.msg import Odometry
from scan_planner.msg import GoalRequest,Bspline
from std_msgs.msg import String

def main():
 planner=sys.argv[1];root=Path(__file__).resolve().parents[2];cfg=root/'legbot_bringup/config/scan.yaml'
 rclpy.init();n=rclpy.create_node('replan_lifecycle_test')
 odom=n.create_publisher(Odometry,'/lifecycle/odom',20)
 goals=n.create_publisher(GoalRequest,'/scan/navigation_admitted',10)
 done=n.create_publisher(PoseStamped,'/scan/goal_completed',10)
 splines=[];failures=[];details=[];statuses=[];position=Point(x=-7.040181842,y=7.952678238,z=.337068)
 n.create_subscription(Bspline,'/scan/planning/bspline',splines.append,100)
 n.create_subscription(String,'/scan/goal_plan_failed',lambda m:failures.append(m.data),30)
 n.create_subscription(String,'/scan/planning_failure_detail',lambda m:details.append(m.data),30)
 n.create_subscription(String,'/scan/goal_tolerance_status',lambda m:statuses.append(json.loads(m.data)),30)
 p=None;logs=[]
 def start(extra=()):
  nonlocal p
  log=tempfile.TemporaryFile(mode='w+');logs.append(log)
  p=subprocess.Popen([planner,'--ros-args','--params-file',str(cfg),'-p','body_pose_topic:=/lifecycle/odom',
    '-p','fsm.planning_horizon:=3.0','-p','grid_map.frame_id:=map','-p','grid_map.collision_check_enabled:=false',
    '-r','/grid_map/body_pose:=/lifecycle/odom','-r','/grid_map/sensor_pose:=/lifecycle/odom',
    '-r','/planning/bspline:=/scan/planning/bspline',*extra],stdout=log,stderr=log,start_new_session=True)
 def pump(seconds):
  until=time.monotonic()+seconds
  while time.monotonic()<until:
   assert p.poll() is None,'planner exited'
   m=Odometry();m.header.frame_id='map';m.header.stamp=n.get_clock().now().to_msg();m.pose.pose.position=position;m.pose.pose.orientation.w=1.
   odom.publish(m);rclpy.spin_once(n,timeout_sec=.005)
 def wait(fn,seconds=6.):
  until=time.monotonic()+seconds
  while not fn() and time.monotonic()<until:pump(.02)
  assert fn(),f'timeout, splines={len(splines)}, failures={failures[-3:]}, details={details[-3:]}'
 def request(target,tolerance,corner=None):
  g=GoalRequest();g.target.header.frame_id='map';g.target.header.stamp=n.get_clock().now().to_msg()
  g.target.pose.position=target;g.target.pose.orientation.w=1.;g.has_xy_tolerance=True;g.xy_tolerance=tolerance
  g.reference_points=[position]+([corner] if corner is not None else [])+[target];goals.publish(g);return g
 def stamp(g):return g.target.header.stamp.sec*10**9+g.target.header.stamp.nanosec
 def responsive():
  c=AsyncParameterClient(n,'/scan_planner_node');assert c.wait_for_services(timeout_sec=1.)
  f=c.get_parameters(['fsm.finish_dist']);rclpy.spin_until_future_complete(n,f,timeout_sec=1.)
  assert f.done(),'planner callback blocked';return f.result().values[0].double_value
 def stop():
  if p and p.poll() is None:
   os.killpg(p.pid,signal.SIGINT)
   try:p.wait(timeout=3)
   except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait();raise AssertionError('planner failed to exit; initialization may be blocked')
  if p:assert p.returncode==0,p.returncode
 try:
  start();wait(lambda:goals.get_subscription_count()>0 and odom.get_subscription_count()>0,12.);pump(1.2)
  g=request(Point(x=-6.6,y=7.6,z=.32623852),.15,Point(x=-6.8,y=7.8,z=.325527645))
  wait(lambda:bool(splines));pump(10.)
  assert len(splines)>=5,'expired task failed to produce fresh trajectories'
  assert abs(responsive()-.4)<1e-9 # Configured default remains unchanged.
  assert not failures,failures
  assert any(s['stamp_ns']==stamp(g) and s['effective_xy_tolerance']==.15 for s in statuses)
  done.publish(g.target);pump(.1)
  print('PASS fixed odometry beyond spline expiry: planner keeps replanning, service responds, exits cleanly',flush=True)
  for radius,distance in ((.05,.08),(.15,.188642),(.4,.43),(1.,1.03)):
   position=Point(x=2.-distance,z=.32);pump(.1);before=len(splines);g=request(Point(x=2.,z=.32),radius)
   wait(lambda:len(splines)>before,8.);pump(.1)
   candidates=splines[before:]
   assert any(max(p.x for p in b.pos_pts)-min(p.x for p in b.pos_pts)>distance*.3 for b in candidates),'only stop trajectory produced'
   assert not failures,failures
   responsive();done.publish(g.target);pump(.1)
   print(f'PASS short approach outside radius: distance={distance}, tolerance={radius}',flush=True)
  stop();pump_until=time.monotonic()+.3
  while time.monotonic()<pump_until:rclpy.spin_once(n,timeout_sec=.01)
  # One outer iteration leaves no inner sampling budget: finite failure must
  # use the existing compute-recovery category and carry a specific diagnostic.
  position=Point(z=.32);start(('-p','manager.initialization_max_iterations:=1','-p','fsm.max_replan_fail_count:=2'))
  wait(lambda:goals.get_subscription_count()>0 and odom.get_subscription_count()>0,12.)
  pump(.3);responsive();g=request(Point(x=1.,z=.32),.15)
  wait(lambda:any(x==str(stamp(g))+'|initialization_budget_exhausted' for x in failures),6.)
  assert any(x==str(stamp(g))+'|initialization_budget_exhausted|initialization_iteration_limit' for x in details),details
  responsive();print('PASS finite initialization budget -> matching categorized failure and detailed reason',flush=True)
 except Exception:
  for log in logs:log.seek(0);print(log.read()[-14000:])
  raise
 finally:
  stop();n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
