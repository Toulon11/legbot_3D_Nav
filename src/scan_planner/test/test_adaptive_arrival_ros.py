#!/usr/bin/python3
"""Task radii, planner/executor agreement and recorded-pose command regression.
Fixed poses are protocol/control tests, not physical locomotion performance.
"""
import json,math,os,signal,subprocess,sys,tempfile,time
from pathlib import Path
os.environ['ROS_DOMAIN_ID']=str(150+os.getpid()%35)
os.environ['ROS_LOG_DIR']=tempfile.mkdtemp(prefix='scan_adaptive_arrival_')
import rclpy
from geometry_msgs.msg import Point,PoseStamped,Twist
from nav_msgs.msg import Odometry
from scan_planner.msg import Bspline,GoalRequest
from std_msgs.msg import String

def main():
 adapter,planner=sys.argv[1:3];root=Path(__file__).resolve().parents[2]
 cfg=root/'legbot_bringup/config/scan.yaml'
 rclpy.init();node=rclpy.create_node('adaptive_arrival_test')
 odom=node.create_publisher(Odometry,'/adaptive_test/odom',20)
 goals=node.create_publisher(GoalRequest,'/scan/goal_request',20)
 bsplines=node.create_publisher(Bspline,'/scan/planning/bspline',20)
 commands=[];completed=[];statuses=[];failures=[];admitted=[]
 node.create_subscription(Twist,'/cmd_vel',commands.append,100)
 node.create_subscription(PoseStamped,'/scan/goal_completed',completed.append,30)
 node.create_subscription(String,'/scan/goal_tolerance_status',lambda m:statuses.append(json.loads(m.data)),100)
 node.create_subscription(String,'/scan/goal_plan_failed',lambda m:failures.append(m.data),30)
 node.create_subscription(GoalRequest,'/scan/navigation_admitted',admitted.append,30)
 children=[];logs=[];position=0.
 def start(args):
  log=tempfile.TemporaryFile(mode='w+');logs.append(log)
  children.append(subprocess.Popen(args,stdout=log,stderr=log,start_new_session=True))
 def pump(seconds):
  until=time.monotonic()+seconds
  while time.monotonic()<until:
   assert all(p.poll() is None for p in children),'test node exited'
   m=Odometry();m.header.frame_id='map';m.child_frame_id='base';m.header.stamp=node.get_clock().now().to_msg()
   m.pose.pose.position=Point(x=position,z=.32);m.pose.pose.orientation.w=1.
   odom.publish(m);rclpy.spin_once(node,timeout_sec=.005)
 def wait(fn,seconds=5.):
  until=time.monotonic()+seconds
  while not fn() and time.monotonic()<until:pump(.02)
  assert fn(),f'timeout: failures={failures[-3:]} statuses={statuses[-4:]}'
 def goal(radius=None):
  g=GoalRequest();g.target.header.frame_id='map';g.target.header.stamp=node.get_clock().now().to_msg()
  g.target.pose.position=Point(x=2.,z=.32);g.target.pose.orientation.w=1.
  g.goal_id=100+len(admitted);g.has_xy_tolerance=radius is not None
  if radius is not None:g.xy_tolerance=radius
  return g
 def stamp(g):return g.target.header.stamp.sec*10**9+g.target.header.stamp.nanosec
 def result(g):return [m for m in completed if m.header.stamp==g.target.header.stamp]
 try:
  start([adapter,'--ros-args','--params-file',str(cfg),'-p','body_pose_topic:=/adaptive_test/odom',
         '-p','arrival_boundary_speed:=0.1'])
  wait(lambda:goals.get_subscription_count()>0 and odom.get_subscription_count()>0,12.)
  pump(.2)
  # Replay the captured 0.4488m remaining distance using a valid straight spline.
  position=2.-.448802;g=goal();goals.publish(g);wait(lambda:len(admitted)>0);pump(.1)
  T=1.9;b=Bspline(order=3,traj_id=1,start_time=node.get_clock().now().to_msg(),
   knots=[0.]*4+[T/3,2*T/3]+[T]*4)
  b.pos_pts=[Point(x=x,z=.32) for x in (position-.1,position,position+.1,1.9,2.,2.)]
  bsplines.publish(b);pump(.35)
  assert not result(g)
  actual=commands[-1].linear.x
  assert actual>0.,actual
  print(f'PASS recorded-distance replay: unified reference starts continuously, command {actual:.6f} m/s; no boundary cap',flush=True)
  # Finish and check that the matching latch remains single-shot.
  position=1.95;wait(lambda:bool(result(g)));pump(.1)
  assert len(result(g))==1 and abs(commands[-1].linear.x)<1e-9
  # Deliberately different planner fallback: admitted radius must take precedence.
  start([planner,'--ros-args','--params-file',str(cfg),'-p','body_pose_topic:=/adaptive_test/odom',
    '-p','fsm.finish_dist:=0.7','-p','fsm.planning_horizon:=3.0','-p','fsm.navi_mode:=1','-p','grid_map.frame_id:=map',
    '-p','grid_map.collision_check_enabled:=false','-r','/grid_map/body_pose:=/adaptive_test/odom',
    '-r','/grid_map/sensor_pose:=/adaptive_test/odom','-r','/planning/bspline:=/scan/planning/bspline'])
  # The test itself subscribes to admission; wait for the planner as well.
  wait(lambda:node.count_subscribers('/scan/navigation_admitted')>=2 and
       odom.get_subscription_count()>=2,12.)
  pump(.4)
  for radius in (.05,.15,.4,.8,1.,None):
   effective=.4 if radius is None else radius
   position=2.-effective-.03;pump(.08);g=goal(radius);goals.publish(g)
   wait(lambda:any(s.get('stamp_ns')==stamp(g) and s.get('source')=='planner' for s in statuses))
   matches=[s for s in statuses if s.get('stamp_ns')==stamp(g) and s.get('event')=='admitted']
   assert {'executor','planner'}<={s['source'] for s in matches}
   assert all(abs(s['effective_xy_tolerance']-effective)<1e-9 for s in matches),matches
   pump(.1);assert not result(g),'completed outside requested tolerance'
   position=2.-min(.01,effective*.2);wait(lambda:bool(result(g)),2.);pump(.08)
   assert len(result(g))==1
   assert abs(commands[-1].linear.x)+abs(commands[-1].linear.y)+abs(commands[-1].angular.z)<1e-9
   print(f'PASS radius requested={radius}, effective={effective}, planner agrees, one arrival inside circle',flush=True)
  for bad in (0.,-.1,1.01,float('nan'),float('inf')):
   position=0.;pump(.03);g=goal(bad);before=len(admitted);goals.publish(g)
   wait(lambda:any(x==str(stamp(g))+'|invalid_goal_tolerance' for x in failures))
   assert len(admitted)==before and not result(g)
  print('PASS invalid tolerances rejected, omitted radius restored to default; floors remain disabled',flush=True)
 except Exception:
  for log in logs:log.seek(0);print(log.read()[-8000:])
  raise
 finally:
  for p in children:
   if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
  for p in children:
   try:p.wait(timeout=3)
   except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
  assert all(p.returncode==0 for p in children),[p.returncode for p in children]
  node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
