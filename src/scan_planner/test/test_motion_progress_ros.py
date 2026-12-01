#!/usr/bin/python3
"""Closed-loop command execution with an explicit low-speed dead zone.
This idealized plant tests controller liveness, not GO2 contact dynamics.
"""
import json,math,os,signal,subprocess,sys,tempfile,time
from pathlib import Path
os.environ['ROS_DOMAIN_ID']=str(150+os.getpid()%35)
os.environ['ROS_LOG_DIR']=tempfile.mkdtemp(prefix='scan_motion_progress_')
import rclpy
from geometry_msgs.msg import Point,PoseStamped,Twist
from nav_msgs.msg import Odometry
from scan_planner.msg import GoalRequest,Bspline
from std_msgs.msg import String

def main():
 rclpy.init();n=rclpy.create_node('motion_progress_test');cfg=Path(__file__).resolve().parents[2]/'legbot_bringup/config/scan.yaml'
 odom=n.create_publisher(Odometry,'/progress/body',20);goals=n.create_publisher(GoalRequest,'/scan/goal_request',20);splines=n.create_publisher(Bspline,'/scan/planning/bspline',20)
 out={k:[] for k in ('cmd','done','failure','state','admitted')};cmd=Twist();pending=False
 def on_cmd(m):
  nonlocal cmd
  cmd=m;out['cmd'].append((time.monotonic(),m))
 n.create_subscription(Twist,'/cmd_vel',on_cmd,100)
 for key,cls,topic in (('done',PoseStamped,'/scan/goal_completed'),('failure',String,'/scan/goal_plan_failed'),('state',String,'/scan/motion_status'),('admitted',GoalRequest,'/scan/navigation_admitted')):
  n.create_subscription(cls,topic,lambda m,key=key:out[key].append((time.monotonic(),m)),100)
 def on_resume(m):
  nonlocal pending
  pending=True
 n.create_subscription(String,'/scan/navigation_resume',on_resume,20)
 x=y=yaw=vx=vy=0.;last=time.monotonic();current=None;blocked=False;logs=[];child=None
 def publish_spline():
  d=math.hypot(current.target.pose.position.x-x,current.target.pose.position.y-y);T=max(1.,2.2*d/.35)
  b=Bspline(order=3,traj_id=1,start_time=n.get_clock().now().to_msg(),knots=[0.]*4+[T/3,2*T/3]+[T]*4)
  for u in (0.,0.,.25,.75,1.,1.):b.pos_pts.append(Point(x=x+u*(current.target.pose.position.x-x),y=y+u*(current.target.pose.position.y-y),z=.32))
  splines.publish(b)
 def pump(until,timeout=18.):
  nonlocal x,y,yaw,vx,vy,last,pending
  end=time.monotonic()+timeout
  while time.monotonic()<end:
   assert child.poll() is None,'executor exited'
   now=time.monotonic();dt=min(.02,now-last);last=now
   desired_x=cmd.linear.x;desired_y=cmd.linear.y
   if blocked or math.hypot(desired_x,desired_y)<.055:desired_x=desired_y=0.
   blend=1.-math.exp(-dt/.12);vx+=blend*(desired_x-vx);vy+=blend*(desired_y-vy)
   x+=(math.cos(yaw)*vx-math.sin(yaw)*vy)*dt;y+=(math.sin(yaw)*vx+math.cos(yaw)*vy)*dt;yaw+=cmd.angular.z*dt
   m=Odometry();m.header.frame_id='map';m.header.stamp=n.get_clock().now().to_msg();m.pose.pose.position=Point(x=x,y=y,z=.32);m.pose.pose.orientation.z=math.sin(yaw/2);m.pose.pose.orientation.w=math.cos(yaw/2);odom.publish(m)
   rclpy.spin_once(n,timeout_sec=.004)
   if pending:publish_spline();pending=False
   if until():return
  raise AssertionError(f'timeout position={x,y}, command={cmd}, failures={[m.data for _,m in out["failure"]]}')
 def start():
  nonlocal child,last
  f=tempfile.TemporaryFile(mode='w+');logs.append(f)
  child=subprocess.Popen([sys.argv[1],'--ros-args','--params-file',str(cfg),'-p','body_pose_topic:=/progress/body','-p','progress_timeout:=1.2','-p','progress_min_distance:=0.01','-p','progress_max_retries:=2'],stdout=f,stderr=f,start_new_session=True);last=time.monotonic()
  pump(lambda:goals.get_subscription_count()>0 and odom.get_subscription_count()>0,12.)
 def stamp(g):return g.target.header.stamp
 try:
  start()
  for radius in (.05,.15,.4):
   current=GoalRequest();current.target.header.frame_id='map';current.target.header.stamp=n.get_clock().now().to_msg();current.target.pose.position=Point(x=x+.9,y=y,z=.32);current.target.pose.orientation.w=1.;current.has_xy_tolerance=True;current.xy_tolerance=radius
   goals.publish(current);pump(lambda:any(g.target.header.stamp==stamp(current) for _,g in out['admitted']))
   publish_spline();pump(lambda:any(g.header.stamp==stamp(current) for _,g in out['done']),22.)
   assert math.hypot(x-current.target.pose.position.x,y-current.target.pose.position.y)<=radius+.002
   assert not out['failure'],[m.data for _,m in out['failure']]
   print(f'PASS dead-zone plant reaches radius {radius}, actual endpoint error {math.hypot(x-current.target.pose.position.x,y-current.target.pose.position.y):.4f}',flush=True)
  # A physically blocked goal must terminate rather than idle forever.
  blocked=True;current=GoalRequest();current.target.header.frame_id='map';current.target.header.stamp=n.get_clock().now().to_msg();current.target.pose.position=Point(x=x+.9,y=y,z=.32);current.target.pose.orientation.w=1.;current.has_xy_tolerance=True;current.xy_tolerance=.05
  goals.publish(current);pump(lambda:any(g.target.header.stamp==stamp(current) for _,g in out['admitted']));publish_spline()
  pump(lambda:bool(out['failure']),12.)
  assert any(m.data.endswith('|execution_no_progress') for _,m in out['failure'])
  assert not any(g.header.stamp==stamp(current) for _,g in out['done'])
  # Verify the published acceleration state across arbitrary spline replacement.
  groups={}
  for _,msg in out['state']:
   v=json.loads(msg.data);groups.setdefault(v['stamp_ns'],[]).append(v)
  for group in groups.values():
   for a,b in zip(group,group[1:]):
    dt=b['time']-a['time']
    if dt>0.:
     assert math.hypot(b['ax']-a['ax'],b['ay']-a['ay'])<=1.*dt+5e-5
     assert abs(b['yaw_acceleration']-a['yaw_acceleration'])<=4.*dt+5e-5
  print('PASS continuous published acceleration across replans; blocked plant returns finite failure without false success',flush=True)
 except Exception:
  for f in logs:f.seek(0);print(f.read()[-10000:])
  raise
 finally:
  if child and child.poll() is None:os.killpg(child.pid,signal.SIGINT)
  if child:
   try:child.wait(timeout=3)
   except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
  n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
