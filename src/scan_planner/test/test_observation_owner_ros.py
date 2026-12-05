#!/usr/bin/python3
"""Real SCAN/adapter, synthetic measured motion, no PCT node or map lock.
Checks one observation transaction, exclusive ownership and active-task pause.
"""
import os,sys,time,math,tempfile,subprocess,signal,json
from pathlib import Path
os.environ['ROS_DOMAIN_ID']=os.environ.get('SCAN_TEST_DOMAIN','88')
os.environ['ROS_LOG_DIR']=tempfile.mkdtemp(prefix='scan_observation_owner_')
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import Point,Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2,JointState
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String,Bool,Float64
from controller_manager_msgs.srv import ListControllers
from controller_manager_msgs.msg import ControllerState
from scan_planner.msg import ObservationRequest,ObservationResult,GoalRequest,ExecutionState
from scan_planner.srv import ChooseLocalEscape
rclpy.init();n=rclpy.create_node('observation_owner_regression')
real_coordinator='--coordinator' in sys.argv
hierarchical='--hierarchical' in sys.argv
joint=n.create_publisher(JointState,'/joint_states',10);ready=[]
n.create_subscription(Bool,'/go2/demo_ready',ready.append,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
def controller(_req,res):res.controller=[ControllerState(name='rl_quadruped_controller',state='active')];return res
n.create_service(ListControllers,'/controller_manager/list_controllers',controller)
body=n.create_publisher(Odometry,'/obs/body',20);cloud=n.create_publisher(PointCloud2,'/obs/cloud',10)
requests=n.create_publisher(ObservationRequest,'/scan/observation/request',10)
policy=n.create_publisher(Float64,'/scan/task_xy_tolerance',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
policy.publish(Float64(data=.15))
cancel=n.create_publisher(String,'/scan/observation/cancel',10)
goals=n.create_publisher(GoalRequest,'/scan/goal_request',10)
enable=n.create_publisher(String,'/scan/recovery_action_enabled',10);release=n.create_publisher(String,'/scan/action_release_permit',10)
results=[];phases=[];commands=[];actions=[];admitted=[];failures=[];suspended=[];resumed=[];released=[];states=[];action_live=None
n.create_subscription(ObservationResult,'/scan/observation/result',results.append,QoSProfile(depth=16,durability=DurabilityPolicy.TRANSIENT_LOCAL))
n.create_subscription(String,'/scan/observation/status',lambda m:phases.append(json.loads(m.data)),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
n.create_subscription(Twist,'/cmd_vel',lambda m:commands.append((time.monotonic(),m)),100)
n.create_subscription(ExecutionState,'/scan/execution_state',states.append,20)
n.create_subscription(GoalRequest,'/scan/navigation_admitted',admitted.append,10)
n.create_subscription(String,'/scan/goal_plan_failed',lambda m:failures.append(m.data),10)
n.create_subscription(String,'/scan/navigation_suspended',lambda m:suspended.append(m.data),10)
n.create_subscription(String,'/scan/navigation_resumed',lambda m:resumed.append(m.data),10)
n.create_subscription(String,'/scan/navigation_released',lambda m:released.append(m.data),10)
def action(m):
 global action_live
 actions.append(m.data);f=m.data.split('|')
 if f[1]=='accepted':action_live='|'.join([f[0]]+f[2:])
 if not real_coordinator and f[1]=='await_release':release.publish(String(data='|'.join([f[0]]+f[2:])))
 if f[1]=='finished':action_live=None
n.create_subscription(String,'/scan/recovery_action_state',action,20)
root=Path(__file__).resolve().parents[2];cfg=root/'legbot_bringup/config/scan.yaml'
logs=[];processes=[];x=y=yaw=0.;last=time.monotonic();last_cloud=0.;last_body=0.;last_enable=0.;observe=True;blocked=False

def start(cmd):
 if hierarchical and cmd[0]==sys.argv[1]:cmd+=['-p','hierarchical_execution:=true']
 if hierarchical and len(cmd)>1 and cmd[1].endswith('/go2_demo_sequencer'):cmd+=['-r','/exploration/task_active:=/scan/task_active']
 if hierarchical and cmd[0]==sys.argv[2]:
  import runpy
  topics=runpy.run_path(str(root/'legbot_scan_bringup/launch/scan.launch.py'))['EXECUTOR_TOPICS']
  for name in topics:cmd+=['-r',f'/scan/{name}:=/scan/executor/{name}']
  cmd+=['-r','/initial_path:=/scan/executor/unused_initial_path']
 log=tempfile.TemporaryFile(mode='w+');logs.append(log);processes.append(subprocess.Popen(cmd,stdout=log,stderr=log,start_new_session=True))
def tick():
 global x,y,yaw,last,last_cloud,last_body,last_enable
 assert all(p.poll() is None for p in processes),'child exited'
 now=time.monotonic();dt=min(.025,now-last);last=now
 if commands:
  c=commands[-1][1];x+=(math.cos(yaw)*c.linear.x-math.sin(yaw)*c.linear.y)*dt;y+=(math.sin(yaw)*c.linear.x+math.cos(yaw)*c.linear.y)*dt;yaw+=c.angular.z*dt
 m=Odometry();m.header.frame_id='map';m.header.stamp=n.get_clock().now().to_msg();m.child_frame_id='base';m.pose.pose.position=Point(x=x,y=y,z=.35);m.pose.pose.orientation.z=math.sin(yaw/2);m.pose.pose.orientation.w=math.cos(yaw/2)
 if now-last_body>=.01:
  last_body=now;body.publish(m);joint.publish(JointState(name=['j']*12,position=[0.]*12))
 if observe and now-last_cloud>.08:
  pts=[(3.,2.,.35)]*3 if not blocked else [(x,y,.35)]*3
  # Native SCAN uses ExactTime: every synthetic cloud needs its paired pose.
  body.publish(m);last_body=now
  cloud.publish(point_cloud2.create_cloud_xyz32(m.header,pts));last_cloud=now
 if action_live and not real_coordinator and now-last_enable>=.02:
  last_enable=now;enable.publish(String(data=action_live))
 rclpy.spin_once(n,timeout_sec=.008)
def wait(fn,timeout=12):
 end=time.monotonic()+timeout
 while not fn() and time.monotonic()<end:tick()
 assert fn(),('timeout',phases[-4:],[(r.request_id,r.reason) for r in results],actions[-5:],failures[-4:])
def pump(seconds):
 end=time.monotonic()+seconds
 while time.monotonic()<end:tick()
def request(headings,parent=0):
 r=ObservationRequest();r.xy_tolerance=.15;r.header.frame_id='map';r.header.stamp=n.get_clock().now().to_msg();r.request_id=r.header.stamp.sec*10**9+r.header.stamp.nanosec;r.parent_goal_stamp_ns=parent;r.purpose='regression';r.headings=headings;r.dwell=.12;r.timeout=18.;return r
def result(r):return next((v for v in results if v.request_id==r.request_id),None)
try:
 start([sys.argv[1],'--ros-args','--params-file',str(cfg),'-p','body_pose_topic:=/obs/body','-p','grid_map.frame_id:=map','-p','fsm.navi_mode:=1','-p','fsm.planning_horizon:=3.0','-p','observation.timeout:=20.0','-p','fsm.max_replan_fail_count:=200','-r','/planning/bspline:=/scan/planning/bspline','-r','/planning/go2_execution_frozen:=/scan/planning/execution_frozen','-r','/grid_map/body_pose:=/obs/body','-r','/grid_map/sensor_pose:=/obs/body','-r','/grid_map/cloud:=/obs/cloud'])
 start([sys.argv[2],'--ros-args','--params-file',str(cfg),'-p','body_pose_topic:=/obs/body','-p','normal_stop_stable_seconds:=0.12','-p','handoff_timeout:=2.0'])
 if real_coordinator:
  start([sys.executable,str(root/'legbot_bringup/scripts/go2_demo_sequencer'),'--ros-args','-p','odom_topic:=/obs/body','-p','cloud_topic:=/obs/cloud','-p','crouch_wait_seconds:=0.02','-p','stand_wait_seconds:=0.02','-p','mode_pulse_seconds:=0.1','-p','handoff_timeout:=2.0'])
  wait(lambda:ready and ready[-1].data,15)
 wait(lambda:requests.get_subscription_count()>0 and states and states[-1].stopped,15);pump(.3)
 if hierarchical:
  for topic in ['/scan/goal_request','/scan/recovery_turn_request','/scan/recovery_reverse_request']:
   assert {x.node_name for x in n.get_subscriptions_info_by_topic(topic)}=={'scan_planner_node'},topic
  assert {x.node_name for x in n.get_publishers_info_by_topic('/cmd_vel')}=={'scan_go2_cmd_adapter'}
  reverse=n.create_publisher(String,'/scan/recovery_reverse_request',10)
  pump(.2);identity=n.get_clock().now().nanoseconds
  reverse.publish(String(data=f'{identity}|{x}|{y}|{x}|{y+.25}|{yaw}|shift|xy_tolerance=0.15'))
  wait(lambda:any(a.startswith(str(identity)+'|finished') for a in actions),15)
  assert not failures,failures
  wait(lambda:states[-1].stopped,2) # Independent result/state DDS topics can arrive in either order.
  assert abs(y-.25)<=.15,(x,y)
  print('PASS public requests reach SCAN only; adapter alone publishes cmd_vel; smooth lateral recovery completes before observation',flush=True)
  identity=n.get_clock().now().nanoseconds
  reverse.publish(String(data=f'{identity}|{x}|{y}|{x-.25*math.cos(yaw)}|{y-.25*math.sin(yaw)}|{yaw}'))
  wait(lambda:any(a.startswith(str(identity)+'|finished') for a in actions),15)
  assert not failures,failures
  wait(lambda:states[-1].stopped,2)
  print('PASS straight reverse uses the same smooth generator and physical-stop handoff',flush=True)
  choose=n.create_client(ChooseLocalEscape,'/scan/choose_local_escape');wait(choose.service_is_ready)
  req=ChooseLocalEscape.Request();req.xy_tolerance=.15;req.origin.header.frame_id='map';req.origin.header.stamp=n.get_clock().now().to_msg()
  req.origin.pose=states[-1].pose
  selected=choose.call_async(req);wait(selected.done,4)
  assert selected.result().success,selected.result()
  target=selected.result().target;identity=n.get_clock().now().nanoseconds
  escape=n.create_publisher(String,'/scan/recovery_escape_request',10);pump(.1)
  p=req.origin.pose.position
  escape.publish(String(data=f'{identity}|{p.x}|{p.y}|{target.x}|{target.y}|{yaw}|shift|xy_tolerance=0.15'))
  wait(lambda:any(a.startswith(str(identity)+'|finished') for a in actions),15)
  wait(lambda:states[-1].stopped,2)
  assert not failures,failures
  print('PASS empty high-level recovery -> SCAN-generated exit/certificate -> private adapter -> stopped receipt; no PCT node',flush=True)
 r=request([.18,-.18,0.]);requests.publish(r)
 wait(lambda:action_live is not None)
 queued=GoalRequest();queued.target.header.frame_id='map';queued.target.header.stamp=n.get_clock().now().to_msg();queued.target.pose.position=Point(x=x,y=y,z=.35);queued.target.pose.orientation.w=1.;queued.goal_id=90;queued.attempt_id=1
 goals.publish(queued);pump(.15);assert not admitted,'queued goal stole observation ownership'
 busy=request([.1]);requests.publish(busy);wait(lambda:result(busy) is not None)
 assert result(busy).reason=='observation_busy'
 wait(lambda:result(r) is not None,20)
 assert result(r).success and result(r).fresh_observation and result(r).views_completed==3,result(r)
 assert not failures,failures
 wait(lambda:len(admitted)==1 and states[-1].stopped)
 pump(.4)
 # Duplicate requests return cached receipt without repeating actions.
 count=len([a for a in actions if '|finished' in a]);requests.publish(r);pump(.3)
 assert len([a for a in actions if '|finished' in a])==count
 print('PASS external three-view sweep without PCT; measured-stop serial barriers; idempotent request',flush=True)
 r2=request([yaw+.45]);requests.publish(r2);wait(lambda:action_live is not None)
 cancel.publish(String(data=str(r2.request_id)));wait(lambda:result(r2) is not None)
 assert not result(r2).success and states[-1].stopped,result(r2)
 print('PASS cancel drains rotation and releases before final result',flush=True)
 # A live navigation task can be suspended with no false arrival/failure,
 # then continue under the original goal stamp from a new measured boundary.
 g=GoalRequest();g.target.header.frame_id='map';g.target.header.stamp=n.get_clock().now().to_msg();g.target.pose.position=Point(x=x+3.,y=y,z=.35);g.target.pose.orientation.w=1.;g.goal_id=91;g.attempt_id=1;parent=g.target.header.stamp.sec*10**9+g.target.header.stamp.nanosec;goals.publish(g)
 wait(lambda:admitted and states[-1].goal_stamp_ns==parent and any(abs(c.linear.x)>.03 for _,c in commands[-20:]),15)
 r3=request([yaw+.15,yaw],parent);requests.publish(r3)
 wait(lambda:result(r3) is not None,20)
 assert result(r3).success and str(parent) in suspended and str(parent) in resumed,(result(r3),suspended,resumed)
 assert not any(f.startswith(str(parent)+'|') for f in failures),failures
 wait(lambda:any(abs(c.linear.x)>.02 for _,c in commands[-15:]),12)
 print('PASS active navigation pauses, scans after real stop and resumes original task without a failure',flush=True)
 if hierarchical:
  fail=n.create_publisher(String,'/scan/goal_plan_failed',10);pump(.1)
  began=len(states);fail.publish(String(data=str(parent)+'|cancelled'))
  wait(lambda:str(parent) in released and states[-1].stopped,10)
  assert failures.count(str(parent)+'|cancelled')==1,failures
  for a,b in zip(states[began:],states[began+1:]):
   dt=(b.header.stamp.sec-a.header.stamp.sec)+(b.header.stamp.nanosec-a.header.stamp.nanosec)*1e-9
   if dt>0.:assert math.hypot(b.acceleration.linear.x-a.acceleration.linear.x,b.acceleration.linear.y-a.acceleration.linear.y)<=dt+.004
  print('PASS public navigation cancel relays once, drains PVA, and releases only at physical stop',flush=True)
except Exception:
 for log in logs:log.seek(0);print(log.read()[-9000:])
 raise
finally:
 for p in processes:
  if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
 for p in processes:
  try:p.wait(timeout=5)
  except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
 n.destroy_node();rclpy.shutdown()
