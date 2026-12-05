#!/usr/bin/python3
"""Lost first mode pulse cannot release navigation while still crouched."""
import os,sys,time,json,math,tempfile,subprocess,signal
from pathlib import Path
os.environ['ROS_DOMAIN_ID']=str(150+os.getpid()%70)
os.environ['ROS_LOG_DIR']=tempfile.mkdtemp(prefix='startup_posture_')
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import Int32,String,Bool
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState,PointCloud2
from controller_manager_msgs.srv import ListControllers
from controller_manager_msgs.msg import ControllerState
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.msg import ParameterValue,ParameterType
rclpy.init();node=rclpy.create_node('startup_posture_fixture')
names=[f'{leg}_{joint}_joint' for leg in ('FL','FR','RL','RR') for joint in ('hip','thigh','calf')]
stand=[.1,.8,-1.5,-.1,.8,-1.5,.1,1.,-1.5,-.1,1.,-1.5]
down=[.01,1.27,-2.7,-.01,1.27,-2.7,.3,1.31,-2.7,-.3,1.31,-2.7]
def controllers(req,res):res.controller=[ControllerState(name='rl_quadruped_controller',state='active')];return res
node.create_service(ListControllers,'/controller_manager/list_controllers',controllers)
def targets(req,res):
 assert req.names==['joints','stand_pos','down_pos']
 res.values=[ParameterValue(type=ParameterType.PARAMETER_STRING_ARRAY,string_array_value=names)]+[ParameterValue(type=ParameterType.PARAMETER_DOUBLE_ARRAY,double_array_value=v) for v in (stand,down)];return res
node.create_service(GetParameters,'/rl_quadruped_controller/get_parameters',targets)
q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
ready=[];states=[];pulses=[];last_mode=-1.;permit_stand=True;standing=False
node.create_subscription(Bool,'/go2/demo_ready',lambda m:ready.append((m.data,standing)),q)
node.create_subscription(String,'/go2/execution_state',lambda m:states.append(json.loads(m.data)),q)
def mode(m):
 global last_mode,standing
 now=time.monotonic()
 if now-last_mode>.16:pulses.append(now)
 last_mode=now
 # Simulate the original failure: first pulse has no effect; second merely
 # reaches crouch. Only the explicit bounded third request can stand up.
 if permit_stand and len(pulses)>=3:standing=True
node.create_subscription(Int32,'/go2/control_mode',mode,20)
joints=node.create_publisher(JointState,'/joint_states',20)
body=node.create_publisher(Odometry,'/test/body',20);cloud=node.create_publisher(PointCloud2,'/test/cloud',20)
exe=Path(__file__).resolve().parents[1]/'scripts/go2_demo_sequencer'
def pump(seconds):
 end=time.monotonic()+seconds
 while time.monotonic()<end:
  stamp=node.get_clock().now().to_msg()
  j=JointState();j.header.stamp=stamp;j.name=names;j.position=stand if standing else down;joints.publish(j)
  o=Odometry();o.header.stamp=stamp;o.header.frame_id='map';o.pose.pose.orientation.w=1.;o.pose.pose.position.z=.31 if standing else .068;body.publish(o)
  p=PointCloud2();p.header.stamp=stamp;p.header.frame_id='map';p.width=p.height=1;cloud.publish(p)
  rclpy.spin_once(node,timeout_sec=.01)
def launch():
 log=tempfile.TemporaryFile(mode='w+')
 p=subprocess.Popen([sys.executable,str(exe),'--ros-args','-p','startup_verify_posture:=true','-p','startup_retry_limit:=2','-p','odom_topic:=/test/body','-p','cloud_topic:=/test/cloud','-p','crouch_wait_seconds:=0.2','-p','stand_wait_seconds:=0.2','-p','mode_pulse_seconds:=0.1'],stdout=log,stderr=log,start_new_session=True)
 return p,log
def stop(p,log):
 os.killpg(p.pid,signal.SIGINT)
 try:p.wait(timeout=3)
 except subprocess.TimeoutExpired:p.kill();p.wait()
 log.seek(0);print(log.read());log.close()
p,log=launch()
try:
 end=time.monotonic()+8
 while not ready and time.monotonic()<end:pump(.1)
 assert any(v for v,_ in ready),(states[-3:],pulses)
 assert all(not v or was_standing for v,was_standing in ready),'crouched body released navigation'
 assert len(pulses)==3 and max(s['startup_retries'] for s in states)==1,(pulses,states[-1:])
finally:stop(p,log)
# All mode requests ineffective: exhaust bounded retries, never falsely ready.
ready.clear();states.clear();pulses.clear();last_mode=-1.;permit_stand=False;standing=False
p,log=launch()
try:
 pump(4.)
 assert not any(v for v,_ in ready),(ready,states[-1:])
 assert len(pulses)==4 and max(s['startup_retries'] for s in states)==2,(len(pulses),states[-1:])
 assert states[-1]['state']=='stand_wait'
 print('PASS lost startup mode retries only from measured crouch; exhausted retries never authorize navigation')
finally:stop(p,log);node.destroy_node();rclpy.shutdown()
