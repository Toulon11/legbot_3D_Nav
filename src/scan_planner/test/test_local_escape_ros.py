#!/usr/bin/python3
"""Real SCAN map/service: margin exit, admission lease, and live map cancel.
Fixed poses verify ownership/safety protocol, not physical GO2 locomotion.
"""
import os,signal,subprocess,sys,tempfile,time
from pathlib import Path
os.environ['ROS_DOMAIN_ID']=str(150+os.getpid()%35)
os.environ['ROS_LOG_DIR']=tempfile.mkdtemp(prefix='scan_escape_test_')
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_msgs.msg import Header,String
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from scan_planner.srv import ChooseLocalEscape

def main():
 rclpy.init();n=rclpy.create_node('scan_escape_test')
 odom=n.create_publisher(Odometry,'/escape/odom',20)
 cloud=n.create_publisher(PointCloud2,'/escape/cloud',20)
 action=n.create_publisher(String,'/scan/recovery_escape_request',10)
 result=n.create_publisher(String,'/scan/recovery_reverse_result',10)
 admitted=[];canceled=[];failed=[];maps=[]
 n.create_subscription(PointCloud2,'/grid_map/occupancy',maps.append,10)
 n.create_subscription(String,'/scan/recovery_reverse_request',lambda m:admitted.append(m.data),10)
 n.create_subscription(String,'/scan/recovery_action_cancel',lambda m:canceled.append(m.data),10)
 n.create_subscription(String,'/scan/goal_plan_failed',lambda m:failed.append(m.data),10)
 client=n.create_client(ChooseLocalEscape,'/scan/choose_local_escape')
 cfg=Path(__file__).resolve().parents[2]/'legbot_bringup/config/scan.yaml'
 log=tempfile.TemporaryFile(mode='w+')
 proc=subprocess.Popen([sys.argv[1],'--ros-args','--params-file',str(cfg),
  '-p','body_pose_topic:=/escape/odom','-p','grid_map.frame_id:=map',
  '-p','grid_map.lidar_horizontal_fov_deg:=360.0','-p','grid_map.lidar_clear_outside_fov:=false',
  '-p','fsm.navi_mode:=1','-p','recovery.proposal_lease:=0.5','-r','/grid_map/cloud:=/escape/cloud',
  '-r','/grid_map/body_pose:=/escape/odom','-r','/grid_map/sensor_pose:=/escape/odom'],
  stdout=log,stderr=log,start_new_session=True)
 position=Point(x=.25,y=.05,z=1.05)
 points=[(.05,j*.1,k*.1+.05) for j in range(-4,5) for k in range(8,13)]
 def pump(seconds,observe=True):
  until=time.monotonic()+seconds
  while time.monotonic()<until:
   assert proc.poll() is None,'SCAN exited'
   m=Odometry();m.header.frame_id='map';m.header.stamp=n.get_clock().now().to_msg();m.pose.pose.position=position;m.pose.pose.orientation.w=1.
   odom.publish(m)
   if observe:cloud.publish(point_cloud2.create_cloud_xyz32(m.header,points*3))
   rclpy.spin_once(n,timeout_sec=.01)
 def wait(fn,timeout=5.):
  until=time.monotonic()+timeout
  while not fn() and time.monotonic()<until:pump(.02)
  assert fn(),f'timeout admitted={admitted}, failed={failed}, canceled={canceled}, map={list(point_cloud2.read_points(maps[-1],field_names=("x","y","z"))) if maps else []}'
 def select(automatic=False):
  req=ChooseLocalEscape.Request();req.xy_tolerance=.15;req.origin.header.frame_id='map';req.origin.pose.position=position;req.origin.pose.orientation.w=1.
  req.terrain_version=17
  req.candidates=[] if automatic else [Point(x=-.25,y=.05,z=1.05),Point(x=.75,y=.05,z=1.05)]
  f=client.call_async(req);wait(f.done);return f.result()
 try:
  wait(lambda:client.service_is_ready() and odom.get_subscription_count()>0,12.)
  wait(lambda:bool(maps) and maps[-1].width>0,5.)
  pump(.2)
  auto=select(True);assert auto.success and auto.target.x>.6,(auto.success,auto.reason,auto.target)
  assert abs(((auto.target.x-position.x)**2+(auto.target.y-position.y)**2)**.5-.6)<1e-6,'automatic exit needlessly spent budget on tiny moves'
  print('PASS empty candidates asks SCAN to generate a bounded local exit without PCT',flush=True)
  r=select();assert r.success and r.target.x>.6,(r.success,r.reason,r.target,list(point_cloud2.read_points(maps[-1],field_names=('x','y','z')))[:20])
  # The request across the raw wall was rejected; retreat away was selected.
  action.publish(String(data='101|0.25|0.05|0.75|0.05|0|shift|xy_tolerance=0.15'))
  wait(lambda:bool(admitted));assert admitted[-1].startswith('101|')
  action.publish(String(data='101|0.25|0.05|0.75|0.05|0|shift|xy_tolerance=0.15'));pump(.1)
  assert len(admitted)==1 and not failed,'duplicate request restarted or failed the active escape'
  # A completion for a different task cannot release this action.
  result.publish(String(data='999|succeeded'));pump(.1)
  r=select();assert not r.success and r.reason=='scan_escape_active',r
  # A newly observed obstacle on the remaining corridor must cancel exactly 101.
  points +=[(.55,j*.1,k*.1+.05) for j in range(-4,5) for k in range(8,13)]
  wait(lambda:bool(maps) and any(float(p[0])>.4 for p in point_cloud2.read_points(maps[-1],field_names=('x','y','z'))))
  wait(lambda:any(m.startswith('101|') for m in canceled))
  # Restore freshness checks even when pose continues updating.
  pump(1.2,observe=False)
  req=ChooseLocalEscape.Request();req.xy_tolerance=.15;req.origin.header.frame_id='map';req.origin.pose.position=position;req.origin.pose.orientation.w=1.
  req.candidates=[Point(x=.75,y=.05,z=1.05)]
  f=client.call_async(req)
  until=time.monotonic()+2.
  while not f.done() and time.monotonic()<until:pump(.02,observe=False)
  assert f.done() and not f.result().success and 'stale' in f.result().reason,f.result()
  # Expired or missing proposals never reach the motion executor.
  action.publish(String(data='102|0.25|0.05|0.75|0.05|0|shift|xy_tolerance=0.15'));pump(.2)
  assert any(m.startswith('102|') for m in failed) and not any(m.startswith('102|') for m in admitted)
  # Also verify a once-valid proposal really expires before execution.
  position=Point(x=1.25,y=.05,z=1.05);pump(.3)
  req.origin.pose.position=position;req.candidates=[Point(x=1.75,y=.05,z=1.05)]
  f=client.call_async(req);wait(f.done);assert f.result().success,f.result()
  pump(.7)
  action.publish(String(data='103|1.25|0.05|1.75|0.05|0|shift|xy_tolerance=0.15'));pump(.2)
  assert any(m.startswith('103|') for m in failed) and not any(m.startswith('103|') for m in admitted)
  print('PASS SCAN chooses monotonic margin exit, rejects raw-wall crossing, binds action identity, cancels on new obstacle, rejects stale/expired requests')
 finally:
  os.killpg(proc.pid,signal.SIGTERM)
  try:proc.wait(timeout=3.)
  except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
  if sys.exc_info()[0]:log.seek(0);print(log.read()[-12000:])
  n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
