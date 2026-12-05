#!/usr/bin/python3
"""Actual executor and mode coordinator; synthetic joint/body feedback, no motors.

Exercise exact published-zero arrival, one RL session, queued navigation
and rotation, and initial navigation activation without motors.
"""
import json,math,os,signal,subprocess,sys,tempfile,time
from pathlib import Path
os.environ['ROS_DOMAIN_ID']=str(150+os.getpid()%60)
os.environ['ROS_LOG_DIR']=tempfile.mkdtemp(prefix='arrival_keep_rl_ros_')
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy
from controller_manager_msgs.srv import ListControllers
from controller_manager_msgs.msg import ControllerState
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.msg import ParameterValue,ParameterType
from geometry_msgs.msg import Point,PoseStamped,Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState,PointCloud2
from std_msgs.msg import Bool,Int32,String
from scan_planner.msg import GoalRequest,Bspline

def main():
    root=Path(__file__).resolve().parents[2];adapter=sys.argv[1]
    rclpy.init();node=rclpy.create_node('arrival_keep_rl_fixture')
    names=['joint%d'%i for i in range(12)];stand=[.1,.8,-1.5]*4;down=[0.,1.3,-2.7]*4
    def controllers(_,res):
        res.controller=[ControllerState(name='rl_quadruped_controller',state='active')];return res
    def targets(req,res):
        assert req.names==['joints','stand_pos','down_pos']
        res.values=[ParameterValue(type=ParameterType.PARAMETER_STRING_ARRAY,string_array_value=names)]+[
            ParameterValue(type=ParameterType.PARAMETER_DOUBLE_ARRAY,double_array_value=v) for v in (stand,down)]
        return res
    node.create_service(ListControllers,'/controller_manager/list_controllers',controllers)
    node.create_service(GetParameters,'/rl_quadruped_controller/get_parameters',targets)
    q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pubs={k:node.create_publisher(cls,t,10) for k,cls,t in (
        ('goal',GoalRequest,'/scan/goal_request'),('spline',Bspline,'/scan/planning/bspline'),
        ('body',Odometry,'/stand_test/body'),('cloud',PointCloud2,'/stand_test/cloud'),
        ('joint',JointState,'/joint_states'),('turn',String,'/scan/recovery_turn_request') )}
    active=node.create_publisher(Bool,'/exploration/task_active',q)
    out={k:[] for k in ('cmd','ready','admitted','completed','status','failure','mode','activation','actions')}
    for k,cls,t,profile in (
        ('cmd',Twist,'/cmd_vel',100),('ready',Bool,'/go2/demo_ready',q),
        ('admitted',GoalRequest,'/scan/navigation_admitted',10),
        ('completed',PoseStamped,'/scan/goal_completed',10),
        ('status',String,'/scan/normal_stop_status',10),
        ('failure',String,'/scan/goal_plan_failed',10),('mode',Int32,'/go2/control_mode',10),
        ('activation',String,'/scan/navigation_activation',10),
        ('actions',String,'/scan/recovery_action_state',10)):
        node.create_subscription(cls,t,lambda m,k=k:out[k].append((time.monotonic(),m)),profile)
    processes=[];logs=[];x=yaw=0.;allow_stand=True;replay_joint=False;joint_stamp=None
    rl_active=False;last_mode_index=0;last_tick=time.monotonic();last_command=Twist();task_active=True
    def tick():
        nonlocal yaw,rl_active,last_mode_index,last_tick,last_command,joint_stamp
        assert all(p.poll() is None for p in processes),'child exited'
        now=time.monotonic();dt=min(.03,now-last_tick);last_tick=now
        for _,m in out['mode'][last_mode_index:]:
            if m.data==3:rl_active=True
            elif m.data==2:rl_active=False
        last_mode_index=len(out['mode'])
        if out['cmd']:last_command=out['cmd'][-1][1]
        yaw+=last_command.angular.z*dt
        stamp=node.get_clock().now().to_msg()
        o=Odometry();o.header.stamp=stamp;o.header.frame_id='map';o.pose.pose.position=Point(x=x,z=.32)
        o.pose.pose.orientation.z=math.sin(yaw/2);o.pose.pose.orientation.w=math.cos(yaw/2)
        pubs['body'].publish(o)
        if joint_stamp is None or not replay_joint:joint_stamp=stamp
        joints=JointState();joints.header.stamp=joint_stamp;joints.name=names
        joints.position=[v+(.30 if rl_active or not allow_stand else 0.) for v in stand]
        pubs['joint'].publish(joints)
        cloud=PointCloud2();cloud.header=o.header;cloud.width=cloud.height=1;pubs['cloud'].publish(cloud)
        active.publish(Bool(data=task_active))
        rclpy.spin_once(node,timeout_sec=.008)
    def pump(seconds=.1,until=None,timeout=12.):
        end=time.monotonic()+(timeout if until else seconds)
        while time.monotonic()<end:
            tick()
            if until and until():return
        if until:raise AssertionError('timeout '+repr({k:[getattr(m,'data',None) for _,m in v[-4:]] for k,v in out.items() if k!='cmd'}))
    def start(timeout=4.):
        nonlocal x,yaw,allow_stand,replay_joint,joint_stamp,rl_active,last_mode_index,last_tick
        x=yaw=0.;allow_stand=True;replay_joint=False;joint_stamp=None;rl_active=False;last_mode_index=0;last_tick=time.monotonic()
        for values in out.values():values.clear()
        cmds=[
            [adapter,'--ros-args','--params-file',str(root/'legbot_bringup/config/scan.yaml'),
             '-p','body_pose_topic:=/stand_test/body','-p','navigation_activation_required:=true',
             '-p','normal_stop_stable_seconds:=2.0','-p','normal_stop_timeout:=3.0'],
            [sys.executable,str(root/'legbot_bringup/scripts/go2_demo_sequencer'),'--ros-args',
             '-p','startup_verify_posture:=true','-p','odom_topic:=/stand_test/body','-p','cloud_topic:=/stand_test/cloud',
             '-p','stand_wait_seconds:=0.02','-p','crouch_wait_seconds:=0.02','-p','mode_pulse_seconds:=0.10',
             '-p','stand_stable_seconds:=0.15','-p','stand_motion_window:=0.08']]
        for cmd in cmds:
            log=tempfile.TemporaryFile(mode='w+');logs.append(log)
            processes.append(subprocess.Popen(cmd,stdout=log,stderr=log,start_new_session=True))
        pump(until=lambda:any(m.data for _,m in out['ready']))
    def close():
        for p in processes:
            if p.poll() is None:
                os.killpg(p.pid,signal.SIGINT)
                try:p.wait(timeout=3)
                except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
        processes.clear()
        for log in logs:log.close()
        logs.clear()
    def goal(target):
        g=GoalRequest();g.target.header.frame_id='map';g.target.header.stamp=node.get_clock().now().to_msg()
        g.target.pose.position=Point(x=target,z=.32);g.target.pose.orientation.w=1.
        g.has_xy_tolerance=True;g.xy_tolerance=.25
        pubs['goal'].publish(g);return g.target.header.stamp.sec*10**9+g.target.header.stamp.nanosec
    def spline(start,target):
        b=Bspline(order=3,traj_id=1,start_time=node.get_clock().now().to_msg(),knots=[0.]*4+[8.]*4)
        b.pos_pts=[Point(x=start+(target-start)*f,z=.32) for f in (0.,.3,.7,1.)]
        pubs['spline'].publish(b)
    def completed(parent):
        return any(m.header.stamp.sec*10**9+m.header.stamp.nanosec==parent for _,m in out['completed'])
    def zero(cmd):
        return all(v==0. for v in (cmd.linear.x,cmd.linear.y,cmd.linear.z,
                                  cmd.angular.x,cmd.angular.y,cmd.angular.z))
    def status(parent,state):
        return any(json.loads(m.data).get('stamp_ns')==parent and json.loads(m.data)['state']==state
                   for _,m in out['status'])
    def assert_zero_receipt(parent):
        at=next(t for t,m in out['completed'] if m.header.stamp.sec*10**9+m.header.stamp.nanosec==parent)
        before=[m for t,m in out['cmd'] if t<=at]
        assert before and zero(before[-1]),'arrival was not preceded by an exactly zero published Twist'
        assert sum(m.header.stamp.sec*10**9+m.header.stamp.nanosec==parent for _,m in out['completed'])==1
        return at
    try:
        start();first=goal(1.)
        pump(until=lambda:len(out['admitted'])==1)
        mark=time.monotonic();spline(0.,1.)
        pump(until=lambda:any(t>=mark and math.hypot(m.linear.x,m.linear.y)>.12 for t,m in out['cmd']))
        activation=next(t for t,m in out['activation'] if m.data==str(first))
        assert not any(mark<=t<activation and not zero(m) for t,m in out['cmd'])
        rl_pulses=sum(m.data==3 for _,m in out['mode'])
        # Joint targets intentionally never match fixed stand after RL starts.
        # A long physical dwell must not become a final-arrival condition.
        replay_joint=True;allow_stand=False;x=1.
        pump(until=lambda:status(first,'stopping'))
        second=goal(1.6)
        pump(.05)
        assert len(out['admitted'])==1,'new task admitted before previous command reached zero'
        pump(until=lambda:completed(first))
        at=assert_zero_receipt(first)
        pump(until=lambda:len(out['admitted'])==2)
        assert out['admitted'][1][0]>=at-.03
        mark=time.monotonic();spline(1.,1.6)
        pump(until=lambda:any(t>=mark and math.hypot(m.linear.x,m.linear.y)>.01 for t,m in out['cmd']))
        assert sum(m.data==3 for _,m in out['mode'])==rl_pulses,'next path restarted the RL policy'
        assert not any(t>=activation and m.data==2 for t,m in out['mode']),'arrival entered FixedStand'
        x=1.6
        pump(until=lambda:status(second,'stopping'))
        turn_id=node.get_clock().now().nanoseconds
        pubs['turn'].publish(String(data=f'{turn_id}|0.2'))
        pump(until=lambda:completed(second))
        at=assert_zero_receipt(second)
        pump(until=lambda:any(m.data.startswith(str(turn_id)+'|accepted') for _,m in out['actions']))
        accepted=next(t for t,m in out['actions'] if m.data.startswith(str(turn_id)+'|accepted'))
        assert accepted>=at-.03,'observation overlapped navigation'
        pump(until=lambda:any(m.data.startswith(str(turn_id)+'|finished') for _,m in out['actions']))
        assert not out['failure'],[m.data for _,m in out['failure']]
        # Task-end idle also retains RL, even beyond the old stand delay.
        task_active=False;pump(1.8)
        assert not any(t>=activation and m.data==2 for t,m in out['mode'])
        assert sum(m.data==3 for _,m in out['mode'])==rl_pulses
        print('PASS exact zero before final receipt, stale joints ignored, queued path and rotation, one uninterrupted RL session')
    except Exception:
        for log in logs:
            log.seek(0);print(log.read()[-7000:])
        raise
    finally:
        close();node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
