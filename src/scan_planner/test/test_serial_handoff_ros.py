#!/usr/bin/python3
"""Real executor/coordinator: continuous stop, then exclusive rotation.

An isolated ROS domain; no Gazebo, motors or production command connection.
"""
import copy,json,math,os,signal,subprocess,sys,tempfile,time
from pathlib import Path
os.environ['ROS_DOMAIN_ID']=str(150+os.getpid()%35)
os.environ['ROS_LOG_DIR']=tempfile.mkdtemp(prefix='serial_handoff_')
import rclpy
from controller_manager_msgs.srv import ListControllers
from controller_manager_msgs.msg import ControllerState
from geometry_msgs.msg import Point,PoseStamped,Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState,PointCloud2
from std_msgs.msg import String,Bool
from scan_planner.msg import GoalRequest,Bspline
from rclpy.qos import QoSProfile,DurabilityPolicy


def main():
    root=Path(__file__).resolve().parents[2];adapter=sys.argv[1]
    rclpy.init();node=rclpy.create_node('serial_handoff_test');q=QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    def controller(_req,res):
        res.controller=[ControllerState(name='rl_quadruped_controller',state='active')];return res
    node.create_service(ListControllers,'/controller_manager/list_controllers',controller)
    pubs={k:node.create_publisher(cls,t,10) for k,cls,t in (
        ('goal',GoalRequest,'/scan/goal_request'),('turn',String,'/scan/recovery_turn_request'),
        ('completed',PoseStamped,'/scan/goal_completed'),('bspline',Bspline,'/scan/planning/bspline'),
        ('enable',String,'/scan/recovery_action_enabled'),('release',String,'/scan/action_release_permit'),
        ('odom',Odometry,'/test/body'),('joint',JointState,'/joint_states'),('cloud',PointCloud2,'/test/cloud'))}
    out={k:[] for k in ('cmd','ready','admitted','released','enable','state','turn','failure','exec')}
    for k,cls,t,profile in (
        ('cmd',Twist,'/cmd_vel',100),('ready',Bool,'/go2/demo_ready',q),
        ('admitted',GoalRequest,'/scan/navigation_admitted',10),('released',String,'/scan/navigation_released',10),
        ('enable',String,'/scan/recovery_action_enabled',10),('state',String,'/scan/recovery_action_state',10),
        ('turn',String,'/scan/recovery_turn_result',10),('failure',String,'/scan/goal_plan_failed',10),
        ('exec',String,'/go2/execution_state',q)):
        node.create_subscription(cls,t,lambda m,k=k:out[k].append((time.monotonic(),m)),profile)
    logs=[];processes=[];x=yaw=0.;moving=False;simulate=False;last=time.monotonic()
    def start(cmd):
        log=tempfile.TemporaryFile(mode='w+');logs.append(log);processes.append(subprocess.Popen(cmd,stdout=log,stderr=log,start_new_session=True))
    def pump(seconds=0.,until=None,timeout=5.):
        nonlocal last,yaw
        end=time.monotonic()+(timeout if until else seconds)
        while time.monotonic()<end:
            assert all(p.poll() is None for p in processes),'node exited'
            now=time.monotonic();dt=min(.03,now-last);last=now
            if simulate and out['cmd']:yaw+=out['cmd'][-1][1].angular.z*dt
            m=Odometry();m.header.frame_id='map';m.header.stamp=node.get_clock().now().to_msg()
            m.pose.pose.position.x=x+.06*math.sin(10*now) if moving else x;m.pose.pose.position.z=.32
            m.pose.pose.orientation.z=math.sin(yaw/2);m.pose.pose.orientation.w=math.cos(yaw/2)
            pubs['odom'].publish(m);pubs['joint'].publish(JointState(name=['j']*12,position=[0.]*12))
            c=PointCloud2();c.header=m.header;c.width=c.height=1;pubs['cloud'].publish(c)
            rclpy.spin_once(node,timeout_sec=.01)
            if until and until():return
        if until:raise AssertionError('timeout '+str({k:[getattr(m,'data',None) for _,m in v[-3:]] for k,v in out.items() if k!='cmd'}))
    def ns(stamp):return stamp.sec*10**9+stamp.nanosec
    def goal():
        g=GoalRequest();g.target.header.frame_id='map';g.target.header.stamp=node.get_clock().now().to_msg()
        g.target.pose.position=Point(x=3.,z=.32);g.target.pose.orientation.w=1.;g.goal_id=41;g.attempt_id=3;return g
    def has(k,text):return any(getattr(m,'data',None)==text for _,m in out[k])
    def nonzero_since(at):return any(t>=at and abs(m.linear.x)+abs(m.linear.y)+abs(m.angular.z)>1e-7 for t,m in out['cmd'])
    try:
        start([adapter,'--ros-args','-p','body_pose_topic:=/test/body','-p','handoff_timeout:=1.5','--params-file',str(root/'legbot_bringup/config/scan.yaml')])
        start([sys.executable,str(root/'legbot_bringup/scripts/go2_demo_sequencer'),'--ros-args',
            '-p','odom_topic:=/test/body','-p','cloud_topic:=/test/cloud','-p','crouch_wait_seconds:=0.02',
            '-p','stand_wait_seconds:=0.02','-p','mode_pulse_seconds:=0.1','-p','handoff_timeout:=1.5'])
        pump(until=lambda:any(m.data for _,m in out['ready']))
        g=goal();parent=ns(g.target.header.stamp);pubs['goal'].publish(g)
        pump(until=lambda:len(out['admitted'])==1)
        b=Bspline(order=3,traj_id=1,start_time=node.get_clock().now().to_msg(),knots=[0.]*4+[10.]*4)
        b.pos_pts=[Point(x=float(i),z=.32) for i in range(4)];pubs['bspline'].publish(b);pump(.25)
        action=ns(node.get_clock().now().to_msg());pubs['turn'].publish(String(data=f'{action}|0.22|xy_tolerance=0.15'))
        # A premature request must queue without stealing navigation.
        pump(.2);assert not has('state',f'{action}|accepted|{parent}')
        assert any(m.linear.x>.05 for _,m in out['cmd'][-15:])
        old=copy.deepcopy(g.target);old.header.stamp.nanosec-=1
        pubs['completed'].publish(old);pump(.1);assert not out['released']
        # Entering the circle latches arrival, but a moving body must not yet
        # produce completion/release or activate the queued rotation.
        x=3.;moving=True
        pump(.4)
        assert not has('released',str(parent))
        assert not has('state',f'{action}|accepted|{parent}')
        assert not has('enable',f'{action}|{parent}')
        moving=False
        pump(until=lambda:has('released',str(parent)))
        pump(until=lambda:has('state',f'{action}|accepted|{parent}'))
        pubs['enable'].publish(String(data=f'{action}|{parent-1}'))
        simulate=True
        pump(until=lambda:has('enable',f'{action}|{parent}'))
        # The coordinator consumes SCAN's completed stop; it adds no second
        # position or dwell decision at action admission.
        began=time.monotonic();b.start_time=node.get_clock().now().to_msg();pubs['bspline'].publish(b)
        next_goal=goal();next_goal.target.pose.position.x=6.;pubs['goal'].publish(next_goal)
        pump(.1);assert len(out['admitted'])==1
        assert all(abs(m.linear.x)+abs(m.linear.y)<1e-8 for t,m in out['cmd'] if t>began+.03),'late spline drove navigation during rotation'
        pump(until=lambda:has('turn',f'{action}|succeeded'))
        pump(until=lambda:len(out['admitted'])==2)
        release_t=next(t for t,m in out['state'] if m.data==f'{action}|finished|{parent}')
        # Separate DDS topics may deliver admission before the finished
        # event even though the executor published them in strict order.
        # The coordinator must hold/replay that admission, not drop it.
        pump(until=lambda:any(json.loads(m.data).get('navigation_stamp')==ns(next_goal.target.header.stamp) for _,m in out['exec']))
        assert not has('failure',f'{action}|turn_preempted')
        # A lost action lease stops output. Reacquiring the coordinator only
        # releases ownership; it does not start a new physical settling wait.
        g2=out['admitted'][1][1];p2=ns(g2.target.header.stamp);x=6.
        pump(until=lambda:has('released',str(p2)))
        action2=ns(node.get_clock().now().to_msg());simulate=False
        pubs['turn'].publish(String(data=f'{action2}|0.5|xy_tolerance=0.15'))
        pump(until=lambda:has('enable',f'{action2}|{p2}'))
        os.kill(processes[1].pid,signal.SIGSTOP)
        pump(until=lambda:has('failure',f'{action2}|turn_activation_lost'))
        began=time.monotonic();pump(.1);assert not nonzero_since(began+.03)
        pubs['release'].publish(String(data=f'{action2}|{p2-1}'));pump(.1)
        assert not has('state',f'{action2}|finished|{p2}'),'wrong-parent release bypassed ownership'
        os.kill(processes[1].pid,signal.SIGCONT)
        pump(until=lambda:has('state',f'{action2}|finished|{p2}'))
        assert not any(m.data.startswith(str(p2)+'|') for _,m in out['failure'])
        # Legacy unstamped goals get one shared identity at admission.
        unstamped=goal();unstamped.target.pose.position.x=9.
        unstamped.target.header.stamp.sec=0;unstamped.target.header.stamp.nanosec=0
        pubs['goal'].publish(unstamped);pump(until=lambda:len(out['admitted'])==3)
        normalized=out['admitted'][-1][1].target
        assert ns(normalized.header.stamp)>action2
        x=9.;pump(until=lambda:has('released',str(ns(normalized.header.stamp))))
        print('PASS continuous executor stop -> single completion/release -> identified rotation -> queued navigation; moving body and late splines cannot bypass stop, coordinator adds no second arrival gate')

    except Exception:
        for f in logs:f.seek(0);print(f.read()[-8000:])
        raise
    finally:
        for p in processes:
            if p.poll() is None:
                os.killpg(p.pid,signal.SIGCONT);os.killpg(p.pid,signal.SIGINT)
        for p in processes:
            try:p.wait(timeout=3)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
