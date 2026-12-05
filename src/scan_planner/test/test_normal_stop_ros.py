#!/usr/bin/python3
"""Real executor, isolated DDS: stop continuity, fresh evidence and failure paths.
Injected poses test execution semantics, not whole-body physical stability.
"""
import json, math, os, signal, subprocess, sys, tempfile, time
from pathlib import Path
os.environ['ROS_DOMAIN_ID'] = str(150 + os.getpid() % 35)
os.environ['ROS_LOG_DIR'] = tempfile.mkdtemp(prefix='scan_normal_stop_')
import rclpy
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import Odometry
from scan_planner.msg import Bspline, GoalRequest
from std_msgs.msg import String


def main():
    rclpy.init(); node = rclpy.create_node('normal_stop_test')
    cfg = Path(__file__).resolve().parents[2] / 'legbot_bringup/config/scan.yaml'
    pubs = {k: node.create_publisher(cls, topic, 20) for k, cls, topic in (
        ('odom', Odometry, '/normal_stop_test/body'),
        ('goal', GoalRequest, '/scan/goal_request'),
        ('spline', Bspline, '/scan/planning/bspline'),
        ('turn', String, '/scan/recovery_turn_request'))}
    out = {k: [] for k in ('cmd', 'result', 'release', 'failure', 'status', 'action', 'admitted')}
    for k, cls, topic in (
        ('cmd', Twist, '/cmd_vel'), ('result', PoseStamped, '/scan/goal_completed'),
        ('release', String, '/scan/navigation_released'), ('failure', String, '/scan/goal_plan_failed'),
        ('status', String, '/scan/normal_stop_status'), ('action', String, '/scan/recovery_action_state'),
        ('admitted', GoalRequest, '/scan/navigation_admitted')):
        node.create_subscription(cls, topic, lambda m,k=k: out[k].append((time.monotonic(),m)), 100)
    child = None; log = None
    x = y = 0.; moving = False; feedback = True; replay = None
    def pump(seconds=0., until=None, timeout=6.):
        end = time.monotonic() + (timeout if until else seconds)
        while time.monotonic() < end:
            assert child.poll() is None, 'executor exited'
            now = time.monotonic()
            if feedback:
                m = Odometry(); m.header.frame_id = 'map'
                m.header.stamp = replay if replay is not None else node.get_clock().now().to_msg()
                m.pose.pose.position = Point(x=x + (.025*math.sin(19*now) if moving else 0.), y=y, z=.32)
                m.pose.pose.orientation.w = 1.
                # Twist intentionally remains zero: pose motion must not be confused with command-zero arrival.
                pubs['odom'].publish(m)
            rclpy.spin_once(node, timeout_sec=.005)
            if until and until(): return
        if until: raise AssertionError('timeout '+str({k:[getattr(m,'data',None) for _,m in v[-3:]] for k,v in out.items() if k!='cmd'}))
    def start(timeout=5.):
        nonlocal child, log, x, y, moving, feedback, replay
        x=y=0.; moving=False; feedback=True; replay=None
        for v in out.values(): v.clear()
        log = tempfile.TemporaryFile(mode='w+')
        child = subprocess.Popen([sys.argv[1], '--ros-args', '--params-file', str(cfg),
            '-p', 'body_pose_topic:=/normal_stop_test/body', '-p', 'normal_stop_deceleration:=0.2',
            '-p', 'manager.max_acc:=0.25', '-p', 'normal_stop_stable_seconds:=0.2',
            '-p', f'normal_stop_timeout:={timeout}'], stdout=log, stderr=log, start_new_session=True)
        pump(until=lambda: pubs['goal'].get_subscription_count()>0 and pubs['odom'].get_subscription_count()>0, timeout=12.)
        pump(.2)
    def close():
        if child is not None and child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try: child.wait(timeout=3)
            except subprocess.TimeoutExpired: os.killpg(child.pid, signal.SIGKILL); child.wait()
        if log: log.close()
    def request():
        g=GoalRequest(); g.target.header.frame_id='map'; g.target.header.stamp=node.get_clock().now().to_msg()
        g.target.pose.position=Point(x=3.,y=2.,z=.32); g.target.pose.orientation.w=1.
        g.goal_id=11; g.attempt_id=2; g.has_xy_tolerance=True; g.xy_tolerance=.15
        pubs['goal'].publish(g); pump(until=lambda: bool(out['admitted']))
        return g
    def has_state(state): return any(json.loads(m.data)['state']==state for _,m in out['status'])
    def send_spline():
        b=Bspline(order=3,traj_id=1,start_time=node.get_clock().now().to_msg(),knots=[0.]*4+[8./3,16./3]+[8.]*4)
        b.pos_pts=[Point(x=v,y=2.*v/3.,z=.32) for v in (0.,0.,.8,2.2,3.,3.)]
        pubs['spline'].publish(b)
    def speed(c): return math.hypot(c.linear.x,c.linear.y)
    try:
        start(); g=request(); send_spline()
        pump(until=lambda: any(speed(c)>.12 for _,c in out['cmd']))
        x=2.99; y=1.99; moving=True
        pump(until=lambda: has_state('stopping'))
        began=out['status'][-1][0]
        parent=g.target.header.stamp.sec*10**9+g.target.header.stamp.nanosec
        action=node.get_clock().now().nanoseconds
        pubs['turn'].publish(String(data=f'{action}|0.2'))
        send_spline()  # Late trajectories cannot reopen a latched arrival.
        pump(until=lambda: bool(out['result']))
        series=[c for t,c in out['cmd'] if t>=began and t<=out['result'][0][0]]
        assert len(series)>20
        decreasing=[(a,b) for a,b in zip(series,series[1:]) if speed(a)>1e-8]
        assert decreasing and speed(series[0])>.05, 'arrival still snapped immediately to zero'
        for a,b in decreasing:
            assert math.hypot(b.linear.x-a.linear.x,b.linear.y-a.linear.y)<=.2*.05+1e-8
            assert abs(b.angular.z-a.angular.z)<=2.*.05+1e-8
        assert all(v==0. for v in (series[-1].linear.x,series[-1].linear.y,series[-1].linear.z,
                                  series[-1].angular.x,series[-1].angular.y,series[-1].angular.z))
        # This fixture omits the mode coordinator: it checks serial ownership,
        # while test_serial_handoff_ros covers measured action admission.
        moving=False
        pump(until=lambda: bool(out['release']) and bool(out['action']))
        pump(.05)
        assert len(out['result'])==1 and out['result'][0][1].header.stamp==g.target.header.stamp
        assert out['release'][0][1].data==str(parent)
        assert has_state('completed')
        assert out['result'][0][0] <= out['action'][0][0]+.03
        assert not out['failure']
        print('PASS continuous drain to exact zero, no body dwell for arrival, late spline isolation, serial queued action after completion',flush=True)
        close()
        for mode in ('timeout','stale'):
            start(timeout=.30 if mode=='timeout' else 1.2); request(); send_spline()
            pump(until=lambda:any(speed(c)>.12 for _,c in out['cmd']))
            x=2.94;y=1.95;moving=True
            pump(until=lambda: has_state('stopping'))
            if mode=='stale': feedback=False
            pump(until=lambda: bool(out['failure']), timeout=3.)
            expected='normal_stop_timeout' if mode=='timeout' else 'normal_stop_odometry_stale'
            assert any(m.data.endswith('|'+expected) for _,m in out['failure'])
            assert not out['result'] and not has_state('completed')
            pump(.08)
            assert all(speed(c)<1e-9 and abs(c.angular.z)<1e-9 for _,c in out['cmd'][-5:])
            print('PASS '+expected+' reports failure without false completion',flush=True)
            close()
    except Exception:
        if log and not log.closed: log.seek(0);print(log.read()[-9000:])
        raise
    finally:
        close();node.destroy_node();rclpy.shutdown()

if __name__=='__main__': main()
