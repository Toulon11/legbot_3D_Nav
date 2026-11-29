#!/usr/bin/python3
"""Run the real velocity adapter with synthetic splines, odometry and ROS time."""
import math
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time


def main():
    os.environ['ROS_DOMAIN_ID'] = str(150 + os.getpid() % 70)
    os.environ['ROS_LOG_DIR'] = tempfile.mkdtemp(prefix='go2_terminal_test_')
    import rclpy
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import Point, PoseStamped, Twist
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from scan_planner.msg import Bspline, GoalRequest
    from std_msgs.msg import String
    from rclpy.qos import QoSProfile, DurabilityPolicy

    rclpy.init()
    node = rclpy.create_node('go2_terminal_test')
    clock_pub = node.create_publisher(Clock, '/clock', QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    odom_pub = node.create_publisher(Odometry, '/test/odom', 20)
    goal_pub = node.create_publisher(PoseStamped, '/scan/goal', 10)
    request_pub = node.create_publisher(GoalRequest, '/scan/goal_request', 10)
    spline_pub = node.create_publisher(Bspline, '/scan/planning/bspline', 10)
    commands, acks, failures, stops = [], [], [], []
    node.create_subscription(Twist, '/cmd_vel', commands.append, 100)
    node.create_subscription(String,'/scan/execution_stop_status',lambda m:stops.append(json.loads(m.data)),100)
    node.create_subscription(PoseStamped, '/scan/goal_stop_ack', acks.append, 10)
    node.create_subscription(String, '/scan/goal_plan_failed', lambda m: failures.append(m.data), 10)
    sim = 10.0
    x = y = yaw = pitch = 0.0
    z = .32
    simulate = False
    simulate_inertia=False
    stair_profile='--stair-scale' in sys.argv
    actual_vx=actual_vy=0.
    motion_samples=[]
    process = None
    log = None

    def stamp(value):
        ns = round(value * 1_000_000_000)
        return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)

    def ns(value):
        return value.sec*1_000_000_000+value.nanosec

    def pump(seconds):
        nonlocal sim, x, y, z, yaw,actual_vx,actual_vy
        for _ in range(max(1, math.ceil(seconds/.02))):
            assert process.poll() is None, f'adapter exited {process.returncode}'
            dt = .02
            if simulate_inertia and commands:
                cmd=commands[-1]
                desired_x=math.cos(yaw)*cmd.linear.x-math.sin(yaw)*cmd.linear.y
                desired_y=math.sin(yaw)*cmd.linear.x+math.cos(yaw)*cmd.linear.y
                # Deterministic 200 ms body response, independent of the
                # adapter's commanded acceleration and settling detector.
                alpha=1.-math.exp(-dt/.20)
                actual_vx+=alpha*(desired_x-actual_vx)
                actual_vy+=alpha*(desired_y-actual_vy)
                x+=dt*actual_vx;y+=dt*actual_vy
                if stair_profile:z=.32+.4*x
                motion_samples.append(dict(t=sim,x=x,y=y,
                    command_speed=math.hypot(cmd.linear.x,cmd.linear.y),
                    actual_speed=math.hypot(actual_vx,actual_vy)))
            if simulate and commands:
                cmd = commands[-1]
                # Model the measured policy dead zone: tiny commands do not step.
                if math.hypot(cmd.linear.x,cmd.linear.y) >= .075:
                    x += dt*(math.cos(yaw)*cmd.linear.x-math.sin(yaw)*cmd.linear.y)
                    y += dt*(math.sin(yaw)*cmd.linear.x+math.cos(yaw)*cmd.linear.y)
                yaw = math.remainder(yaw+dt*cmd.angular.z,2*math.pi)
            sim += dt
            clock_pub.publish(Clock(clock=stamp(sim)))
            msg = Odometry()
            msg.header.frame_id = 'map'
            msg.header.stamp = stamp(sim)
            msg.pose.pose.position = Point(x=x,y=y,z=z)
            msg.pose.pose.orientation.x = -math.sin(pitch/2)*math.sin(yaw/2)
            msg.pose.pose.orientation.y = math.sin(pitch/2)*math.cos(yaw/2)
            msg.pose.pose.orientation.z = math.cos(pitch/2)*math.sin(yaw/2)
            msg.pose.pose.orientation.w = math.cos(pitch/2)*math.cos(yaw/2)
            odom_pub.publish(msg)
            until = time.monotonic()+.006
            while time.monotonic()<until:
                rclpy.spin_once(node,timeout_sec=.001)

    def wait(condition, seconds=3):
        until = sim+seconds
        while sim < until:
            if condition(): return
            pump(.02)
        assert condition(), f'timeout: failures={failures[-3:]}, cmd={commands[-1] if commands else None}'

    def start(max_speed=.5,execution_seconds=6.):
        nonlocal process, log
        log = tempfile.TemporaryFile(mode='w+')
        process = subprocess.Popen([sys.argv[1],'--ros-args',
            '-p','use_sim_time:=true','-p','body_pose_topic:=/test/odom',
            '-p','finish_dist:=0.40','-p','finish_dist_z:=0.2','-p','use_goal_z:=true',
            '-p','goal_slowdown_distance:=0.55',
            '-p','terminal_failure_seconds:=2.0','-p',f'execution_timeout:={execution_seconds}',
            '-p',f'stair_speed_scale:={2.0 if stair_profile else 1.0}',
            '-p',f'max_vx:={max_speed}'], stdout=log,stderr=log,start_new_session=True)
        wall_end = time.monotonic()+8
        while time.monotonic()<wall_end and not goal_pub.get_subscription_count():
            pump(.04)
        assert goal_pub.get_subscription_count(), 'no adapter discovery'
        pump(.3)

    def stop():
        nonlocal process, log
        if process and process.poll() is None:
            os.killpg(process.pid,signal.SIGINT)
            try:process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGKILL);process.wait()
        process = None
        if log:log.close();log=None

    def publish_spline(goal, endpoint=None, constant=False, duration=4.):
        endpoint = endpoint or goal.pose.position
        msg = Bspline()
        msg.order = 3
        msg.traj_id = ns(goal.header.stamp)
        msg.start_time = goal.header.stamp
        msg.knots = [0.]*4+[duration]*4
        for i in range(4):
            f = 1. if constant else i/3
            msg.pos_pts.append(Point(x=x+(endpoint.x-x)*f,
                y=y+(endpoint.y-y)*f,z=z+(endpoint.z-z)*f))
        spline_pub.publish(msg)

    def goal(distance=.41, height=.32, constant=False, endpoint=None, tolerance=None, duration=4.):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = stamp(sim)
        msg.pose.position = Point(x=x+distance,y=y,z=height)
        msg.pose.orientation.w = 1.
        if tolerance is None:
            goal_pub.publish(msg)
        else:
            request_pub.publish(GoalRequest(target=msg,has_xy_tolerance=True,xy_tolerance=tolerance))
        pump(.08)
        publish_spline(msg,endpoint,constant,duration)
        pump(.12)
        return msg

    def failed(g, reason):
        return f'{ns(g.header.stamp)}|{reason}' in failures

    def arrived(g):
        return any(ns(m.header.stamp)==ns(g.header.stamp) for m in acks)

    try:
        if '--motion-profile' in sys.argv:
            start(execution_seconds=25.)
            target=PoseStamped();target.header.frame_id='map';target.header.stamp=stamp(sim)
            target.pose.position=Point(x=2.,y=0.,z=1.12 if stair_profile else .32);target.pose.orientation.w=1.
            request_pub.publish(GoalRequest(target=target,has_xy_tolerance=True,xy_tolerance=.15))
            pump(.1)
            spline=Bspline();spline.order=5;spline.traj_id=1;spline.start_time=target.header.stamp
            spline.knots=[0.]*6+[8.]*6
            spline.pos_pts=[Point(x=0. if i<3 else 2.,y=0.,
                z=.32 if i<3 else target.pose.position.z) for i in range(6)]
            spline_pub.publish(spline);pump(.1);simulate_inertia=True
            wait(lambda:arrived(target),24.)
            assert not failures,failures
            entry=next(p for p in motion_samples if abs(2.-p['x'])<=.15)
            peak=max(p['command_speed'] for p in motion_samples)
            assert peak>.10,'test never exercised actual navigation'
            assert entry['command_speed']<.25 and entry['actual_speed']<.25,entry
            assert abs(x-2.)<=.15 and abs(y)<=.15,(x,y)
            assert math.hypot(actual_vx,actual_vy)<=.03
            assert stops and stops[-1]['phase']=='settled'
            assert stops[-1]['command_speed']==0.
            print('PASS lag-model terminal approach '+json.dumps(dict(
                peak_command_speed=peak,entry_command_speed=entry['command_speed'],
                entry_actual_speed=entry['actual_speed'],final_distance=abs(x-2.),
                stair_scale=2.0 if stair_profile else 1.0,
                stop_started_speed=next(s['command_speed'] for s in stops if s['phase']=='started'),
                settling_seconds=stops[-1]['elapsed'])))
            return
        start()
        yaw = 1.3
        pump(.1)
        first = goal()
        pump(.35)
        assert abs(commands[-1].linear.x)+abs(commands[-1].linear.y)<1e-8
        assert commands[-1].angular.z < -.5, 'distance still scales angular velocity'
        yaw = .9
        pump(.18)
        assert abs(commands[-1].linear.x)+abs(commands[-1].linear.y)<1e-8, 'hysteresis exited too soon'
        yaw = .2
        pump(.35)
        speed = math.hypot(commands[-1].linear.x,commands[-1].linear.y)
        assert 0.<speed<.20,speed
        pump(.9)
        yaw = .65  # Between blended exit/enter: keep translating after rotation.
        pump(.15)
        assert math.hypot(commands[-1].linear.x,commands[-1].linear.y)>0., 'yaw hysteresis re-entered rotation'
        yaw=.2;x=first.pose.position.x-.08
        pump(.12)
        assert not arrived(first), 'arrival acknowledged before physical settling'
        wait(lambda:arrived(first),2.)
        count = len(acks)
        x -= .04  # Arrival stays latched despite inertia/noise after the receipt.
        pump(.2)
        assert len(acks)==count and math.hypot(commands[-1].linear.x,commands[-1].linear.y)==0

        # Physical turning progress lasts longer than the no-progress budget;
        # each phase has its own clock, so translation has time after aligning.
        x=y=0.;yaw=1.4
        pump(.1)
        turning = goal()
        for angle in (1.3,1.2,1.15,1.05):
            pump(.7);yaw=angle;pump(.08)
        assert not any(f.startswith(str(ns(turning.header.stamp))+'|') for f in failures)
        yaw=.2;pump(.3)
        wait(lambda:math.hypot(commands[-1].linear.x,commands[-1].linear.y)>.04,1.)
        x=turning.pose.position.x-.08;pump(.1);assert not arrived(turning)
        wait(lambda:arrived(turning),2.)

        # A slow spline remains below the old .08 m/s floor. Follow the
        # calculated command without boosting it; arrival still owns the stop.
        x=y=yaw=0.;pump(.3)
        walking = goal(distance=.21,tolerance=.15,duration=12.)
        stop_count=len(stops)
        x=walking.pose.position.x-.155
        pump(.36)
        assert not arrived(walking)
        assert len(stops)==stop_count, 'stop began outside the arrival tolerance'
        assert 0.<commands[-1].linear.x<.075, 'tracking command was artificially floored'
        simulate=True
        wait(lambda:failed(walking,'execution_no_progress'),3.)
        simulate=False
        assert not arrived(walking),'dead-zone stalling was reported as arrival'
        # A new measured arrival still stops and acknowledges with no floor.
        walking=goal(distance=.21,tolerance=.15,duration=12.)
        stop_count=len(stops)
        x=walking.pose.position.x-.14
        wait(lambda:arrived(walking),2.)
        assert .12<math.hypot(walking.pose.position.x-x,walking.pose.position.y-y)<=.15
        assert not failed(walking,'execution_no_progress')
        assert any(r['phase']=='settled' for r in stops[stop_count:])
        assert math.hypot(commands[-1].linear.x,commands[-1].linear.y)==0

        # A nearby final point across a complete loop is not an initial arrival.
        x=y=yaw=0.;pump(.3)
        loop=PoseStamped();loop.header.frame_id='map';loop.header.stamp=stamp(sim)
        loop.pose.position=Point(x=.05,y=0.,z=.32);loop.pose.orientation.w=1.
        route=[Point(x=1.,y=0.,z=.32),Point(x=1.,y=1.,z=.32),
               Point(x=0.,y=1.,z=.32),loop.pose.position]
        request_pub.publish(GoalRequest(target=loop,has_xy_tolerance=True,xy_tolerance=.15,
                                       reference_points=route))
        pump(.08);publish_spline(loop);pump(.25)
        assert not arrived(loop),'near endpoint bypassed the reference loop'
        for point in route[:-1]:
            x,y=point.x,point.y;pump(.12)
            assert not arrived(loop),'interior reference point received a stopped receipt'
        x,y=.05,.02
        wait(lambda:arrived(loop),2.)

        # Enter the arrival circle with an active command, then keep the body
        # physically drifting even after cmd_vel becomes zero. A receipt is
        # valid only after both command and actual motion settle.
        x=y=yaw=0.;pump(.3)
        braking=goal(distance=.70)
        wait(lambda:commands[-1].linear.x>.20)
        before_stop=commands[-1].linear.x
        stop_count=len(stops)
        x=.31;pump(.08)  # Inside tolerance, still moving: do not switch stopping ownership.
        assert len(stops)==stop_count, 'position tolerance prematurely took over a moving spline'
        assert not arrived(braking)
        x=.55;pump(.08)  # Terminal braking boundary reaches zero inside the tolerance.
        assert abs(commands[-1].linear.x-before_stop)<.15, 'terminal command changed discontinuously'
        wait(lambda:0.<commands[-1].linear.x<before_stop,1.)
        stop_count=len(stops)
        for _ in range(110):
            x+=.0008;pump(.02)
        assert math.hypot(commands[-1].linear.x,commands[-1].linear.y)<1e-8
        assert not arrived(braking), 'zero cmd_vel was mistaken for zero actual velocity'
        recent=stops[stop_count:]
        assert any(r.get('actual_speed',0)>.03 and r['command_speed']<.001 for r in recent)
        wait(lambda:arrived(braking),2.)
        assert any(r['phase']=='settled' and r.get('actual_speed',1)<=.03 for r in stops[stop_count:])
        settled=next(r for r in reversed(stops) if r['phase']=='settled')
        assert settled['stable_duration']>=settled['required_stable_duration']
        assert len(settled['actual_velocity_xyz'])==len(settled['actual_rotation_rate_xyz'])==3
        assert settled['stop_timeout']==5., 'diagnostics must not extend the stop budget'

        # A fixed XY position is insufficient while the body heaves/pitches.
        x=y=yaw=0.;z=.32;pump(.3)
        rocking=goal(distance=.70)
        wait(lambda:commands[-1].linear.x>.20)
        stop_count=len(stops);x=.56
        for _ in range(100):
            z=.32+.012*math.sin(sim*8.)
            pitch=.08*math.sin(sim*8.)
            pump(.02)
        assert not arrived(rocking), 'body height/pitch motion was ignored during settling'
        recent=stops[stop_count:]
        assert any(abs(r.get('actual_velocity_xyz',[0,0,0])[2])>.03 for r in recent)
        assert any(abs(r.get('actual_rotation_rate_xyz',[0,0,0])[1])>.1 for r in recent)
        pitch=0.;z=.32
        wait(lambda:arrived(rocking),2.)

        # A frozen yaw must produce one specific failure, never eternal spinning.
        x=y=0.;yaw=1.;pump(.1)
        stuck_turn = goal()
        wait(lambda:failed(stuck_turn,'execution_heading_no_progress'))
        publish_spline(stuck_turn);pump(.3)
        assert failures.count(f'{ns(stuck_turn.header.stamp)}|execution_heading_no_progress')==1
        assert abs(commands[-1].angular.z)<1e-8

        # New splines for the same goal do not reset its physical-progress clock.
        x=y=yaw=0.;pump(.1)
        stuck_walk = goal()
        for _ in range(8):
            publish_spline(stuck_walk);pump(.3)
        assert failed(stuck_walk,'execution_no_progress')
        assert not arrived(stuck_walk)

        # A constant or exhausted local spline cannot authorize a fabricated
        # straight-line motion, or acknowledge a still-distant final target.
        no_path = goal(constant=True)
        pump(.3)
        assert math.hypot(commands[-1].linear.x,commands[-1].linear.y)==0
        wait(lambda:failed(no_path,'execution_no_progress'))
        exhausted = goal(distance=1.,endpoint=Point(x=x,y=y,z=z))
        wait(lambda:failed(exhausted,'execution_no_progress'))
        assert not arrived(exhausted)

        # Preserve the Z arrival gate and the old-goal spline filter.
        wrong_height = goal(distance=.39,height=1.0)
        pump(.3);assert not arrived(wrong_height)
        replacement = PoseStamped()
        replacement.header.frame_id='map';replacement.header.stamp=stamp(sim)
        replacement.pose.position=Point(x=x+.41,y=y,z=z);replacement.pose.orientation.w=1.
        goal_pub.publish(replacement);pump(.1)
        publish_spline(wrong_height);pump(.15)
        assert math.hypot(commands[-1].linear.x,commands[-1].linear.y)==0, 'old spline drove new goal'
        publish_spline(replacement)
        wait(lambda:math.hypot(commands[-1].linear.x,commands[-1].linear.y)>.04,1.5)

        # Phase switches and continuing progress cannot evade the total budget.
        yaw=1.4;pump(.1)
        bounded = goal()
        for i in range(24):
            yaw=1.4 if i%2==0 else .2
            x=0. if i%2==0 else -.02
            publish_spline(bounded);pump(.3)
            if failed(bounded,'execution_timeout'):break
        assert failed(bounded,'execution_timeout'), failures
        print('PASS: terminal yaw hysteresis, spline slowdown without a speed floor, controlled stop, '
              'phase progress, stamped failures, trajectory guards, Z gate, total timeout')
        stop()
        # The configured maximum applies before the terminal approach.
        start(.10)
        x=y=yaw=0.;pump(.1)
        goal(distance=.70);pump(.4)
        wait(lambda:math.hypot(commands[-1].linear.x,commands[-1].linear.y)>=.099,1.5)
        speed=math.hypot(commands[-1].linear.x,commands[-1].linear.y)
        assert .099<=speed<=.101,speed
        print('PASS: configured .10 m/s speed limit')
    except Exception:
        if log:
            log.seek(0);print(log.read()[-12000:])
        raise
    finally:
        stop();node.destroy_node();rclpy.shutdown()


if __name__=='__main__':
    main()
