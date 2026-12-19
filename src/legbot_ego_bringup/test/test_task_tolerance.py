"""Reproduce stalled observation with a fixed pose and already moving hold axes.

No ROS executor or robot is started: the real gateway tick and motion generator
run against deterministic fresh feedback and a virtual clock.
"""
import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from scan_planner.msg import ObservationRequest,GoalRequest
from legbot_ego_bringup.gateway import Gateway


class Publisher:
    def __init__(self):self.messages=[]
    def publish(self,value):self.messages.append(value)


def fixture(tolerance=.15,offset=.05):
    g=SimpleNamespace()
    for name in ('tick','hold_axes','hold_position','turn_stopped','turn_command',
                 'end_observation','finish_aux','release_aux','rotation_progress','trace_observation','protect_turn'):
        setattr(g,name,getattr(Gateway,name).__get__(g))
    clock=[120.]
    g.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=int(clock[0]*1e9),to_msg=lambda:g.odom.header.stamp))
    g.get_publishers_info_by_topic=lambda _: [SimpleNamespace(node_name='ego_task_gateway')]
    g.hold_speed=.15;g.hold_acc=.2;g.hold_jerk=1.;g.turn_speed=.35;g.turn_acc=.5;g.turn_jerk=2.;g.heading_tol=.06
    g.turn_response_gain=.5;g.logs=[]
    g.turn_height_limit=.04;g.turn_tilt_limit=math.radians(10.)
    g.get_logger=lambda:SimpleNamespace(info=g.logs.append)
    g.odom=Odometry();g.odom.pose.pose.orientation.w=1.;g.odom.pose.pose.position.x=offset
    g.position=lambda:np.array([offset,0.,0.]);g.fresh=lambda:True;g.turn_safe=lambda:True;g.aux_ready=lambda:True
    g.velocity=(0.,0.,0.);g.measured_yaw_speed=0.;g.require_activation=False;g.frame='map'
    g.active=g.motion=None;g.aux=dict(id=77,phase='running');g.action_release=77;g.handoff_timeout=8.
    g.last_command=Twist();g.traj_id=0;g.timeout=.5;g.progress_timeout=8.;g.raw_at=0.;g.nav_ready=False
    g.cmd=Publisher();g.execution=Publisher();g.action_state=Publisher();g.task=Publisher();g.plan=Publisher()
    g.results=[];g.observation_result=lambda req,reason,success,views:g.results.append((reason,success,views))
    req=ObservationRequest(request_id=1,xy_tolerance=tolerance,timeout=1.,dwell=.1)
    from legbot_ego_bringup.motion import Axis
    g.obs=dict(req=req,tolerance=tolerance,origin=np.zeros(3),headings=[0.],index=0,began=120.,at=None,
               angle=0.,brake=False,turn=Axis(.35,.5,2.),hold=g.hold_axes(),cloud_after=0.)
    g.cloud_at=g.sensor_at=120.;g.tick_time=119.98
    return g,clock


class TaskTolerance(unittest.TestCase):
    def navigation_fixture(self):
        g,clock=fixture(offset=0.)
        g.obs=g.aux=g.motion=None
        request=GoalRequest(has_xy_tolerance=True,xy_tolerance=.15)
        request.target.header.stamp.sec=10
        g.active=(request,clock[0]);g.nav_ready=True
        g.execution_started=g.planned_at=clock[0]
        g.progress_anchor=np.zeros(3);g.progress_yaw=0.
        g.progress_at=g.translation_at=clock[0]
        g.planning_timeout=15.;g.stop_until=0.
        g.raw=Twist();g.raw.linear.x=.4;g.raw_at=clock[0]
        g.cancel=Publisher();g.navigation_released=Publisher()
        for name in ('navigation_progress','finish_nav'):
            setattr(g,name,getattr(Gateway,name).__get__(g))
        g.failures=[];g.fail=lambda identity,reason:g.failures.append((identity,reason))
        return g,clock

    def test_transient_pose_gap_keeps_reference_and_waits_for_fresh_commands(self):
        g,clock=self.navigation_fixture();original=g.active
        with patch('legbot_ego_bringup.gateway.time.monotonic',side_effect=lambda:clock[0]):
            g.tick();self.assertEqual(g.cmd.messages[-1].linear.x,.4)
            g.fresh=lambda:False;clock[0]+=.1;g.tick()
            self.assertEqual(g.cmd.messages[-1],Twist())
            clock[0]+=.8;g.tick()
            self.assertIs(g.active,original);self.assertFalse(g.cancel.messages)
            self.assertFalse(g.failures)
            g.fresh=lambda:True;clock[0]+=.1;g.tick()
            self.assertEqual(g.cmd.messages[-1],Twist(),'pre-pause command was reused')
            clock[0]+=.02;g.raw_at=clock[0];g.tick()
            self.assertEqual(g.cmd.messages[-1].linear.x,.4)
            self.assertIs(g.active,original);self.assertFalse(g.failures)

    def test_persistent_pose_gap_stops_then_fails_with_same_identity(self):
        g,clock=self.navigation_fixture();g.fresh=lambda:False
        with patch('legbot_ego_bringup.gateway.time.monotonic',side_effect=lambda:clock[0]):
            g.tick();clock[0]+=8.1;g.tick()
        self.assertIsNone(g.active)
        self.assertEqual(g.failures,[(10_000_000_000,'ego_execution_stale_pose')])
        self.assertEqual(g.cmd.messages[-1],Twist())

    def test_next_goal_plans_during_release_dwell_but_does_not_move_early(self):
        from collections import OrderedDict
        g,clock=fixture(offset=0.)
        g.obs=g.aux=g.motion=g.active=None;g.last_goal=0
        g.stop_until=clock[0]+.15;g.ready=True;g.z_tol=.16
        g.rotation_recovered=lambda:True;g.valid_tolerance=Gateway.valid_tolerance
        g.goal_tolerances=OrderedDict()
        for key in ('request','forwarded','goal','admitted','cancel','navigation_released'):
            setattr(g,key,Publisher())
        for name in ('navigation_progress','finish_nav'):
            setattr(g,name,getattr(Gateway,name).__get__(g))
        failures=[];g.fail=lambda stamp,reason:failures.append((stamp,reason))
        request=GoalRequest(has_xy_tolerance=True,xy_tolerance=.15)
        request.target.header.frame_id='map';request.target.header.stamp.sec=10
        request.target.pose.position.x=2.
        with patch('legbot_ego_bringup.gateway.time.monotonic',return_value=clock[0]):
            Gateway.on_goal(g,request)
        self.assertFalse(failures);self.assertIsNotNone(g.active)
        self.assertEqual(len(g.request.messages),1)
        g.nav_ready=True;g.planned_at=clock[0];g.execution_started=None
        g.raw=Twist();g.raw.linear.x=.4
        clock[0]+=.1;g.raw_at=clock[0]
        with patch('legbot_ego_bringup.gateway.time.monotonic',return_value=clock[0]):g.tick()
        self.assertEqual(g.cmd.messages[-1],Twist())
        self.assertIsNone(g.execution_started)
        clock[0]+=.1;g.raw_at=clock[0]
        with patch('legbot_ego_bringup.gateway.time.monotonic',return_value=clock[0]):g.tick()
        self.assertEqual(g.cmd.messages[-1].linear.x,.4)
        self.assertIsNotNone(g.execution_started)

    def advance(self,g,clock,steps=300):
        for _ in range(steps):
            clock[0]+=.02;g.cloud_at=g.sensor_at=clock[0]
            with patch('legbot_ego_bringup.gateway.time.monotonic',return_value=clock[0]):g.tick()
            if g.results:return
        self.fail('observation did not release after bounded stop')

    def test_complete_with_five_cm_residual_and_task_tolerances(self):
        for tolerance in (.05,.15,.4):
            with self.subTest(tolerance=tolerance):
                g,clock=fixture(tolerance,offset=tolerance*.8)
                self.advance(g,clock)
                self.assertEqual(g.results,[('completed',True,1)])
                self.assertTrue(all(m.linear.x==m.linear.y==m.angular.z==0. for m in g.cmd.messages))

    def test_timeout_and_cancel_drain_warm_axes_without_recentering(self):
        for reason in ('observation_timeout','cancelled'):
            with self.subTest(reason=reason):
                g,clock=fixture()
                g.obs['hold'][0].v=.075;g.obs['turn'].v=.2
                if reason=='cancelled':g.obs.update(failure=reason,brake=True)
                else:g.obs['began']=0.
                self.advance(g,clock)
                self.assertEqual(g.results,[(reason,False,0)])
                self.assertIsNone(g.aux)
                self.assertEqual(g.cmd.messages[-1],Twist())
                linear=[.075]+[m.linear.x for m in g.cmd.messages]
                yaw=[.2]+[m.angular.z for m in g.cmd.messages]
                self.assertLessEqual(max(abs(b-a) for a,b in zip(linear,linear[1:])),g.hold_acc*.02+1e-8)
                self.assertLessEqual(max(abs(b-a) for a,b in zip(yaw,yaw[1:])),g.turn_acc*.02+1e-8)

    def test_outside_task_tolerance_is_failure_not_a_smaller_inner_gate(self):
        g,clock=fixture(.15,.16)
        self.advance(g,clock)
        self.assertEqual(g.results,[('observation_position_deviation',False,0)])

    def test_parent_tolerance_survives_new_policy_and_task(self):
        g=SimpleNamespace(task_tolerance=.4,goal_tolerances={123:.15},valid_tolerance=Gateway.valid_tolerance)
        parent=ObservationRequest(parent_goal_stamp_ns=123)
        self.assertEqual(Gateway.observation_tolerance(g,parent),.15)
        self.assertEqual(Gateway.observation_tolerance(g,ObservationRequest()),.4)
        self.assertEqual(Gateway.observation_tolerance(g,ObservationRequest(xy_tolerance=.05)),.05)
        with self.assertRaises(ValueError):Gateway.observation_tolerance(g,ObservationRequest(parent_goal_stamp_ns=124))

    def test_navigation_progress_requires_pose_not_new_splines(self):
        g=SimpleNamespace(active=(SimpleNamespace(xy_tolerance=.15),0.),progress_timeout=8.,
            progress_anchor=np.zeros(3),progress_yaw=0.,progress_at=0.,translation_at=0.,heading_tol=.06,
            odom=Odometry(),position=lambda:np.zeros(3))
        g.odom.pose.pose.orientation.w=1.
        self.assertTrue(Gateway.navigation_progress(g,7.9))
        self.assertFalse(Gateway.navigation_progress(g,8.1))
        # Real forward movement or rotation extends the budget; no minimum
        # speed is imposed, and a spline callback never resets this evidence.
        g.position=lambda:np.array([.031,0.,0.])
        self.assertTrue(Gateway.navigation_progress(g,8.2));self.assertEqual(g.progress_at,8.2)
        self.assertFalse(Gateway.navigation_progress(g,16.3))
        g.odom.pose.pose.orientation.z=math.sin(.13/2);g.odom.pose.pose.orientation.w=math.cos(.13/2)
        self.assertTrue(Gateway.navigation_progress(g,16.4))
        for at in (17.,20.,23.):
            angle=(at-16.)*.3
            g.odom.pose.pose.orientation.z=math.sin(angle/2);g.odom.pose.pose.orientation.w=math.cos(angle/2)
            self.assertTrue(Gateway.navigation_progress(g,at))
        g.odom.pose.pose.orientation.z=math.sin(3./2);g.odom.pose.pose.orientation.w=math.cos(3./2)
        self.assertFalse(Gateway.navigation_progress(g,24.3),'pure rotation extended navigation indefinitely')

    def test_navigation_has_no_total_deadline_but_stalls_release_with_zero(self):
        g,clock=fixture()
        for name in ('navigation_progress','finish_nav'):
            setattr(g,name,getattr(Gateway,name).__get__(g))
        g.obs=g.aux=None
        req=GoalRequest(xy_tolerance=.15)
        req.target.header.stamp.sec=1
        req.target.pose.position.x=1000.
        g.active=(req,clock[0]);g.nav_ready=True;g.execution_started=clock[0]
        g.progress_anchor=np.zeros(3);g.progress_yaw=0.
        g.progress_at=g.translation_at=clock[0]
        g.position=lambda:np.array([g.odom.pose.pose.position.x,0.,0.])
        g.raw=Twist();g.raw.linear.x=.04
        g.cancel=Publisher();g.navigation_released=Publisher();failures=[]
        g.fail=lambda identity,reason:failures.append((identity,reason))
        # Exercise the actual tick and odometry watchdog for an hour of virtual
        # time, far beyond the removed 120-second deadline.
        for _ in range(3601):
            clock[0]+=1.;g.raw_at=clock[0]
            g.odom.pose.pose.position.x+=.04
            with patch('legbot_ego_bringup.gateway.time.monotonic',return_value=clock[0]):g.tick()
            self.assertIsNotNone(g.active)
            self.assertEqual(g.cmd.messages[-1].linear.x,.04)
        self.assertFalse(failures)
        # Fresh nonzero commands without measured displacement are not progress.
        for _ in range(9):
            clock[0]+=1.;g.raw_at=clock[0]
            with patch('legbot_ego_bringup.gateway.time.monotonic',return_value=clock[0]):g.tick()
        self.assertIsNone(g.active)
        self.assertEqual(failures,[(10**9,'ego_execution_no_progress')])
        self.assertEqual(g.cmd.messages[-1],Twist())
        self.assertEqual(len(g.navigation_released.messages),1)

    def test_stalled_observation_yaw_returns_after_smooth_stop(self):
        g,clock=fixture();g.progress_timeout=.3
        g.obs['headings']=[1.];g.obs['req'].timeout=60.
        g.obs['turn'].v=.2
        self.advance(g,clock)
        self.assertEqual(g.results,[('observation_rotation_no_progress',False,0)])
        self.assertEqual(g.cmd.messages[-1],Twist())
        self.assertLess(clock[0]-120.,3.)

    def test_rotation_wobble_and_wrong_direction_are_not_progress(self):
        g,_=fixture();g.obs['headings']=[1.]
        self.assertTrue(g.rotation_progress(g.obs,120.))
        for i in range(1,11):
            # Moving back and forth used to reset the timeout forever.
            g.obs['angle']=.08 if i%2 else -.08
            valid=g.rotation_progress(g.obs,120.+i)
        self.assertFalse(valid)
        g.obs['headings']=[-.5];g.obs['angle']=0.
        self.assertTrue(g.rotation_progress(g.obs,140.))
        g.obs['angle']=.3
        self.assertFalse(g.rotation_progress(g.obs,149.))

    def test_rl_response_gap_finishes_without_minimum_speed_or_limit_changes(self):
        def run(response_gain,gain,deadband,target):
            g,clock=fixture(offset=0.);g.turn_response_gain=response_gain
            g.tick_time=clock[0]
            g.obs['req'].timeout=60.;g.obs['headings']=[target,-target*.22]
            g.obs['turn'].limit=.5
            actual=angle=previous_command=previous_acceleration=0.
            axis=g.obs['turn']
            for _ in range(3000):
                clock[0]+=.02;g.cloud_at=g.sensor_at=clock[0]
                with patch('legbot_ego_bringup.gateway.time.monotonic',return_value=clock[0]):g.tick()
                command=g.cmd.messages[-1].angular.z
                acceleration=(command-previous_command)/.02
                self.assertLessEqual(abs(command),.5+1e-8)
                self.assertLessEqual(abs(acceleration),.5+1e-8)
                # Keep the existing sub-0.001 exact-zero terminal capture;
                # all other generator steps obey the original jerk limit.
                if axis.v or axis.a:
                    self.assertLessEqual(abs(axis.a-previous_acceleration)/.02,2.+1e-5)
                previous_command,previous_acceleration=command,axis.a
                wanted=command*gain if abs(command)>deadband else 0.
                actual+=(wanted-actual)*.02/.15
                angle+=actual*.02;g.measured_yaw_speed=actual
                if g.obs:g.obs['angle']=angle
                if g.results:break
            return g,clock[0]-120.,angle
        legacy,_,_=run(0.,.5,.16,1.57)
        self.assertEqual(legacy.results,[('observation_rotation_no_progress',False,0)])
        for gain,deadband,target in ((.5,.16,1.57),(.25,.16,-1.57),(1.,0.,.35),(1.,0.,-1.57)):
            with self.subTest(gain=gain,deadband=deadband,target=target):
                g,elapsed,angle=run(.5,gain,deadband,target)
                self.assertEqual(g.results,[('completed',True,2)])
                self.assertEqual(g.cmd.messages[-1],Twist())
                self.assertLessEqual(abs(angle+target*.22),g.heading_tol*2)
                self.assertLess(elapsed,45.)
                self.assertLess(len(g.logs),elapsed+12,'diagnostics must stay bounded')

    def test_invalid_tolerance_and_action_suffix(self):
        for value in (0.,-.1,float('nan'),float('inf'),1.1):self.assertFalse(Gateway.valid_tolerance(value))
        for value in (.05,.15,.4,1.):self.assertTrue(Gateway.valid_tolerance(value))
        g=SimpleNamespace(task_tolerance=.15,valid_tolerance=Gateway.valid_tolerance)
        self.assertEqual(Gateway.action_fields(g,'8|.2|xy_tolerance=0.4'),(['8','.2'],.4))
        g.task_tolerance=None
        with self.assertRaises(ValueError):Gateway.action_fields(g,'8|.2')


if __name__=='__main__':unittest.main()
