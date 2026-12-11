"""Measured support and actual-pose guards, including the platform-edge failure."""
import math
import unittest
from unittest.mock import patch
import numpy as np
from legbot_ego_bringup.rotation_safety import support_patch,drift_budget,SupportHistory,stopping_time
from legbot_ego_bringup.motion import Axis
from legbot_ego_bringup.gateway import Gateway
from test_task_tolerance import fixture


class RotationSafety(unittest.TestCase):
    def test_braking_bound_covers_accelerating_and_decelerating_axes(self):
        for speed in (-.5,-.3,-.1,.1,.3,.5):
            for acceleration in (-.5,0.,.5):
                axis=Axis(.5,.5,2.);axis.v=speed;axis.a=acceleration
                bound=stopping_time(speed,.5,2.,acceleration)
                elapsed=0.
                while (axis.v or axis.a) and elapsed<3.:
                    axis.step(0.,.02);elapsed+=.02
                self.assertLessEqual(elapsed,bound,(speed,acceleration,elapsed,bound))

    def test_history_retains_measured_blind_area_without_filling_other_floor(self):
        history=SupportHistory(.1)
        floor=np.array([(x+.05,y+.05,.05) for x in np.arange(-1.,1.,.1) for y in np.arange(-1.,1.,.1)])
        history.observe(floor,[0,0,.37],.32,.065,1.)
        history.observe([], [0,0,.37],.32,.065,2.)
        self.assertTrue(support_patch(history.points(2.),[0,0,.37],.45,.1,.32,.065))
        self.assertFalse(support_patch(history.points(2.),[0,0,1.87],.45,.1,.32,.065))
        self.assertEqual(len(history.points(62.)),0)
        history.observe([], [20,20,.37],.32,.065,63.)
        self.assertFalse(history.cells)

    def test_full_measured_disk_required_at_own_floor(self):
        floor=np.array([(x+.05,y+.05,.05) for x in np.arange(-1.,1.,.1) for y in np.arange(-1.,1.,.1)])
        args=([0.,0.,.37],.45,.1,.32,.065)
        self.assertTrue(support_patch(floor,*args))
        self.assertFalse(support_patch([], *args))
        self.assertFalse(support_patch(floor-[0,0,1.5],*args),'borrowed lower-floor ceiling/support')
        hole=floor[(abs(floor[:,0]-.25)>.01)|(abs(floor[:,1]-.15)>.01)]
        self.assertFalse(support_patch(hole,*args),'filled an unobserved turning cell')
        edge=floor.copy();edge[edge[:,1]<-.2,2]-=.14
        self.assertFalse(support_patch(edge,*args),'authorized turning over a stair drop')

    def test_forecast_brakes_before_task_position_limit(self):
        axis=Axis(.5,.5,2.);axis.v=.5
        xy,z=drift_budget([.03,0,0],[0,0,0],[.12,0,0],.15,axis,.04)
        self.assertGreater(xy,.15);self.assertEqual(z,0.)
        inward,_=drift_budget([.03,0,0],[0,0,0],[-.12,0,0],.15,axis,.04)
        self.assertAlmostEqual(inward,.03)

    def test_platform_edge_height_prediction_stops_before_large_drop(self):
        g,clock=fixture(offset=.03)
        g.obs['headings']=[1.12];g.obs['req'].timeout=30.;g.obs['turn'].v=.5
        g.position=lambda:np.array([.03,0.,-.017])
        g.velocity=(0.,0.,-.10)
        with patch('legbot_ego_bringup.gateway.time.monotonic',return_value=clock[0]):g.tick()
        self.assertEqual(g.obs['failure'],'observation_height_deviation')
        self.assertTrue(g.obs['brake'])
        self.assertLess(abs(g.position()[2]),g.turn_height_limit)

    def test_emergency_tilt_zero_and_bounded_failure_even_if_feedback_moves(self):
        g,clock=fixture(offset=0.)
        g.obs['headings']=[1.12];g.obs['req'].timeout=30.;g.obs['turn'].v=.5
        g.odom.pose.pose.orientation.y=math.sin(math.radians(14.)/2)
        g.odom.pose.pose.orientation.w=math.cos(math.radians(14.)/2)
        g.velocity=(.1,0.,-.1);g.measured_yaw_speed=.3
        with patch('legbot_ego_bringup.gateway.time.monotonic',return_value=clock[0]):g.tick()
        self.assertEqual(g.cmd.messages[-1].angular.z,0.)
        self.assertEqual(g.cmd.messages[-1].linear.x,0.)
        for _ in range(150):
            clock[0]+=.02;g.cloud_at=g.sensor_at=clock[0]
            with patch('legbot_ego_bringup.gateway.time.monotonic',return_value=clock[0]):g.tick()
            if g.results:break
        self.assertEqual(g.results,[('observation_tilt_limit',False,0)])
        self.assertLess(clock[0]-120.,2.5)

    def test_severe_turn_failure_does_not_authorize_another_motion(self):
        g,_=fixture(offset=0.);g.rotation_fault=np.zeros(3)
        g.rotation_recovered=Gateway.rotation_recovered.__get__(g)
        g.stopped=lambda:False
        self.assertFalse(g.rotation_recovered())
        g.stopped=lambda:True
        g.odom.pose.pose.orientation.y=math.sin(math.radians(14.)/2)
        g.odom.pose.pose.orientation.w=math.cos(math.radians(14.)/2)
        self.assertFalse(g.rotation_recovered())
        g.odom.pose.pose.orientation.y=0.;g.odom.pose.pose.orientation.w=1.
        g.position=lambda:np.array([0.,0.,-.1])
        self.assertFalse(g.rotation_recovered())
        g.position=lambda:np.zeros(3)
        self.assertTrue(g.rotation_recovered());self.assertIsNone(g.rotation_fault)


if __name__=='__main__':unittest.main()
