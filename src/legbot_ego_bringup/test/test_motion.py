import math
import unittest
import numpy as np
from legbot_ego_bringup.motion import Axis,segment_clear


class MotionTest(unittest.TestCase):
    def test_acceleration_jerk_and_zero_output(self):
        for speed,acc,jerk in ((.25,.3,1.),(.35,.5,2.),(.5,.5,2.)):
            a=Axis(speed,acc,jerk);last_v=last_a=0.
            for i in range(500):
                v=a.step(speed if i<200 else 0.,.02);dv=(v-last_v)/.02
                self.assertLessEqual(abs(v),speed+1e-7)
                self.assertLessEqual(abs(dv),acc+1e-7)
                self.assertLessEqual(abs(dv-last_a)/.02,jerk+1e-7)
                last_v,last_a=v,dv
            self.assertEqual(a.v,0.)

    def test_short_turn_and_full_circle_finish_without_creep(self):
        for speed in (.35,.5):
            for target in (.15,-.15,.35,-.35,math.pi/2,-math.pi/2,2*math.pi):
                with self.subTest(speed=speed,target=target):
                    a=Axis(speed,.5,2.);position=0.;brake=False
                    for _ in range(1600):
                        remaining=target-position
                        if abs(remaining)<=.06:brake=True
                        v=a.step(0. if brake else a.reference(remaining,.06),.02)
                        position+=v*.02
                        if brake and a.v==0.:break
                    self.assertEqual(a.v,0.)
                    self.assertEqual(a.a,0.)
                    self.assertLessEqual(abs(position-target),.12)

    def test_thin_obstacle_between_endpoint_samples_is_rejected(self):
        self.assertFalse(segment_clear([[.305,0.,.5]],[0.,0.,.5],[.6,0.,.5],.1))

    def test_already_in_native_inflation_is_not_silently_cleared(self):
        self.assertFalse(segment_clear([[0.,0.,.5]],[0.,0.,.5],[.6,0.,.5],.1))

    def test_safe_lateral_reverse_and_another_height(self):
        points=np.array([[1.,0.,.5],[0.,.3,1.5]])
        self.assertTrue(segment_clear(points,[0.,0.,.5],[0.,.6,.5],.1))
        self.assertTrue(segment_clear(points,[0.,0.,.5],[-.6,0.,.5],.1))

    def test_centerline_clear_but_body_sweep_blocked(self):
        points=[[.3,.25,.5]]
        self.assertTrue(segment_clear(points,[0.,0.,.5],[.6,0.,.5],.1))
        self.assertFalse(segment_clear(points,[0.,0.,.5],[.6,0.,.5],.1,.3,.05))


if __name__=='__main__':unittest.main()
