"""The same recovery transaction against SCAN/EGO protocol fixtures."""
import copy
import importlib.util
import json
import os
from pathlib import Path
import time
import unittest

os.environ['ROS_DOMAIN_ID']=os.environ.get('LOCAL_RECOVERY_TEST_DOMAIN','223')
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from scan_planner.msg import GoalRequest,ExecutionState,Bspline
from scan_planner.srv import ChooseLocalEscape
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

spec=importlib.util.spec_from_file_location('local_recovery_owner',Path(__file__).resolve().parents[1]/'tools/local_recovery_owner.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


class RecoveryTest(unittest.TestCase):
    def setUp(self):
        rclpy.init();self.owner=module.RecoveryOwner();self.node=Node('native_recovery_fixture')
        self.executor=SingleThreadedExecutor();self.executor.add_node(self.owner);self.executor.add_node(self.node)
        self.execution=self.node.create_publisher(ExecutionState,'/scan/execution_state',10)
        self.request=self.node.create_publisher(GoalRequest,'/scan/recovery_goal/request',10)
        self.cancel=self.node.create_publisher(String,'/scan/recovery_goal/cancel',10)
        self.forwarded=self.node.create_publisher(GoalRequest,'/scan/goal_request',10)
        self.ack=self.node.create_publisher(PoseStamped,'/scan/goal_completed',10)
        self.failure=self.node.create_publisher(String,'/scan/goal_plan_failed',10)
        self.action_result=self.node.create_publisher(String,'/scan/recovery_reverse_result',10)
        self.spline=self.node.create_publisher(Bspline,'/scan/planning/bspline',10)
        self.results=[];self.receipts=[];self.goals=[];self.actions=[];self.selections=[];self.pending=[]
        self.node.create_subscription(String,'/scan/recovery_goal/result',lambda m:self.results.append(json.loads(m.data)),10)
        self.node.create_subscription(PoseStamped,'/scan/recovery_goal/completed',self.receipts.append,10)
        self.node.create_subscription(GoalRequest,'/scan/waypoint_request',self.goal,10)
        self.node.create_subscription(String,'/scan/recovery_escape_request',self.action,10)
        self.node.create_service(ChooseLocalEscape,'/scan/choose_local_escape',self.choose)
        self.safe_exit=True;self.nav_success=2;self.hold_action=False;self.stopped=True;self.first_busy=False
        self.position=[0.,0.,.4]
        self.spin(.3)

    def tearDown(self):
        self.executor.shutdown();self.owner.destroy_node();self.node.destroy_node();rclpy.shutdown()

    def spin(self,seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            m=ExecutionState();m.header.frame_id='map';m.header.stamp=self.node.get_clock().now().to_msg();m.pose_stamp=m.header.stamp
            m.pose.orientation.w=1.;m.pose.position.x,m.pose.position.y,m.pose.position.z=self.position
            m.stopped=self.stopped;self.execution.publish(m)
            due=[v for at,v in self.pending if at<=time.monotonic()]
            self.pending=[(at,v) for at,v in self.pending if at>time.monotonic()]
            for callback in due:callback()
            self.executor.spin_once(timeout_sec=.005)

    def wait(self,predicate,timeout=5.):
        until=time.monotonic()+timeout
        while time.monotonic()<until:
            if predicate():return
            self.spin(.02)
        self.fail(str(self.owner.task))

    def start(self):
        m=GoalRequest();m.goal_id=7;m.attempt_id=9;m.has_xy_tolerance=True;m.xy_tolerance=.15
        m.target.header.frame_id='map';m.target.header.stamp=self.node.get_clock().now().to_msg()
        m.target.pose.position.x=2.;m.target.pose.position.z=.4;m.target.pose.orientation.w=1.
        self.parent=module.stamp(m.target.header.stamp);self.request.publish(m);return m

    def goal(self,m):
        self.assertFalse(m.reference_points,'native backend must generate its own local route')
        self.goals.append(copy.deepcopy(m));forward=copy.deepcopy(m)
        # SCAN's waypoint coordinator legitimately replaces the input stamp.
        identity=module.stamp(m.target.header.stamp)+17
        forward.target.header.stamp.sec=identity//10**9;forward.target.header.stamp.nanosec=identity%10**9
        self.forwarded.publish(forward)
        spline=Bspline();spline.goal_stamp_ns=identity;self.spline.publish(spline)
        if self.first_busy and len(self.goals)==1:
            self.pending.append((time.monotonic()+.05,lambda:self.failure.publish(String(data=str(identity)+'|ego_task_busy'))))
            return
        if len(self.goals)>=self.nav_success:
            def done():
                self.position=[2.,0.,.4];self.ack.publish(forward.target)
        else:
            def done():self.failure.publish(String(data=str(identity)+'|native_planning_failed'))
        self.pending.append((time.monotonic()+.05,done))

    def choose(self,request,response):
        self.selections.append(copy.deepcopy(request))
        self.assertTrue(request.candidates)
        for p in request.candidates:
            dx=p.x-request.origin.pose.position.x;dy=p.y-request.origin.pose.position.y
            self.assertTrue(dx<=1e-6 or abs(dy)>abs(dx),'only reverse/side exits')
        response.success=self.safe_exit;response.reason='native_exit' if self.safe_exit else 'native_no_safe_exit'
        if self.safe_exit:response.target=request.candidates[0]
        return response

    def action(self,m):
        self.assertFalse(self.receipts,'an intermediate exit cannot complete the parent goal')
        self.actions.append(m.data)
        if not self.hold_action:
            parts=m.data.split('|');self.position[:2]=list(map(float,parts[3:5]))
            self.pending.append((time.monotonic()+.05,lambda:self.action_result.publish(String(data=parts[0]+'|succeeded'))))

    def test_native_replan_after_exit_has_one_final_receipt(self):
        for backend in ('scan','ego'):
            self.owner.backend=backend;self.results.clear();self.receipts.clear();self.goals.clear();self.actions.clear()
            self.start();self.wait(lambda:bool(self.results))
            self.assertTrue(self.results[-1]['success']);self.assertEqual(self.results[-1]['rounds'],1)
            self.assertEqual(len(self.goals),2);self.assertEqual(len(self.actions),1)
            self.assertEqual(module.stamp(self.receipts[-1].header.stamp),self.parent)
        self.assertFalse(self.owner.get_publishers_info_by_topic('/cmd_vel'))

    def test_three_exits_and_four_native_attempts_then_failure(self):
        self.nav_success=999;self.start();self.wait(lambda:bool(self.results))
        self.assertFalse(self.results[-1]['success']);self.assertEqual(self.results[-1]['rounds'],3)
        self.assertEqual(len(self.goals),4);self.assertEqual(len(self.actions),3);self.assertFalse(self.receipts)

    def test_no_safe_exit_never_sends_motion(self):
        self.safe_exit=False;self.start();self.wait(lambda:bool(self.results))
        self.assertEqual(len(self.selections),3);self.assertFalse(self.actions)
        self.assertFalse(self.results[-1]['success']);self.assertEqual(self.results[-1]['rounds'],3)

    def test_cancel_waits_for_new_stopped_feedback(self):
        self.hold_action=True;self.start();self.wait(lambda:bool(self.actions))
        self.stopped=False;self.spin(.05);self.cancel.publish(String(data=str(self.parent)))
        self.spin(.15);self.assertFalse(self.results);self.assertFalse(self.receipts)
        self.stopped=True;self.wait(lambda:bool(self.results))
        self.assertFalse(self.results[-1]['success']);self.assertEqual(len(self.goals),1)

    def test_admission_busy_is_not_a_failed_recovery_round(self):
        self.first_busy=True;self.start();self.wait(lambda:bool(self.results))
        self.assertTrue(self.results[-1]['success']);self.assertEqual(self.results[-1]['rounds'],0)
        self.assertEqual(len(self.goals),2);self.assertFalse(self.actions)

    def test_stop_timeout_keeps_ownership_until_feedback_confirms_stop(self):
        self.owner.stop_timeout=.12;self.owner.handoff_grace=.01
        self.hold_action=True;self.start();self.wait(lambda:bool(self.actions))
        self.stopped=False;self.spin(.03);self.cancel.publish(String(data=str(self.parent)))
        self.spin(.5)
        self.assertEqual(self.owner.task['phase'],'stop_unconfirmed')
        self.assertFalse(self.results);self.assertEqual(len(self.goals),1)
        self.stopped=True;self.wait(lambda:bool(self.results))
        self.assertFalse(self.results[-1]['success'])


if __name__=='__main__':unittest.main()
