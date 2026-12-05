#!/usr/bin/python3
"""Backend-owned goal recovery. This node never publishes velocities.

Both SCAN and EGO expose the same native task/escape protocol. Map admission,
spline generation, primitive execution and command ownership stay in the backend.
Only one final receipt is emitted for the parent recovery transaction.
"""
import copy
import json
import math
import time
from collections import OrderedDict

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import PoseStamped,Point
from std_msgs.msg import String
from scan_planner.msg import GoalRequest,ExecutionState,Bspline
from scan_planner.srv import ChooseLocalEscape


def stamp(value):
    return value.sec*1000000000+value.nanosec


class RecoveryOwner(Node):
    def __init__(self):
        super().__init__('local_recovery_owner')
        p=lambda name,value:self.declare_parameter(name,value).value
        self.frame=p('frame_id','map');self.backend=p('backend','scan')
        self.max_rounds=int(p('max_rounds',3))
        self.plan_timeout=float(p('plan_timeout',8.))
        self.navigation_timeout=float(p('navigation_timeout',45.))
        self.action_timeout=float(p('action_timeout',15.))
        self.stop_timeout=float(p('stop_timeout',8.))
        self.sensor_timeout=float(p('sensor_timeout',.5))
        self.service_timeout=float(p('service_timeout',2.))
        self.total_timeout=float(p('total_timeout',180.))
        self.handoff_grace=float(p('handoff_grace',.25))
        self.distances=list(p('exit_distances',[.35,.5,.2]))
        if not 1<=self.max_rounds<=10 or not self.distances or not all(
            math.isfinite(x) and .2<=x<=.6 for x in self.distances):raise ValueError('invalid recovery budget')
        if not all(math.isfinite(x) and x>0 for x in (self.plan_timeout,self.navigation_timeout,
            self.action_timeout,self.stop_timeout,self.sensor_timeout,self.service_timeout,self.total_timeout,self.handoff_grace)):
            raise ValueError('invalid recovery timeouts')
        self.task=None;self.state=None;self.state_at=0.;self.sequence=0;self.last_id=0;self.last_parent=0
        self.history=OrderedDict()
        self.goal=self.create_publisher(GoalRequest,'/scan/waypoint_request',10)
        self.escape=self.create_publisher(String,'/scan/recovery_escape_request',10)
        self.cancel_nav=self.create_publisher(String,'/scan/goal_plan_failed',10)
        self.cancel_action=self.create_publisher(String,'/scan/recovery_action_cancel',10)
        self.completed=self.create_publisher(PoseStamped,'/scan/recovery_goal/completed',10)
        self.failed=self.create_publisher(String,'/scan/recovery_goal/failed',10)
        latched=QoSProfile(depth=16,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.result=self.create_publisher(String,'/scan/recovery_goal/result',latched)
        self.status=self.create_publisher(String,'/scan/recovery_goal/status',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.client=self.create_client(ChooseLocalEscape,'/scan/choose_local_escape')
        self.create_subscription(GoalRequest,'/scan/recovery_goal/request',self.start,10)
        self.create_subscription(String,'/scan/recovery_goal/cancel',self.cancel,10)
        self.create_subscription(ExecutionState,'/scan/execution_state',self.execution,10)
        self.create_subscription(GoalRequest,'/scan/waypoint_request',self.seen_goal,10)
        self.create_subscription(GoalRequest,'/scan/goal_request',self.admitted,10)
        self.create_subscription(PoseStamped,'/scan/goal_completed',self.arrived,10)
        self.create_subscription(String,'/scan/goal_plan_failed',self.navigation_failed,10)
        self.create_subscription(String,'/scan/recovery_reverse_result',self.action_result,10)
        self.create_subscription(String,'/scan/recovery_action_state',self.action_state,10)
        self.create_subscription(Bspline,'/scan/planning/bspline',self.spline,10)
        self.create_timer(.05,self.tick)

    def now(self):return self.get_clock().now().nanoseconds*1e-9

    def identity(self):
        self.last_id=max(self.last_id+1,self.get_clock().now().nanoseconds,
                         self.state.goal_stamp_ns+1 if self.state else 1)
        return self.last_id

    def execution(self,m):
        if m.header.frame_id!=self.frame:return
        self.state=m;self.state_at=time.monotonic();self.sequence+=1

    def fresh(self):
        if not self.state or time.monotonic()-self.state_at>self.sensor_timeout:return False
        age=self.now()-stamp(self.state.pose_stamp)*1e-9
        return 0<=age<=self.sensor_timeout

    def stopped(self):
        return self.fresh() and self.state.stopped and max(abs(v) for v in (
            self.state.command.linear.x,self.state.command.linear.y,self.state.command.angular.z))<.001

    def seen_goal(self,m):self.last_id=max(self.last_id,stamp(m.target.header.stamp))

    def start(self,m):
        identity=stamp(m.target.header.stamp)
        if identity in self.history:
            self.result.publish(String(data=self.history[identity]));return
        if self.task:
            if self.task['id']!=identity:self.publish_result(identity,False,0,'local_recovery_busy')
            return
        p=m.target.pose.position
        if (identity<=self.last_parent or identity<=0 or m.target.header.frame_id!=self.frame or
            not all(math.isfinite(v) for v in (p.x,p.y,p.z)) or
            (not m.has_xy_tolerance or not math.isfinite(m.xy_tolerance) or not GoalRequest.MIN_XY_TOLERANCE<=m.xy_tolerance<=GoalRequest.MAX_XY_TOLERANCE)):
            self.publish_result(identity,False,0,'local_recovery_invalid_request');return
        self.last_parent=identity;self.last_id=max(identity,self.last_id)
        self.task=dict(id=identity,request=copy.deepcopy(m),round=0,child=0,
            phase='initial_stop',began=self.now(),at=self.now(),planned=False,reason='',
            sequence=self.sequence,tried=[],next='navigate',cancelled=False)

    def phase(self,phase):
        self.task['phase']=phase;self.task['at']=self.now();self.task['wall_at']=time.monotonic()

    def navigate(self):
        t=self.task;req=copy.deepcopy(t['request']);identity=self.identity()
        req.target.header.stamp.sec=identity//1000000000;req.target.header.stamp.nanosec=identity%1000000000
        req.reference_points=[]  # Let the backend plan locally to the real destination.
        t.update(child=identity,planned=False,sequence=self.sequence,child_kind='navigate')
        self.phase('navigate');self.goal.publish(req)

    def admitted(self,m):
        self.last_id=max(self.last_id,stamp(m.target.header.stamp))
        if (self.task and self.task['phase']=='navigate' and m.goal_id==self.task['request'].goal_id and
            m.attempt_id==self.task['request'].attempt_id and m.waypoint_index==self.task['request'].waypoint_index):
            self.task['child']=stamp(m.target.header.stamp)

    def spline(self,m):
        if self.task and self.task['phase']=='navigate' and m.goal_stamp_ns==self.task['child']:
            self.task['planned']=True

    def drain(self,next_phase,reason):
        t=self.task;t.update(next=next_phase,reason=reason,sequence=self.sequence)
        self.phase('drain')

    def arrived(self,m):
        if not self.task or self.task['phase']!='navigate' or stamp(m.header.stamp)!=self.task['child']:return
        # Native arrival is necessary; actual stop/ownership release still precedes the next task.
        self.drain('success','local_recovery_arrived')

    def navigation_failed(self,m):
        if not self.task or self.task['phase'] not in ('navigate','action'):return
        if m.data.split('|')[0]!=str(self.task['child']):return
        reason=m.data.partition('|')[2]
        if reason in ('ego_task_busy','scan_motion_task_busy','scan_navigation_active'):
            since=self.task.setdefault('busy_since',time.monotonic())
            if time.monotonic()-since<=self.stop_timeout:
                self.drain('navigate' if self.task['phase']=='navigate' else 'escape',reason);return
        self.task.pop('busy_since',None)
        self.drain('escape',reason)

    def action_state(self,m):
        if not self.task or self.task['phase']!='action':return
        fields=m.data.split('|')
        if fields[0]==str(self.task['child']) and len(fields)>1 and fields[1]=='finished':
            self.task['action_released']=True

    def action_result(self,m):
        if not self.task or self.task['phase']!='action' or m.data.split('|')[0]!=str(self.task['child']):return
        reason=m.data.partition('|')[2]
        # Result is emitted after executor release in both backends.
        self.drain('navigate' if reason=='succeeded' else 'escape',reason)

    def candidates(self):
        t=self.task;p=self.state.pose.position;q=self.state.pose.orientation
        heading=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        choices=[]
        for length in self.distances:
            for angle in (math.pi,math.pi/2,-math.pi/2):
                x=p.x+length*math.cos(heading+angle);y=p.y+length*math.sin(heading+angle)
                if any(math.hypot(x-a,y-b)<.10 for a,b in t['tried']):continue
                point=Point(x=x,y=y,z=p.z)
                choices.append(point)
        return choices

    def select_escape(self):
        t=self.task
        if t['round']>=self.max_rounds:self.finish(False,'local_recovery_exhausted:'+t['reason']);return
        t['round']+=1
        if not self.client.service_is_ready():
            self.drain('escape','local_escape_service_unavailable');return
        request=ChooseLocalEscape.Request();request.origin.header.frame_id=self.frame
        request.origin.header.stamp=self.get_clock().now().to_msg();request.origin.pose=self.state.pose
        request.xy_tolerance=t['request'].xy_tolerance
        request.candidates=self.candidates()
        if not request.candidates:self.drain('escape','local_escape_candidates_exhausted');return
        t['origin']=copy.deepcopy(request.origin)
        t['future']=self.client.call_async(request);self.phase('select_escape')

    def selected(self):
        t=self.task;future=t['future']
        if not future.done():
            if self.now()-t['at']>self.service_timeout:
                self.client.remove_pending_request(future);self.drain('escape','local_escape_service_timeout')
            return
        try:reply=future.result()
        except Exception:
            self.drain('escape','local_escape_service_error');return
        if not reply.success:
            if reply.reason in ('scan_motion_stopping','scan_escape_active','scan_navigation_active','ego_motion_task_busy','ego_escape_motion_not_stopped'):
                since=t.setdefault('busy_since',time.monotonic())
                if time.monotonic()-since<=self.stop_timeout:
                    t['round']-=1;self.drain('escape',reply.reason);return
            self.drain('escape',reply.reason);return
        t.pop('busy_since',None)
        p=t['origin'].pose.position;actual=self.state.pose.position;q=t['origin'].pose.orientation
        if not self.stopped() or math.dist((p.x,p.y),(actual.x,actual.y))>t['request'].xy_tolerance:
            self.drain('escape','local_escape_origin_moved');return
        heading=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        target=reply.target
        if not all(math.isfinite(v) for v in (target.x,target.y,target.z)) or not .2-1e-6<=math.hypot(target.x-p.x,target.y-p.y)<=.6+1e-6:
            self.drain('escape','local_escape_invalid_proposal');return
        identity=self.identity();t.update(child=identity,action_released=False,child_kind='action')
        t['tried'].append((target.x,target.y));self.phase('action')
        self.escape.publish(String(data=f'{identity}|{p.x:.9f}|{p.y:.9f}|{target.x:.9f}|{target.y:.9f}|{heading:.9f}|shift|xy_tolerance={t["request"].xy_tolerance:.17g}'))

    def cancel(self,m):
        if not self.task or m.data.split('|')[0]!=str(self.task['id']):return
        self.abort('local_recovery_cancelled')

    def abort(self,reason):
        t=self.task
        phase=t['phase'];identity=t['child'];t['cancelled']=True
        self.drain('failed',reason)
        if phase=='navigate':self.cancel_nav.publish(String(data=f'{identity}|{reason}'))
        elif phase=='action':self.cancel_action.publish(String(data=str(identity)))
        elif phase=='select_escape':self.client.remove_pending_request(t['future'])

    def publish_result(self,identity,success,rounds,reason):
        message=json.dumps(dict(request_id=identity,backend=self.backend,success=success,rounds=rounds,reason=reason))
        self.result.publish(String(data=message));self.history[identity]=message
        while len(self.history)>32:self.history.popitem(last=False)

    def finish(self,success,reason):
        t=self.task
        self.publish_result(t['id'],success,t['round'],reason)
        if success:
            receipt=copy.deepcopy(t['request'].target)
            receipt.pose=copy.deepcopy(self.state.pose)
            self.completed.publish(receipt)
        else:self.failed.publish(String(data=str(t['id'])+'|'+reason))
        self.task=None

    def tick(self):
        if not self.task:return
        t=self.task;elapsed=self.now()-t['at']
        self.status.publish(String(data=json.dumps(dict(request_id=t['id'],backend=self.backend,
            phase=t['phase'],rounds=t['round'],child_id=t['child'],reason=t['reason']))))
        if self.now()-t['began']>self.total_timeout and not t['cancelled']:
            self.abort('local_recovery_timeout');return
        if t['phase'] in ('initial_stop','drain'):
            if (self.sequence>t['sequence'] and self.stopped() and
                (t['phase']=='initial_stop' or time.monotonic()-t.get('wall_at',0.)>=self.handoff_grace)):
                if t['next']=='success':self.finish(True,t['reason'])
                elif t['next']=='failed':self.finish(False,t['reason'])
                elif t['next']=='navigate':self.navigate()
                else:self.select_escape()
            elif elapsed>self.stop_timeout:
                # Never start the next motion when stop cannot be established.
                if not t['cancelled']:self.abort('local_recovery_stop_timeout')
                else:
                    # A timeout is not a stop certificate. Retain the slot,
                    # keep cancellation alive, and expose the blocked handoff.
                    self.phase('stop_unconfirmed')
        elif t['phase']=='stop_unconfirmed':
            if self.stopped():self.finish(False,t['reason']+':stop_confirmed_after_timeout')
            elif elapsed>.5:
                publisher=self.cancel_action if t.get('child_kind')=='action' else self.cancel_nav
                payload=str(t['child']) if t.get('child_kind')=='action' else str(t['child'])+'|local_recovery_stop_unconfirmed'
                publisher.publish(String(data=payload));t['at']=self.now()
        elif t['phase']=='navigate':
            budget=self.navigation_timeout if t['planned'] else self.plan_timeout
            if elapsed>budget:
                identity=t['child'];self.drain('escape','local_navigation_timeout')
                self.cancel_nav.publish(String(data=f'{identity}|local_navigation_timeout'))
        elif t['phase']=='select_escape':self.selected()
        elif t['phase']=='action' and elapsed>self.action_timeout:
            identity=t['child'];self.drain('escape','local_recovery_action_timeout')
            self.cancel_action.publish(String(data=str(identity)))


def main():
    rclpy.init();node=RecoveryOwner()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        if rclpy.ok() and node.task:node.abort('local_recovery_owner_shutdown')
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
