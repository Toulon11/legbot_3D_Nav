"""Serial task transport. Native navigation velocities pass through unchanged."""
import copy
import math
import time
from collections import OrderedDict,deque
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path, Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, String, Float64
from ego_planner.msg import TaskRequest, TaskEvent, Bspline
from scan_planner.msg import GoalRequest, ObservationRequest, ObservationResult, ExecutionState, Bspline as CompatSpline
from scan_planner.srv import ChooseLocalEscape
from .motion import Axis,segment_clear
from .rotation_safety import tilt,support_patch,drift_budget,SupportHistory


def stamp(m):
    return m.sec*1000000000+m.nanosec


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class Gateway(Node):
    def __init__(self):
        super().__init__('ego_task_gateway')
        p=lambda k,v:self.declare_parameter(k,v).value
        self.frame=p('frame_id','map');self.odom_topic=p('odom_topic','/slam/global_odometry_base')
        self.timeout=float(p('sensor_timeout',.5))
        self.progress_timeout=float(p('execution_progress_timeout',8.))
        self.planning_timeout=float(p('navigation_planning_timeout',15.))
        self.turn_speed=float(p('observation_yaw_speed',.35));self.turn_acc=float(p('observation_yaw_acceleration',.5))
        self.radius=float(p('observation_rotation_radius',.45));self.half_height=float(p('observation_half_height',.15))
        self.z_tol=float(p('arrival_z_tolerance',.25))
        self.heading_tol=float(p('observation_heading_tolerance',.06))
        self.turn_jerk=float(p('observation_yaw_jerk',2.))
        self.turn_response_gain=float(p('observation_yaw_response_gain',.5))
        self.voxel=float(p('map_resolution',.1))
        self.inflation=float(p('native_inflation',.1));self.vertical_inflation=float(p('native_vertical_inflation',.1))
        self.body_radius=float(p('recovery_body_radius',.35));self.body_margin=float(p('recovery_margin',.05))
        self.escape_speed=float(p('recovery_speed',.25));self.escape_acc=float(p('recovery_acceleration',.3))
        self.escape_jerk=float(p('recovery_jerk',1.))
        self.escape_timeout=float(p('recovery_timeout',12.))
        self.handoff_timeout=float(p('handoff_timeout',8.))
        self.velocity_window=float(p('state_velocity_window',.15))
        self.hold_speed=float(p('observation_hold_speed',.15));self.hold_acc=float(p('observation_hold_acceleration',.2))
        self.hold_jerk=float(p('observation_hold_jerk',1.));self.task_tolerance=None
        self.reference_height=float(p('robot_reference_height',.32))
        self.support_height_limit=float(p('observation_support_height_limit',.065))
        self.turn_height_limit=float(p('observation_height_change_limit',.04))
        self.turn_tilt_limit=math.radians(float(p('observation_tilt_limit_deg',10.)))
        self.require_activation=bool(p('require_activation',False))
        self.cloud_topic=p('cloud_topic','/slam/global_cloud_registered')
        self.support_cloud_topic=p('support_cloud_topic','/ground_lidar/points_registered')
        for value in (self.timeout,self.progress_timeout,self.planning_timeout,self.turn_speed,self.turn_acc,self.radius,self.half_height,self.z_tol):
            if not math.isfinite(value) or value<=0:raise ValueError('gateway limits must be finite and positive')
        for value in (self.heading_tol,self.turn_jerk,self.voxel,self.escape_speed,self.escape_acc,
                      self.escape_jerk,self.escape_timeout,self.handoff_timeout,self.velocity_window,
                      self.hold_speed,self.hold_acc,self.hold_jerk):
            if not math.isfinite(value) or value<=0:raise ValueError('auxiliary motion limits must be finite and positive')
        for value in (self.reference_height,self.support_height_limit,self.turn_height_limit,self.turn_tilt_limit):
            if not math.isfinite(value) or value<=0:raise ValueError('invalid rotation support/protection limit')
        for value in (self.inflation,self.vertical_inflation,self.body_radius,self.body_margin):
            if not math.isfinite(value) or value<0:raise ValueError('invalid native inflation/body envelope')
        if not math.isfinite(self.turn_response_gain) or self.turn_response_gain<0.:
            raise ValueError('invalid rotation response gain')
        self.active=None;self.obs=None;self.odom=None;self.odom_at=0.;self.cloud_at=0.;self.points=[]
        self.motion=None;self.proposal=None;self.last_action=0;self.activation=0
        self.sensor_at=0.;self.sensor_stamp=0;self.measured_yaw_speed=0.
        self.pose_history=deque(maxlen=128)
        self.support_points=np.empty((0,3));self.support_at=0.;self.support_revision=0;self.support_cache=None
        self.support_history=SupportHistory(self.voxel)
        self.support_sensor_stamps={}
        self.rotation_fault=None
        self.action_enabled=0;self.action_release=0;self.aux=None
        self.last_command=Twist();self.traj_id=0;self.velocity=(0.,0.,0.)
        self.nav_ready=False;self.raw=Twist();self.raw_at=0.;self.ready=False;self.stop_until=0.
        self.planned_at=None;self.execution_started=None
        self.observation_history=OrderedDict();self.goal_tolerances=OrderedDict();self.last_goal=0;self.last_obs=0
        latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.execution=self.create_publisher(ExecutionState,'/scan/execution_state',10)
        self.spline=self.create_publisher(CompatSpline,'/scan/planning/bspline',10)
        self.create_service(ChooseLocalEscape,'/scan/choose_local_escape',self.choose_escape)
        self.cmd=self.create_publisher(Twist,'/cmd_vel',10)
        self.request=self.create_publisher(TaskRequest,'/ego/task/request',10)
        self.cancel=self.create_publisher(String,'/ego/task/cancel',10)
        self.goal=self.create_publisher(PoseStamped,'/scan/goal',10)
        self.forwarded=self.create_publisher(GoalRequest,'/scan/goal_request',10)
        self.admitted=self.create_publisher(GoalRequest,'/scan/navigation_admitted',10)
        self.ack=self.create_publisher(PoseStamped,'/scan/goal_completed',10)
        self.failure=self.create_publisher(String,'/scan/goal_plan_failed',10)
        self.action_state=self.create_publisher(String,'/scan/recovery_action_state',10)
        self.reverse_result=self.create_publisher(String,'/scan/recovery_reverse_result',10)
        self.turn_result=self.create_publisher(String,'/scan/recovery_turn_result',10)
        self.navigation_released=self.create_publisher(String,'/scan/navigation_released',10)
        self.plan=self.create_publisher(Bool,'/scan/plan_ready',latched)
        self.task=self.create_publisher(Bool,'/scan/task_active',latched)
        self.result=self.create_publisher(ObservationResult,'/scan/observation/result',latched)
        self.create_subscription(GoalRequest,'/scan/waypoint_request',self.on_goal,10)
        self.create_subscription(TaskEvent,'/ego/task/event',self.on_event,10)
        self.create_subscription(Bspline,'/ego/planning/bspline',self.on_spline,10)
        self.create_subscription(Twist,'/ego/native_cmd_vel',self.on_raw,10)
        self.create_subscription(Odometry,self.odom_topic,self.on_odom,qos_profile_sensor_data)
        self.create_subscription(PointCloud2,'/ego/grid_map/occupancy_inflate',self.on_cloud,qos_profile_sensor_data)
        self.create_subscription(PointCloud2,'/ego/grid_map/occupancy',self.on_support_cloud,qos_profile_sensor_data)
        self.create_subscription(PointCloud2,self.cloud_topic,self.on_sensor,qos_profile_sensor_data)
        if self.support_cloud_topic:
            self.create_subscription(PointCloud2,self.support_cloud_topic,self.on_support_sensor,qos_profile_sensor_data)
        self.create_subscription(Bool,'/go2/demo_ready',lambda m:setattr(self,'ready',m.data),latched)
        self.create_subscription(Float64,'/scan/task_xy_tolerance',self.on_tolerance,latched)
        self.create_subscription(ObservationRequest,'/scan/observation/request',self.on_observation,10)
        self.create_subscription(String,'/scan/observation/cancel',self.cancel_observation,10)
        self.create_subscription(String,'/scan/goal_plan_failed',self.external_failure,10)
        self.create_subscription(String,'/scan/recovery_turn_request',self.on_turn,10)
        self.create_subscription(String,'/scan/recovery_reverse_request',self.on_shift,10)
        self.create_subscription(String,'/scan/recovery_escape_request',lambda m:self.on_shift(m,True),10)
        self.create_subscription(String,'/scan/recovery_action_cancel',self.cancel_action,10)
        self.create_subscription(String,'/scan/recovery_action_enabled',lambda m:setattr(self,'action_enabled',int(m.data.split('|')[0])) if m.data.split('|')[0].isdigit() else None,10)
        self.create_subscription(String,'/scan/action_release_permit',lambda m:setattr(self,'action_release',int(m.data.split('|')[0])) if m.data.split('|')[0].isdigit() else None,10)
        self.create_subscription(String,'/scan/navigation_activation',lambda m:setattr(self,'activation',int(m.data)) if m.data.isdigit() else None,10)
        self.create_timer(.02,self.tick)
        self.plan.publish(Bool(data=False));self.task.publish(Bool(data=False))

    @staticmethod
    def valid_tolerance(value):
        return math.isfinite(value) and GoalRequest.MIN_XY_TOLERANCE<=value<=GoalRequest.MAX_XY_TOLERANCE

    def on_tolerance(self,m):
        if self.valid_tolerance(m.data):self.task_tolerance=m.data

    def observation_tolerance(self,request):
        value=request.xy_tolerance
        if value==0.:
            value=self.goal_tolerances.get(request.parent_goal_stamp_ns) if request.parent_goal_stamp_ns else self.task_tolerance
        if value is None or not self.valid_tolerance(value):raise ValueError('missing task XY tolerance')
        return value

    def action_fields(self,payload):
        fields=payload.split('|');tolerance=self.task_tolerance
        if fields[-1].startswith('xy_tolerance='):
            tolerance=float(fields.pop().split('=',1)[1])
        if tolerance is None or not self.valid_tolerance(tolerance):raise ValueError('missing task XY tolerance')
        return fields,tolerance

    def on_odom(self,m):
        if m.header.frame_id==self.frame:
            p=m.pose.pose.position;q=m.pose.pose.orientation
            if (not all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w)) or
                abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)>.01 or
                stamp(m.header.stamp)<=0 or (self.odom and stamp(m.header.stamp)<=stamp(self.odom.header.stamp))):return
            if self.odom:
                dt=(stamp(m.header.stamp)-stamp(self.odom.header.stamp))*1e-9
                if dt>0:
                    a=m.pose.pose.position;b=self.odom.pose.pose.position
                    if self.obs:self.obs['angle']+=math.remainder(yaw(m.pose.pose.orientation)-yaw(self.odom.pose.pose.orientation),2*math.pi)
                    if self.motion:self.motion['angle']+=math.remainder(yaw(m.pose.pose.orientation)-yaw(self.odom.pose.pose.orientation),2*math.pi)
            now=stamp(m.header.stamp)*1e-9
            self.pose_history.append((now,p.x,p.y,p.z,yaw(q)))
            old=next((p for p in reversed(self.pose_history) if now-p[0]>=self.velocity_window),self.pose_history[0])
            if now>old[0]:
                self.velocity=tuple((v-old[i+1])/(now-old[0]) for i,v in enumerate((p.x,p.y,p.z)))
                self.measured_yaw_speed=math.remainder(yaw(q)-old[4],2*math.pi)/(now-old[0])
            self.odom=m;self.odom_at=time.monotonic()

    def on_sensor(self,m):
        identity=stamp(m.header.stamp)
        self.on_support_sensor(m,'native')
        if m.header.frame_id==self.frame and m.width*m.height and identity>self.sensor_stamp:
            self.sensor_stamp=identity;self.sensor_at=time.monotonic()

    def on_support_sensor(self,m,source='ground'):
        identity=stamp(m.header.stamp)
        # The auxiliary ground LiDAR has its own timestamp sequence. It may
        # augment measured support, never substitute for native map freshness.
        key=source
        if (m.header.frame_id==self.frame and m.width*m.height and self.fresh() and
            abs(identity-stamp(self.odom.header.stamp))<500000000 and identity>self.support_sensor_stamps.get(key,0)):
            points=point_cloud2.read_points_numpy(m,field_names=('x','y','z'),skip_nans=True).reshape(-1,3)
            self.support_history.observe(points,self.position(),self.reference_height,self.support_height_limit,time.monotonic())
            self.support_sensor_stamps[key]=identity
            self.support_revision+=1

    def on_spline(self,m):
        if not self.active:return
        self.traj_id=m.traj_id
        out=CompatSpline()
        for field in ('order','traj_id','start_time','knots','pos_pts','yaw_pts','yaw_dt'):
            setattr(out,field,getattr(m,field))
        out.goal_stamp_ns=stamp(self.active[0].target.header.stamp)
        self.spline.publish(out)

    def on_cloud(self,m):
        if m.header.frame_id!=self.frame:return
        self.points=point_cloud2.read_points_numpy(m,field_names=('x','y','z'),skip_nans=True).reshape(-1,3)
        self.cloud_at=time.monotonic()

    def on_support_cloud(self,m):
        if m.header.frame_id!=self.frame:return
        self.support_points=point_cloud2.read_points_numpy(m,field_names=('x','y','z'),skip_nans=True).reshape(-1,3)
        self.support_at=time.monotonic();self.support_revision+=1

    def turn_support(self):
        if time.monotonic()-self.support_at>self.timeout:return False
        p=self.position();cache=self.support_cache
        # Bounded local query, shared between the 50 Hz rotation checks.
        if cache and cache[0]==self.support_revision and np.linalg.norm(p-cache[1])<.01:return cache[2]
        points=np.concatenate((self.support_points,self.support_history.points(time.monotonic())))
        result=support_patch(points,p,self.radius,self.voxel,self.reference_height,self.support_height_limit)
        self.support_cache=(self.support_revision,p,result)
        return result

    def on_raw(self,m):
        if not all(math.isfinite(v) for v in (m.linear.x,m.linear.y,m.linear.z,m.angular.x,m.angular.y,m.angular.z)):
            if self.active:
                identity=stamp(self.active[0].target.header.stamp);self.finish_nav();self.fail(identity,'ego_nonfinite_native_command')
            return
        self.raw=m;self.raw_at=time.monotonic()

    def fresh(self):
        return self.odom is not None and time.monotonic()-self.odom_at<self.timeout

    def fail(self,identity,reason):
        self.failure.publish(String(data=str(identity)+'|'+reason))

    def on_goal(self,m):
        identity=stamp(m.target.header.stamp)
        if identity<=self.last_goal:return
        if self.obs or self.active or self.motion or self.aux:
            self.fail(identity,'ego_task_busy');return
        # The prior task has already released ownership and published zero.
        # Admit planning during its short zero-command dwell; execution still
        # waits for stop_until in tick. Rejecting here can race the upstream
        # completion callback and strand an otherwise valid next goal.
        self.last_goal=identity
        if not m.has_xy_tolerance or not self.valid_tolerance(m.xy_tolerance):
            self.fail(identity,'ego_missing_or_invalid_task_tolerance');return
        if not self.ready or not self.fresh() or m.target.header.frame_id!=self.frame:
            self.fail(identity,'ego_inputs_not_ready');return
        if not self.rotation_recovered():
            self.fail(identity,'ego_rotation_unstable_pose');return
        req=TaskRequest(stamp_ns=identity,has_xy_tolerance=m.has_xy_tolerance,
                        xy_tolerance=m.xy_tolerance,z_tolerance=self.z_tol,preprocess_reference=m.preprocess_reference)
        req.reference.header=m.target.header
        for pt in m.reference_points:
            pose=PoseStamped();pose.header=m.target.header;pose.pose.position=pt;pose.pose.orientation.w=1.
            req.reference.poses.append(pose)
        if not req.reference.poses:req.reference.poses=[m.target]
        self.goal_tolerances[identity]=m.xy_tolerance
        while len(self.goal_tolerances)>32:self.goal_tolerances.popitem(last=False)
        self.active=(m,time.monotonic());self.nav_ready=False;self.raw_at=0.
        self.planned_at=None;self.execution_started=None
        self.navigation_pose_pause_at=None;self.navigation_resume_after=0.
        self.progress_anchor=self.position();self.progress_yaw=yaw(self.odom.pose.pose.orientation);self.progress_at=time.monotonic();self.translation_at=self.progress_at
        self.get_logger().info('EGO task admitted id=%d target=(%.3f,%.3f,%.3f) tolerance=%s execution_watchdog=progress_only'%(
            identity,m.target.pose.position.x,m.target.pose.position.y,m.target.pose.position.z,
            m.xy_tolerance if m.has_xy_tolerance else 'native'))
        self.forwarded.publish(m);self.goal.publish(m.target);self.admitted.publish(m)
        self.plan.publish(Bool(data=False));self.task.publish(Bool(data=True));self.request.publish(req)

    def on_event(self,m):
        if not self.active or stamp(self.active[0].target.header.stamp)!=m.stamp_ns:return
        if m.phase==TaskEvent.PLANNED:
            if not self.nav_ready:self.planned_at=time.monotonic()
            self.nav_ready=True;self.plan.publish(Bool(data=True))
        elif m.phase==TaskEvent.ARRIVED:
            target=copy.deepcopy(self.active[0].target)
            self.finish_nav();self.ack.publish(target)
        elif m.phase in (TaskEvent.FAILED,TaskEvent.CANCELLED):
            self.finish_nav();self.fail(m.stamp_ns,m.reason)

    def navigation_progress(self,now):
        request=self.active[0]
        # A progress threshold is evidence of movement, never another arrival
        # gate. Scale it with the one task tolerance rather than a second XY knob.
        moved=np.linalg.norm(self.position()[:2]-self.progress_anchor[:2])>=request.xy_tolerance*.2
        turned=abs(math.remainder(yaw(self.odom.pose.pose.orientation)-self.progress_yaw,2*math.pi))>=2*self.heading_tol
        if moved:
            self.progress_anchor=self.position();self.translation_at=now
        if moved or turned:
            self.progress_yaw=yaw(self.odom.pose.pose.orientation);self.progress_at=now
        # Turning is real progress during acquisition, but perpetual yaw changes
        # must not keep a navigation task alive without translation forever.
        return now-self.progress_at<=self.progress_timeout and now-self.translation_at<=2*self.progress_timeout

    def finish_nav(self):
        if self.active:
            identity=str(stamp(self.active[0].target.header.stamp))
            self.cancel.publish(String(data=identity));self.navigation_released.publish(String(data=identity))
        self.active=None;self.nav_ready=False;self.raw=Twist();self.stop_until=time.monotonic()+.15
        self.planned_at=None;self.execution_started=None
        self.navigation_pose_pause_at=None;self.navigation_resume_after=0.
        self.plan.publish(Bool(data=False));self.task.publish(Bool(data=False));self.cmd.publish(Twist())
        self.last_command=Twist()

    def external_failure(self,m):
        if self.active and m.data.split('|')[0]==str(stamp(self.active[0].target.header.stamp)):
            self.finish_nav()

    def turn_safe(self):
        if not self.map_fresh():return False
        if tilt(self.odom.pose.pose.orientation)>=self.turn_tilt_limit*.8 or not self.turn_support():return False
        p=self.odom.pose.pose.position
        points=np.asarray(self.points).reshape(-1,3)
        return not bool(np.any((np.abs(points[:,2]-p.z)<=max(0.,self.half_height-self.vertical_inflation)+self.voxel/2)&
            (np.hypot(points[:,0]-p.x,points[:,1]-p.y)<=max(0.,self.radius-self.inflation)+self.voxel/math.sqrt(2))))

    def rotation_recovered(self):
        if self.rotation_fault is None:return True
        if (self.fresh() and tilt(self.odom.pose.pose.orientation)<self.turn_tilt_limit*.8 and
            abs(self.position()[2]-self.rotation_fault[2])<self.turn_height_limit*.5 and self.stopped()):
            self.rotation_fault=None;return True
        return False

    def protect_turn(self,task):
        p=self.position();angle=tilt(self.odom.pose.pose.orientation)
        xy,z=drift_budget(p,task['origin'],self.velocity,task['tolerance'],task['turn'],self.turn_height_limit)
        task['speed_scale']=max(0.,min(1.,(task['tolerance']-xy)/(.5*task['tolerance']),
            (self.turn_height_limit-z)/(.5*self.turn_height_limit),
            (self.turn_tilt_limit-angle)/(.4*self.turn_tilt_limit)))
        reason=None
        if xy>=task['tolerance']:reason='observation_drift_braking_margin'
        if z>=self.turn_height_limit:reason='observation_height_deviation'
        if angle>=self.turn_tilt_limit:reason='observation_tilt_limit'
        if reason:
            task['failure']=task.get('failure') or reason;task['brake']=True
        if task.get('failure'):
            if 'safety_stop_at' not in task:
                self.get_logger().info('EGO rotation protection id=%s reason=%s drift_forecast=%.4f height_forecast=%.4f tilt_deg=%.2f' % (
                    task.get('id',task['req'].request_id if 'req' in task else 0),task['failure'],xy,z,math.degrees(angle)))
            task.setdefault('safety_stop_at',time.monotonic())
        # A measured collapse is an emergency stop, not a request to continue
        # turning while a normal jerk ramp drains. Preserve sole ownership.
        if angle>=self.turn_tilt_limit*1.2 or abs(p[2]-task['origin'][2])>=self.turn_height_limit*1.25:
            self.rotation_fault=task['origin'].copy()
            task['turn'].v=task['turn'].a=0.
            for axis in task['hold']:axis.v=axis.a=0.
        return task.get('safety_stop_at') is not None and time.monotonic()-task['safety_stop_at']>2.

    def corridor_clear(self,start,target):
        return segment_clear(self.points,start,target,self.voxel,
            max(0.,self.body_radius+self.body_margin-self.inflation),
            max(0.,self.half_height-self.vertical_inflation))

    def map_fresh(self):
        return self.fresh() and time.monotonic()-self.cloud_at<=self.timeout and (
            time.monotonic()-self.sensor_at<=self.timeout or not self.require_activation)

    def position(self):
        p=self.odom.pose.pose.position
        return np.array([p.x,p.y,p.z])

    def stopped(self):
        return max(abs(self.last_command.linear.x),abs(self.last_command.linear.y),abs(self.last_command.angular.z))<.001 and math.sqrt(sum(v*v for v in self.velocity))<.06 and abs(self.measured_yaw_speed)<.12

    def begin_aux(self,identity):
        self.aux=dict(id=identity,phase='acquire',began=time.monotonic(),result=None)
        self.action_state.publish(String(data=str(identity)+'|accepted'))
        self.task.publish(Bool(data=True));self.plan.publish(Bool(data=True))

    def aux_ready(self):
        a=self.aux
        if a['phase']=='acquire':
            self.action_state.publish(String(data=str(a['id'])+'|accepted'))
            if ((self.action_enabled==a['id'] or not self.require_activation) and
                time.monotonic()>=self.stop_until and self.stopped()):
                if self.obs:self.obs['origin']=self.position()
                a['phase']='running';return True
            if time.monotonic()-a['began']>self.handoff_timeout:
                if self.obs:self.end_observation('ego_action_activation_timeout')
                elif self.motion:self.end_motion('ego_action_activation_timeout')
            return False
        return a['phase']=='running'

    def finish_aux(self,callback):
        # Zero output precedes release; keep ownership until coordinator ack.
        self.cmd.publish(Twist());self.last_command=Twist()
        if self.aux:
            self.aux['phase']='release';self.aux['result']=callback;self.aux['release_at']=time.monotonic()
        else:callback()

    def release_aux(self):
        a=self.aux
        self.action_state.publish(String(data=str(a['id'])+'|await_release'))
        failed=None
        if self.action_release!=a['id'] and self.require_activation:
            if time.monotonic()-a['release_at']<=self.handoff_timeout:return
            failed='ego_action_release_timeout'
        self.action_state.publish(String(data=str(a['id'])+'|finished'))
        callback=a['result'];self.aux=None;self.stop_until=time.monotonic()+.15
        self.task.publish(Bool(data=False));self.plan.publish(Bool(data=False));callback(failed)

    def choose_escape(self,request,response):
        response.reason='ego_escape_no_safe_exit'
        tolerance=request.xy_tolerance or self.task_tolerance
        if tolerance is None or not self.valid_tolerance(tolerance):response.reason='ego_missing_or_invalid_task_tolerance';return response
        if self.active or self.obs or self.motion or self.aux:response.reason='ego_motion_task_busy';return response
        if not self.ready:response.reason='ego_escape_not_ready';return response
        if not self.map_fresh():response.reason='ego_escape_stale_map_or_pose';return response
        if not self.rotation_recovered():response.reason='ego_rotation_unstable_pose';return response
        if not self.stopped():response.reason='ego_escape_motion_not_stopped';return response
        p=request.origin.pose.position;q=request.origin.pose.orientation
        origin=np.array([p.x,p.y,p.z]);heading=yaw(q)
        if (request.origin.header.frame_id!=self.frame or not np.all(np.isfinite(origin)) or
            not all(math.isfinite(v) for v in (q.x,q.y,q.z,q.w,heading)) or
            abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)>.01 or
            np.linalg.norm((origin-self.position())[:2])>tolerance or abs(origin[2]-self.position()[2])>self.z_tol or
            abs(math.remainder(heading-yaw(self.odom.pose.pose.orientation),2*math.pi))>.1 or len(request.candidates)>256):
            response.reason='ego_escape_invalid_origin';return response
        candidates=[np.array([p.x,p.y,p.z]) for p in request.candidates]
        if not candidates:
            candidates=[origin+np.array([length*math.cos(heading+i*math.pi/4),length*math.sin(heading+i*math.pi/4),0.])
                        for length in (.6,.5,.35,.2) for i in range(8)]
        for target in candidates:
            length=np.linalg.norm(target[:2]-origin[:2])
            if not np.all(np.isfinite(target)) or not .2-1e-6<=length<=.6+1e-6 or abs(target[2]-origin[2])>.02:continue
            if self.corridor_clear(origin,target):
                self.proposal=dict(origin=origin,target=target,yaw=heading,created=time.monotonic(),tolerance=tolerance)
                response.success=True;response.reason='ego_escape_selected'
                response.target.x,response.target.y,response.target.z=map(float,target);return response
        self.proposal=None;return response

    def on_shift(self,m,leased=False):
        try:
            fields,tolerance=self.action_fields(m.data);identity=int(fields[0]);sx,sy,tx,ty,heading=map(float,fields[1:6])
            if len(fields) not in (6,7) or (len(fields)==7 and fields[6]!='shift'):raise ValueError()
        except (ValueError,IndexError):return
        if self.motion and self.motion['id']==identity:return
        if not self.rotation_recovered():self.fail(identity,'ego_rotation_unstable_pose');return
        if self.active or self.obs or self.motion or self.aux:self.fail(identity,'ego_motion_task_busy');return
        if identity<=max(self.last_action,self.last_goal) or not self.map_fresh() or not self.ready or not self.stopped():
            self.fail(identity,'ego_escape_requires_fresh_stopped_state');return
        origin=self.position();target=np.array([tx,ty,origin[2]])
        if not all(math.isfinite(v) for v in (sx,sy,tx,ty,heading)) or np.linalg.norm(origin[:2]-[sx,sy])>tolerance or not .2-1e-6<=np.linalg.norm(target[:2]-origin[:2])<=.6+1e-6 or abs(math.remainder(heading-yaw(self.odom.pose.pose.orientation),2*math.pi))>.1:
            self.fail(identity,'ego_invalid_escape');return
        if leased and (not self.proposal or abs(self.proposal['tolerance']-tolerance)>1e-9 or time.monotonic()-self.proposal['created']>2. or
            np.linalg.norm((self.proposal['origin']-origin)[:2])>tolerance or
            np.linalg.norm(self.proposal['target'][:2]-target[:2])>.005 or
            np.linalg.norm(self.proposal['origin'][:2]-[sx,sy])>.005 or
            abs(math.remainder(self.proposal['yaw']-heading,2*math.pi))>.01):
            self.fail(identity,'ego_escape_proposal_expired_or_changed');return
        if not self.corridor_clear(origin,target):self.fail(identity,'ego_escape_corridor_blocked');return
        self.last_action=identity;self.proposal=None
        self.motion=dict(id=identity,kind='shift',origin=origin,target=target,yaw=heading,angle=0.,
            began=time.monotonic(),brake=False,tolerance=tolerance,axis=Axis(self.escape_speed,self.escape_acc,self.escape_jerk),
            turn=Axis(self.turn_speed,self.turn_acc,self.turn_jerk),failure=None)
        self.begin_aux(identity)

    def on_turn(self,m):
        try:
            fields,tolerance=self.action_fields(m.data);identity=int(fields[0]);angle=float(fields[1])
            if len(fields)!=2 or not math.isfinite(angle) or not .01<=abs(angle)<=2*math.pi:raise ValueError()
        except (ValueError,IndexError):return
        if self.motion and self.motion['id']==identity:return
        if self.active or self.obs or self.motion or self.aux:self.fail(identity,'ego_motion_task_busy');return
        if identity<=max(self.last_action,self.last_goal) or not self.ready or not self.rotation_recovered() or not self.turn_safe() or not self.stopped():
            self.fail(identity,'ego_turn_requires_safe_stance');return
        self.last_action=identity
        self.motion=dict(id=identity,kind='turn',angle=0.,target_angle=angle,origin=self.position(),
                         began=time.monotonic(),brake=False,tolerance=tolerance,turn=Axis(self.turn_speed,self.turn_acc,self.turn_jerk),
                         hold=self.hold_axes(),failure=None)
        self.begin_aux(identity)

    def cancel_action(self,m):
        if self.motion and m.data.split('|')[0]==str(self.motion['id']):
            self.motion['failure']='cancelled';self.motion['brake']=True

    def end_motion(self,reason):
        task=self.motion;self.motion=None
        result=self.turn_result if task['kind']=='turn' else self.reverse_result
        self.finish_aux(lambda failed=None:result.publish(String(data=str(task['id'])+'|'+(failed or reason))))

    def observation_result(self,req,reason,success=False,views=0):
        r=ObservationResult();r.header.frame_id=self.frame;r.header.stamp=self.get_clock().now().to_msg()
        r.request_id=req.request_id;r.parent_goal_stamp_ns=req.parent_goal_stamp_ns
        r.success=success;r.action_completed=success;r.fresh_observation=success
        r.views_completed=views;r.reason=reason
        # Observed action completion is not proof that a target is clear.
        self.result.publish(r);self.observation_history[req.request_id]=r
        while len(self.observation_history)>32:self.observation_history.popitem(last=False)

    def on_observation(self,m):
        if m.request_id in self.observation_history:
            self.result.publish(self.observation_history[m.request_id]);return
        if self.obs and self.obs['req'].request_id==m.request_id:return
        if self.active or self.obs or self.motion or self.aux:
            self.observation_result(m,'observation_busy');return
        try:tolerance=self.observation_tolerance(m)
        except ValueError:self.observation_result(m,'observation_invalid_task_tolerance');return
        if not m.request_id or m.request_id<=self.last_obs or m.header.frame_id!=self.frame or len(m.headings)>16 or not all(
            math.isfinite(v) for v in (*m.headings,m.dwell,m.timeout)) or m.dwell<0 or m.timeout<0:
            self.observation_result(m,'observation_invalid_request');return
        self.last_obs=m.request_id
        if not self.rotation_recovered() or not self.turn_safe():
            self.observation_result(m,'observation_need_safe_stance');return
        headings=list(m.headings)
        center=yaw(self.odom.pose.pose.orientation)
        if not headings:
            headings=[center-.35,center+.35,center]
        targets=[];cursor=0.
        for heading in headings:
            cursor+=math.remainder(heading-center-cursor,2*math.pi);targets.append(cursor)
        if m.full_sweep:targets.append(cursor+2*math.pi)
        self.obs=dict(req=m,headings=targets,index=0,began=time.monotonic(),at=None,cloud_after=0.,
                      angle=0.,brake=False,tolerance=tolerance,origin=self.position(),turn=Axis(self.turn_speed,self.turn_acc,self.turn_jerk),hold=self.hold_axes())
        identity=max(self.get_clock().now().nanoseconds,self.last_action+1,self.last_goal+1)
        self.last_action=identity;self.begin_aux(identity)

    def cancel_observation(self,m):
        if self.obs and m.data==str(self.obs['req'].request_id):
            self.obs['failure']='cancelled';self.obs['brake']=True

    def end_observation(self,reason,success=False):
        task=self.obs;self.obs=None
        self.finish_aux(lambda failed=None:self.observation_result(task['req'],failed or reason,success and not failed,task['index']))

    def rotation_progress(self,task,now):
        target=task['headings'][task['index']] if 'headings' in task else task['target_angle']
        key=(task.get('index'),target)
        remaining=abs(target-task['angle'])
        if task.get('progress_target')!=key:
            task['progress_target']=key;task['best_angle_error']=remaining;task['angle_progress_at']=now
        if task['best_angle_error']-remaining>=self.heading_tol*.5:
            task['best_angle_error']=remaining;task['angle_progress_at']=now
        return now-task['angle_progress_at']<=self.progress_timeout

    def turn_command(self,task,error,dt):
        axis=task['turn']
        if abs(error)<=self.heading_tol:task['brake']=True
        reference=0. if task['brake'] else axis.reference(error,self.heading_tol)
        direction=math.copysign(1.,error)
        if task['brake'] or task.get('turn_direction')!=direction:
            task['turn_bias']=0.
        task['turn_direction']=direction
        if not task['brake']:
            # RL need not reproduce a small yaw command exactly. Integrate
            # measured rate error instead of endlessly issuing an ineffective
            # low command. No minimum speed; no new publisher or gait switch.
            bias=task.get('turn_bias',0.)
            deficit=abs(reference)-direction*self.measured_yaw_speed
            bias+=self.turn_response_gain*deficit*dt
            # Anti-windup: correction cannot exceed the existing yaw limit.
            task['turn_bias']=max(0.,min(max(0.,axis.limit-abs(reference)),bias))
        task['turn_reference']=reference
        wanted=(reference+direction*task['turn_bias'])*task.get('speed_scale',1.)
        return axis.step(wanted,dt)

    def trace_observation(self,task,error,command,now):
        phase=(task['index'],task['brake'],task['at'] is not None)
        if phase==task.get('trace_phase') and now-task.get('trace_at',0.)<1.:return
        task['trace_phase']=phase;task['trace_at']=now
        self.get_logger().info('EGO observation id=%d view=%d angle=%.4f error=%.4f reference=%.4f bias=%.4f command=%.4f measured=%.4f brake=%s fresh_frame=%s progress_age=%.3f' % (
            task['req'].request_id,task['index'],task['angle'],error,task.get('turn_reference',0.),
            task.get('turn_bias',0.),command,self.measured_yaw_speed,task['brake'],
            (self.sensor_at if self.require_activation else self.cloud_at)>task['cloud_after'],
            now-task.get('angle_progress_at',now)))

    def turn_stopped(self,task):
        return task['turn'].v==0. and task['turn'].a==0. and self.fresh() and abs(self.measured_yaw_speed)<.12

    def hold_axes(self):
        return [Axis(self.hold_speed/math.sqrt(2),self.hold_acc/math.sqrt(2),self.hold_jerk/math.sqrt(2)) for _ in range(2)]

    def hold_position(self,task,out,dt):
        error=task['origin'][:2]-self.position()[:2]
        # This feedback belongs to the same rotation task and single owner,
        # never a concurrently running navigation or recovery command source.
        wanted=1.5*error-.5*np.asarray(self.velocity[:2])
        # Heading completion, cancellation and timeout drain the existing axes;
        # never chase the old stance during terminal braking.
        if task['brake'] or np.linalg.norm(error)<=task['tolerance']:wanted[:]=0.
        world=[axis.step(float(value),dt) for axis,value in zip(task['hold'],wanted)]
        heading=yaw(self.odom.pose.pose.orientation)
        out.linear.x=math.cos(heading)*world[0]+math.sin(heading)*world[1]
        out.linear.y=-math.sin(heading)*world[0]+math.cos(heading)*world[1]
        return all(axis.v==0. and axis.a==0. for axis in task['hold']) and self.fresh() and np.linalg.norm(self.velocity[:2])<.06

    def motion_tick(self,dt):
        t=self.motion;out=Twist();position=self.position()
        if not self.map_fresh():self.end_motion('ego_recovery_stale_inputs');return out
        if time.monotonic()-t['began']>self.escape_timeout:
            t['failure']=t.get('failure') or 'ego_recovery_timeout';t['brake']=True
        if t['kind']=='turn':
            if not self.turn_safe() or np.linalg.norm(position[:2]-t['origin'][:2])>t['tolerance']:
                t.setdefault('failure','ego_turn_sweep_blocked');t['failure']=t['failure'] or 'ego_turn_sweep_blocked';t['brake']=True
            safety_expired=self.protect_turn(t)
            if not t['brake'] and not self.rotation_progress(t,time.monotonic()):
                t['failure']='ego_turn_no_progress';t['brake']=True
            error=t['target_angle']-t['angle'];out.angular.z=self.turn_command(t,error,dt)
            held=self.hold_position(t,out,dt)
            if t['brake'] and ((self.turn_stopped(t) and held) or safety_expired):
                self.end_motion(t['failure'] or ('succeeded' if abs(error)<=self.heading_tol*2 else 'ego_turn_position_error'))
            return out
        delta=t['target']-t['origin'];length=np.linalg.norm(delta[:2]);direction=delta[:2]/length
        moved=float((position[:2]-t['origin'][:2])@direction);remaining=length-moved
        cross=np.linalg.norm(position[:2]-t['origin'][:2]-moved*direction)
        if cross>t['tolerance'] or abs(math.remainder(t['yaw']-yaw(self.odom.pose.pose.orientation),2*math.pi))>.25 or not self.corridor_clear(position,t['target']):
            self.end_motion('ego_escape_corridor_blocked');return out
        if np.linalg.norm(position[:2]-t['target'][:2])<=t['tolerance']:t['brake']=True
        speed=t['axis'].step(0. if t['brake'] else t['axis'].reference(remaining,t['tolerance']),dt)
        world=direction*speed;heading=yaw(self.odom.pose.pose.orientation)
        out.linear.x=math.cos(heading)*world[0]+math.sin(heading)*world[1]
        out.linear.y=-math.sin(heading)*world[0]+math.cos(heading)*world[1]
        error=math.remainder(t['yaw']-heading,2*math.pi)
        out.angular.z=t['turn'].step(0. if t['brake'] or abs(error)<self.heading_tol else max(-self.turn_speed,min(self.turn_speed,1.5*error)),dt)
        if t['brake'] and t['axis'].v==0. and t['axis'].a==0. and self.turn_stopped(t) and math.sqrt(sum(v*v for v in self.velocity))<.06:
            self.end_motion(t['failure'] or ('succeeded' if np.linalg.norm(position[:2]-t['target'][:2])<=t['tolerance'] else 'ego_escape_position_error'))
        return out

    def tick(self):
        owners=self.get_publishers_info_by_topic('/cmd_vel')
        if len(owners)>1 or any(o.node_name!='ego_task_gateway' for o in owners):
            raise RuntimeError('competing cmd_vel publisher; run only one navigation entry')
        now=time.monotonic();out=Twist()
        clock_now=self.get_clock().now().nanoseconds*1e-9
        dt=max(.001,min(.05,clock_now-getattr(self,'tick_time',clock_now-.02)));self.tick_time=clock_now
        if self.aux and self.aux['phase']=='release':
            self.cmd.publish(out);self.last_command=out;self.release_aux();return
        if self.active:
            identity=stamp(self.active[0].target.header.stamp)
            authorized=not self.require_activation or self.activation==identity
            failure=None
            pose_ready=self.fresh()
            if not pose_ready:
                if getattr(self,'navigation_pose_pause_at',None) is None:
                    self.navigation_pose_pause_at=now
                # Stale feedback always stops output, but a transient gap must
                # not discard the PCT reference or cancel native local recovery.
                if now-self.navigation_pose_pause_at>=self.progress_timeout:
                    failure='ego_execution_stale_pose'
            elif getattr(self,'navigation_pose_pause_at',None) is not None:
                self.navigation_pose_pause_at=None
                self.navigation_resume_after=now
            if pose_ready and not self.nav_ready:
                if now-self.active[1]>self.planning_timeout:failure='ego_planning_timeout'
            elif pose_ready and self.execution_started is None:
                if authorized and now>=getattr(self,'stop_until',0.) and self.raw_at>=self.planned_at and now-self.raw_at<self.timeout:
                    # Planning and mode acquisition cannot count as stalled
                    # motion. Replans do not reset this execution clock.
                    self.execution_started=now
                    self.progress_anchor=self.position();self.progress_yaw=yaw(self.odom.pose.pose.orientation)
                    self.progress_at=self.translation_at=now
                elif now-self.planned_at>self.handoff_timeout:failure='ego_navigation_activation_timeout'
            if pose_ready and failure is None and self.execution_started is not None:
                if not self.navigation_progress(now):failure='ego_execution_no_progress'
                elif (authorized and now>=getattr(self,'stop_until',0.) and
                      self.raw_at>=getattr(self,'navigation_resume_after',0.) and
                      now-self.raw_at<self.timeout):out=self.raw
            if failure:
                self.finish_nav();self.fail(identity,failure)
        elif self.obs:
            t=self.obs;r=t['req']
            if not self.turn_safe():t['failure']=t.get('failure') or 'observation_need_safe_stance';t['brake']=True
            if now-t['began']>(r.timeout or 30.):t['failure']=t.get('failure') or 'observation_timeout';t['brake']=True
            if not self.aux_ready():self.cmd.publish(out);return
            if np.linalg.norm(self.position()[:2]-t['origin'][:2])>t['tolerance']:
                t['failure']=t.get('failure') or 'observation_position_deviation';t['brake']=True
            safety_expired=self.protect_turn(t)
            if not t['brake'] and not self.rotation_progress(t,now):
                t['failure']='observation_rotation_no_progress';t['brake']=True
            error=t['headings'][t['index']]-t['angle']
            out.angular.z=self.turn_command(t,error,dt)
            held=self.hold_position(t,out,dt)
            self.trace_observation(t,error,out.angular.z,now)
            if t['brake'] and ((self.turn_stopped(t) and held) or safety_expired):
                if t.get('failure'):self.end_observation(t['failure']);return
                if abs(error)>self.heading_tol*2:t['brake']=False;return
                sensor=self.sensor_at if self.require_activation else self.cloud_at
                if t['at'] is None:t['at']=now;t['cloud_after']=sensor
                if now-t['at']>=max(.1,r.dwell) and sensor>t['cloud_after']:
                    t['index']+=1;t['at']=None
                    if t['index']==len(t['headings']):self.end_observation('completed',True);return
                    t['brake']=False;t['angle_anchor']=t['angle'];t['angle_progress_at']=now
        elif self.motion:
            if self.aux_ready():out=self.motion_tick(dt)
            if self.aux and self.aux['phase']=='release':out=Twist()
        self.last_command=out
        self.cmd.publish(out)
        if self.odom:
            state=ExecutionState();state.header.frame_id=self.frame;state.header.stamp=self.get_clock().now().to_msg()
            state.pose_stamp=self.odom.header.stamp;state.pose=self.odom.pose.pose
            state.goal_stamp_ns=stamp(self.active[0].target.header.stamp) if self.active else self.aux['id'] if self.aux else 0
            state.command=out;state.traj_id=self.traj_id
            state.measured_velocity.x,state.measured_velocity.y,state.measured_velocity.z=self.velocity
            state.stopped=max(abs(out.linear.x),abs(out.linear.y),abs(out.angular.z))<.001 and math.sqrt(sum(v*v for v in self.velocity))<.05
            self.execution.publish(state)


def main():
    rclpy.init();node=None
    try:
        node=Gateway();rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        if node is not None:
            if rclpy.ok():node.cmd.publish(Twist())
            node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
