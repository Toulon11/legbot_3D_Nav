"""Read-only ROS recorder for repeatable exploration experiment result files."""
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import platform
import math
import subprocess
import time

import numpy as np
from .evaluation_trajectory import TrajectoryWriter
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from nav_msgs.msg import Odometry, OccupancyGrid
from geometry_msgs.msg import Twist
from scan_planner.msg import ExecutionState
from ego_planner.msg import StandaloneState
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from .benchmark_metrics import ExperimentMetrics, SurfaceCoverage, ResultWriter, distribution, default_result_root
from .surface_update_stream import SurfaceUpdateStream
from .benchmark_reference import build_reference, save_reference, REFERENCE_VERSION
from .comparison_metrics import ComparisonTrial, SensorPairs, load_protocol, digest, protocol_digest, parameter_audit
from .parameter_snapshots import ParameterSnapshots
from .literature_metrics import pct_summary,MEASUREMENT_SCHEMA,mission_outcomes
from .experiment_progress import ExperimentProgress


def asset_hash(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def gpu_inventory():
    try:
        value=subprocess.check_output(['nvidia-smi','--query-gpu=name,uuid,memory.total,driver_version',
            '--format=csv,noheader'],text=True,stderr=subprocess.DEVNULL,timeout=2)
        return dict(devices=value.strip().splitlines(),available=True)
    except (OSError,subprocess.SubprocessError):return dict(devices=[],available=False)


def parameter_json(value):
    """ROS numeric arrays are array.array, which json cannot encode directly."""
    if hasattr(value,'tolist'):value=value.tolist()
    if isinstance(value,(tuple,list)):return [parameter_json(v) for v in value]
    if isinstance(value,float) and not math.isfinite(value):return None
    return value


class BenchmarkRecorder(Node):
    def __init__(self):
        super().__init__('exploration_benchmark')
        def parameter(name,default):return self.declare_parameter(name,default).value
        root=Path(parameter('result_directory',str(default_result_root()))).expanduser()
        self.wall_start=time.monotonic();self.ready=False;self.pose=None;self.status={};self.closed=False
        self.map_versions=set()
        self.visualization_sequences=set()
        self.partial=bool(parameter('partial_run',False))
        self.immediate=bool(parameter('start_immediately',False))
        self.reference_height=float(parameter('robot_reference_height',.32))
        self.limit=float(parameter('max_sim_seconds',0.))
        self.capture=float(parameter('capture_wall_seconds',0.))
        if any(not math.isfinite(v) or v<0 for v in (self.limit,self.capture)):
            raise ValueError('recording limits must be finite and nonnegative')
        self.world=str(parameter('world',''))
        protocol_file=str(parameter('comparison_protocol_file',''))
        self.protocol=load_protocol(protocol_file) if protocol_file else None
        progress=(self.protocol or {}).get('quantification',{}).get('no_progress',{})
        self.progress_window=ExperimentProgress(**progress) if progress else None
        self.comparison=None
        self.voxel=None;self.alignment=None;self.terminal_since=None
        self.zero_command_at=None;self.stopped_at=None
        trial_id=int(parameter('trial_id',self.protocol['trial_id'] if self.protocol else 1))
        if self.protocol and not 1<=trial_id<=self.protocol['repetitions']:
            raise ValueError('trial_id outside the frozen repetition range')
        if (self.protocol and self.protocol.get('quantification',{}).get('schema')=='raem_style_v1'
                and trial_id!=self.protocol['trial_id']):
            raise ValueError('recorder trial_id differs from frozen protocol')
        method=str(parameter('method_label','legbot_online_pct'))
        self.method=method
        start_floor_skip=str(parameter('start_floor_skip_option',''))
        source=str(parameter('localization_source','gazebo'))
        reference=str(parameter('reference_file',''))
        auto=bool(parameter('auto_reference',True))
        resolution=float(parameter('metric_resolution',.1))
        tolerance=float(parameter('surface_height_tolerance',.05))
        spawn=list(parameter('spawn_ground',[-6.75,9.6,0.]))
        floors=json.loads(str(parameter('floor_definitions_json','[]')))
        target=str(parameter('target_floor',''))
        single_floor=str(parameter('single_floor',''))
        per_floor=bool(parameter('per_floor',bool(floors) and not single_floor))
        if self.protocol:
            expected=self.protocol
            actual=dict(metric_resolution=resolution,surface_height_tolerance=tolerance,
                spawn_ground=spawn,floors=floors,target_floor=target,max_sim_seconds=self.limit,
                localization_source=source,robot_reference_height=self.reference_height)
            for key,value in actual.items():
                if value!=expected[key]:raise ValueError('comparison protocol mismatch: '+key)
            if (Path(self.world).name!=Path(expected['world']).name or
                    start_floor_skip!=str(expected['skip_start_floor_exploration']).lower() or self.partial):
                raise ValueError('comparison world/skip policy differs from configured protocol')
        reference_issue=None
        reference_rules=dict(step_max=.16,clearance=.5,max_slope=.4)
        if self.protocol:reference_rules=dict(step_max=self.protocol['reference_step_max'],
            clearance=self.protocol['reference_clearance'],max_slope=self.protocol['reference_max_slope_radians'])
        if not reference and auto and self.world:
            try:
                from ament_index_python.packages import get_package_share_directory
                model_root=Path(get_package_share_directory('legbot_bringup'))/'models'
                request=digest(dict(world=asset_hash(self.world),spawn=spawn,resolution=resolution,
                                    builder=REFERENCE_VERSION,**reference_rules))[:20]
                cache_root=root/'.reference_cache'
                cache=cache_root/('reference_'+request+'.npz')
                valid=False
                for candidate in sorted(cache_root.glob('reference_'+request+'_*.npz')):
                    with np.load(candidate,allow_pickle=False) as f:
                        meta=json.loads(str(f['metadata']))
                    valid=(meta.get('builder_version')==REFERENCE_VERSION and meta['spawn']==spawn and meta['resolution']==resolution and
                           meta.get('step_max')==reference_rules['step_max'] and
                           meta.get('minimum_clearance')==reference_rules['clearance'] and
                           meta.get('max_slope_radians')==reference_rules['max_slope'] and
                           all(Path(p).exists() and asset_hash(p)==h for p,h in meta['assets'].items()))
                    if valid:cache=candidate;break
                if not valid:
                    xyz,meta=build_reference(self.world,[model_root],spawn,resolution,**reference_rules)
                    cache=cache_root/('reference_'+request+'_'+digest(meta)[:20]+'.npz')
                    save_reference(cache,xyz,meta)
                reference=str(cache)
            except (OSError,ValueError,KeyError) as error:
                reference_issue=str(error)
                self.get_logger().warning('Coverage percentage unavailable: '+reference_issue)
        coverage=SurfaceCoverage(resolution,tolerance,reference or None)
        if self.protocol:
            if not reference:raise ValueError('comparison requires an independent scene reference')
            meta=coverage.reference_meta
            for key,expected in [('step_max',self.protocol['reference_step_max']),
                                 ('minimum_clearance',self.protocol['reference_clearance']),
                                 ('max_slope_radians',self.protocol['reference_max_slope_radians'])]:
                if meta.get(key)!=expected:raise ValueError('comparison reference mismatch: '+key)
            self.comparison=ComparisonTrial(self.protocol,reference)
            from .voxel_metrics import FixedEvaluationAlignment, VoxelEvaluation
            self.alignment=FixedEvaluationAlignment(source!='gazebo')
            if self.protocol.get('voxel_evaluation',{}).get('enabled'):
                voxel_reference=str(parameter('voxel_reference_file',''))
                if not voxel_reference:raise ValueError('3D reference must be prepared before launching simulation')
                self.voxel=VoxelEvaluation(self.protocol,voxel_reference)
        floor_dwell=float(parameter('floor_dwell_seconds',2.))
        transition_timeout=float(parameter('transition_timeout_seconds',600.))
        self.metrics=ExperimentMetrics(coverage,floors,target,floor_dwell,transition_timeout,
            partial_run=self.partial,single_floor=single_floor,per_floor=per_floor)
        def topic(name,default):return str(parameter(name,default))
        odom=topic('odometry_topic','/Odometry_gazebo')
        self.cloud_topic=topic('surfaces_topic','/exploration/layers/planning_surfaces')
        self.coverage_source=str(parameter('coverage_source','pct_surfaces'))
        try:
            commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=default_result_root().parent,
                text=True,stderr=subprocess.DEVNULL,timeout=2).strip()
        except (OSError,subprocess.SubprocessError):commit=None
        paths=[]
        package=default_result_root().parent
        for folder in ['python','cpp','config','launch']:
            paths.extend(p for p in (package/folder).rglob('*') if p.is_file() and
                         p.suffix in ('.py','.cpp','.hpp','.h','.yaml') and '__pycache__' not in p.parts)
        snapshots={str(p.relative_to(package)):p.read_text() for p in (package/'config').glob('*.yaml')}
        if self.protocol:
            from ament_index_python.packages import get_package_share_directory
            bringup=Path(get_package_share_directory('legbot_bringup'))
            for name in ('robot_geometry.yaml','scan.yaml','go2_execution.yaml'):
                snapshots['legbot_bringup/'+name]=(bringup/'config'/name).read_text()
        common_assets={}
        if self.protocol:
            description=Path(get_package_share_directory('go2_description'))
            for folder in ('xacro','config'):
                for path in (description/folder).rglob('*'):
                    if path.is_file() and path.suffix in ('.yaml','.xacro','.urdf','.onnx','.pt'):
                        common_assets['go2_description/'+str(path.relative_to(description))]=asset_hash(path)
            for path in (bringup/'config').glob('*.yaml'):
                common_assets['legbot_bringup/config/'+path.name]=asset_hash(path)
            from ament_index_python.packages import get_package_prefix
            for owner,executable in (('legbot_bringup','cloud_transform'),
                    ('legbot_bringup','global_navigation_adapter'),('fast_lio','fastlio_mapping'),
                    ('ego_planner','ego_planner_node'),('ego_planner','traj_server')):
                binary=Path(get_package_prefix(owner))/'lib'/owner/executable
                if binary.is_file():common_assets['executables/'+owner+'/'+executable]=asset_hash(binary)
            # The git HEAD alone cannot describe an uncommitted launcher or
            # gateway change. Record their source/configuration as well.
            for owner in ('legbot_bringup','legbot_ego_bringup'):
                directory=package.parent/owner
                for path in sorted(directory.rglob('*')):
                    if path.is_file() and '__pycache__' not in path.parts and path.suffix in ('.cpp','.hpp','.h','.py','.yaml','.json'):
                        common_assets['pipeline_source/'+owner+'/'+str(path.relative_to(directory))]=asset_hash(path)

        self.writer=ResultWriter(root,dict(created_at_utc=datetime.now(timezone.utc).isoformat(),
            measurement_schema=MEASUREMENT_SCHEMA,
            method=method,localization_source=source,world=self.world,
            world_sha256=asset_hash(self.world) if self.world else None,
            git_head=commit,source_hashes={str(p.relative_to(package)):asset_hash(p) for p in sorted(paths)},
            platform=platform.platform(),cpu=platform.processor(),logical_cpus=os.cpu_count(),gpu=gpu_inventory(),
            reference_file=reference or None,reference_metadata=coverage.reference_meta,
            reference_builder_version=coverage.reference_meta.get('builder_version'),
            reference_issue=reference_issue,odometry_topic=odom,surfaces_topic=self.cloud_topic,
            coverage_source=self.coverage_source,
            floors=floors,target_floor=target,single_floor=single_floor,per_floor=per_floor,partial_run=self.partial,
            start_floor_skip_option=start_floor_skip,max_sim_seconds=self.limit,
            capture_wall_seconds=self.capture,
            metric_resolution=resolution,height_tolerance=tolerance,
            trial_seed=int(parameter('trial_seed',-1)),robot_reference_height=self.reference_height,
            floor_dwell_seconds=floor_dwell,transition_timeout_seconds=transition_timeout,
            reference_sha256=asset_hash(reference) if reference else None,
            comparison_protocol=self.protocol,comparison_protocol_sha256=protocol_digest(self.protocol) if self.protocol else None,
            trial_id=trial_id,config_snapshot=snapshots,config_sha256=digest(snapshots),
            common_asset_hashes=common_assets,common_assets_sha256=digest(common_assets),
            source_sha256=hashlib.sha256(json.dumps(
                {str(p.relative_to(package)):asset_hash(p) for p in sorted(paths)},sort_keys=True).encode()).hexdigest()))
        if self.voxel:
            self.voxel.artifact_directory=self.writer.prefix.with_suffix('.pointcloud')
        self.trajectory=TrajectoryWriter(self.writer.prefix.with_suffix('.trajectory.csv'),
            self.protocol['path_sample_period'] if self.protocol else .1)
        self.updates_topic=str(parameter('surface_updates_topic',''))
        self.surface_stream=SurfaceUpdateStream(coverage) if self.updates_topic and self.coverage_source=='pct_surfaces' else None
        self.pending_status=[]
        self.pid=int(parameter('explorer_pid',0)) or self._explorer_pid()
        self.resource_last=None;self.cpu=[];self.rss=[];self.resource={}
        self.frontier_deferral_peaks={}
        retained=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        events=QoSProfile(depth=100)
        self.subscriptions_owned=[
            self.create_subscription(Odometry,odom,self.on_odometry,qos_profile_sensor_data),
            self.create_subscription(Bool,'/go2/demo_ready',self.on_ready,retained),
            self.create_subscription(String,'/exploration/status',self.on_status,retained),
            self.create_subscription(String,'/exploration/layers/status',self.on_map_status,retained),
            self.create_subscription(OccupancyGrid,'/exploration/coverage_grid',self.on_grid,retained),
            self.create_subscription(String,'/exploration/planning_results',lambda m:self.event('planning',m),events),
            self.create_subscription(String,'/exploration/execution_feedback',lambda m:self.event('execution',m),events)]
        if self.comparison is not None:
            self.subscriptions_owned.extend([
                self.create_subscription(Odometry,'/slam/global_odometry_base',self.on_estimated_odometry,qos_profile_sensor_data),
                self.create_subscription(Twist,'/cmd_vel',self.on_command,events),
                self.create_subscription(ExecutionState,'/scan/execution_state',self.on_execution_state,events),
                self.create_subscription(StandaloneState,'/ego/standalone_state',self.on_standalone_state,events)])
        if self.surface_stream is not None:
            self.subscriptions_owned.append(self.create_subscription(String,self.updates_topic,
                self.on_surface_update,QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL)))
        elif self.coverage_source=='pct_surfaces':
            # Legacy recorder input only. Delta-based metrics must not even
            # deserialize the large, independently delayed RViz point cloud.
            self.subscriptions_owned.append(self.create_subscription(PointCloud2,self.cloud_topic,self.on_surfaces,retained))
        if self.comparison is not None:
            self.pairs=SensorPairs(self.protocol['sensors']+self.protocol.get('free_ray_sources',[]),self.protocol['sensor_pair_queue'],self.comparison_cloud)
            for sensor in self.protocol['sensors']+self.protocol.get('free_ray_sources',[]):
                name=sensor['name']
                self.subscriptions_owned.extend([
                    self.create_subscription(PointCloud2,sensor['cloud_topic'],
                        lambda message,n=name:self.on_comparison_cloud(n,message),qos_profile_sensor_data),
                    self.create_subscription(Odometry,sensor['pose_topic'],
                        lambda message,n=name:self.on_comparison_sensor_pose(n,message),qos_profile_sensor_data)])
        self.runtime_parameters={}
        self.parameter_snapshotter=ParameterSnapshots(self,
            [] if self.protocol is None else self.protocol['runtime_parameter_nodes'],self.runtime_parameters,
            parameter_json,float(parameter('parameter_snapshot_timeout',3.)),
            float(parameter('parameter_snapshot_retry_period',1.)))
        self.summary_pub=self.create_publisher(String,'/exploration/benchmark',retained)
        self.create_service(Trigger,'/exploration/benchmark/finish',self.finish_service)
        self.timer=self.create_timer(1.,self.sample,clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.writer.snapshot(self.metrics.summary())
        self.get_logger().info('Quantitative result: '+str(self.writer.prefix.with_suffix('.json')))

    def now_sim(self):return self.get_clock().now().nanoseconds*1e-9

    def maybe_start(self):
        if self.pose is not None and (self.immediate or (self.protocol is not None and self.ready) or (self.ready and self.status.get('task_active') and
                not self.status.get('paused') and not self.status.get('observation_only'))):
            self.metrics.start(time.monotonic(),self.now_sim())
            if self.comparison is not None:self.comparison.start(self.metrics.started_sim,self.metrics.started_wall)
            if self.voxel:self.voxel.start(self.metrics.started_sim)

    def on_ready(self,message):self.ready=message.data;self.maybe_start()

    def on_status(self,message):
        value=json.loads(message.data)
        if value.get('state')!=self.status.get('state'):
            self.writer.event('state',self.now_sim(),dict(state=value.get('state'),paused=value.get('paused')))
        self.status=value;self.maybe_start()
        if self.comparison is not None:
            if value.get('mission',{}).get('returning'):
                self.comparison.mark_return_start(self.now_sim())
            boundary=('baseline_native_finish' if value.get('native_exploration_finished') else
                'controller_begin_return' if value.get('mission',{}).get('returning') else
                'controller_complete' if value.get('state') in ('mission_complete','exploration_complete','pct_region_complete','current_region_complete') else None)
            if boundary:
                self.comparison.mark_exploration_end(self.now_sim(),time.monotonic(),boundary)
                if self.voxel:self.voxel.mark_exploration_end(self.now_sim())
        # Ordinary-window closure must see coverage through the controller's
        # committed version; RViz full-snapshot throttling cannot freeze stale area.
        end=value.get('pct_floor',{}).get('ordinary_ended_sim')
        terminal=value.get('state') in ('mission_complete','exploration_complete','pct_region_complete','current_region_complete')
        closing=end is not None or value.get('mission',{}).get('returning') or terminal
        if self.surface_stream is not None and (self.pending_status or
                closing and not self.surface_stream.covers(value.get('layer_map_version',0))):
            signature=(value.get('pct_floor',{}).get('number'),end,
                       value.get('mission',{}).get('returning'),terminal)
            if self.pending_status and self.pending_status[-1][0]==signature:
                # Keep the FIRST closing version; chasing every later status
                # would postpone closure indefinitely while mapping continues.
                if not closing:self.pending_status[-1]=(signature,value)
            else:self.pending_status.append((signature,value))
            self.metrics.defer_floor_closure=True
        else:self.metrics.update_status(value,time.monotonic(),self.now_sim())
        for name in ['low_yield_deferred_clusters','low_yield_deferred_cells']:
            count=value.get('pct_'+name)
            if isinstance(count,int):
                self.frontier_deferral_peaks[name]=max(count,self.frontier_deferral_peaks.get(name,0))
        if value.get('state') in ('mission_complete','exploration_complete','pct_region_complete','current_region_complete'):
            if not self.pending_status:self.request_controller_finish()

    def on_map_status(self,message):
        value=json.loads(message.data);self.metrics.map_status=value
        # Visual jobs complete independently, including when the map version
        # has stopped changing. Count each completed job once, never as compute.
        sequence=value.get('visualization_sequence',0)
        if sequence and sequence not in self.visualization_sequences:
            self.visualization_sequences.add(sequence)
            for field in ['visualization_render_ms','visualization_publish_ms','visualization_age_ms']:
                if isinstance(value.get(field),(int,float)):
                    self.metrics.timings['map_'+field].append(value[field])
        version=value.get('version')
        if version in self.map_versions:return
        self.map_versions.add(version)
        for key,field in [('map_publish_ms','update_ms'),('map_lock_held_ms','lock_held_ms')]:
            if isinstance(value.get(field),(int,float)):self.metrics.timings[key].append(value[field])
        for field in ['algorithm_update_ms','algorithm_preprocess_ms','export_capture_ms','coverage_publish_ms']:
            if isinstance(value.get(field),(int,float)):
                self.metrics.timings['map_'+field].append(value[field])
        for field in ['build_ms','frontier_update_ms']:
            v=value.get('pct_map',{}).get(field)
            if isinstance(v,(int,float)):self.metrics.timings['map_'+field].append(v)

    def on_odometry(self,message):
        p=message.pose.pose.position;stamp=message.header.stamp
        self.pose=(p.x,p.y,p.z);self.maybe_start()
        seconds=stamp.sec+stamp.nanosec*1e-9
        if self.alignment is not None:self.alignment.put(True,seconds,self._pose_matrix(message))
        before=self.metrics.path_last_sample
        self.metrics.odometry(self.pose,seconds,time.monotonic(),self.reference_height)
        if self.comparison is not None:
            twist=message.twist.twist
            speed=math.sqrt(sum(getattr(twist.linear,k)**2 for k in ('x','y','z')))
            angular=math.sqrt(sum(getattr(twist.angular,k)**2 for k in ('x','y','z')))
            stop_ok=(not self.protocol.get('independent_stop_confirmation') or
                self.zero_command_at is not None and 0<=self.now_sim()-self.zero_command_at<.5 and
                self.stopped_at is not None and 0<=self.now_sim()-self.stopped_at<.5)
            self.comparison.odometry(self.pose,seconds,time.monotonic(),speed if stop_ok else float('inf'),angular)
        if not self.closed:
            q=message.pose.pose.orientation
            self.trajectory.append(seconds,self.metrics.started_sim,self.pose,
                [q.x,q.y,q.z,q.w],self.comparison.path_xy if self.comparison else self.metrics.path_xy,
                'return' if self.comparison and self.comparison.return_started_sim is not None else 'exploration',
                message.header.frame_id)

    @staticmethod
    def _pose_matrix(message):
        from .voxel_metrics import pose_matrix
        return pose_matrix(message)

    def on_estimated_odometry(self,message):
        stamp=message.header.stamp
        self.alignment.put(False,stamp.sec+stamp.nanosec*1e-9,self._pose_matrix(message))

    def on_command(self,message):
        values=[getattr(v,k) for v in (message.linear,message.angular) for k in ('x','y','z')]
        self.zero_command_at=self.now_sim() if all(v==0. for v in values) else None

    def on_execution_state(self,message):
        stamp=message.header.stamp;seconds=stamp.sec+stamp.nanosec*1e-9
        self.stopped_at=seconds if message.stopped and message.goal_stamp_ns==0 else None

    def on_standalone_state(self,message):
        # Direct acknowledgement from the standalone sole command owner. A
        # stopped robot or a zero command alone cannot release an active goal.
        now=self.now_sim()
        seconds=message.header.stamp.sec+message.header.stamp.nanosec*1e-9
        pose_time=message.pose_stamp.sec+message.pose_stamp.nanosec*1e-9
        zero=all(getattr(v,k)==0. for v in (message.command.linear,message.command.angular) for k in 'xyz')
        fresh=0<=now-seconds<.5 and 0<=now-pose_time<.5
        self.stopped_at=seconds if fresh and zero and message.stop_accepted and not message.active_reference else None

    def request_controller_finish(self,reason=None):
        if reason is not None:self.terminal_reason=reason
        terminal_reason=getattr(self,'terminal_reason','controller_complete')
        if not self.protocol or not self.protocol.get('independent_stop_confirmation') or not self.protocol['return_home']:
            self.finalize(terminal_reason);return
        if self.terminal_since is None:self.terminal_since=self.now_sim()
        if self.comparison.home:self.finalize(terminal_reason)
        elif self.now_sim()-self.terminal_since>=self.protocol['independent_return_wait_seconds']:
            self.finalize('independent_return_unverified')

    def comparison_cloud(self,name,stamp,points,origin):
        aligned=self.alignment.apply(points,origin)
        if aligned is None:
            self.comparison.quality['waiting_initial_evaluation_alignment']+=1;return
        points,origin=aligned
        free_only=name in {s['name'] for s in self.protocol.get('free_ray_sources',[])}
        if not free_only:self.comparison.observe(name,stamp,points,origin,self.now_sim())
        if self.voxel and self.comparison.start_sim is not None and stamp>=self.comparison.start_sim:
            self.voxel.observe(name,stamp,points,origin,free_only)

    def on_comparison_cloud(self,name,message):
        if message.header.frame_id!=self.protocol['frame_id']:
            self.comparison.quality[name+'_invalid_frame']+=1;return
        data=point_cloud2.read_points(message,field_names=['x','y','z'],skip_nans=False)
        points=np.column_stack([data[k].reshape(-1) for k in ('x','y','z')])
        stamp=message.header.stamp
        self.pairs.put(name,0,stamp.sec*10**9+stamp.nanosec,points)

    def on_comparison_sensor_pose(self,name,message):
        if message.header.frame_id!=self.protocol['frame_id']:
            self.comparison.quality[name+'_invalid_pose_frame']+=1;return
        p=message.pose.pose.position;stamp=message.header.stamp
        self.pairs.put(name,1,stamp.sec*10**9+stamp.nanosec,(p.x,p.y,p.z))

    def capture_parameters(self):
        self.parameter_snapshotter.tick()

    def on_surfaces(self,message):
        if self.coverage_source!='pct_surfaces' or self.surface_stream is not None:return
        fields={field.name for field in message.fields}
        if not {'x','y','z','flags'}<=fields:
            self.metrics.odom_anomalies['invalid_surface_schema']+=1;return
        data=point_cloud2.read_points(message,field_names=['x','y','z','flags'],skip_nans=False)
        xyz=np.column_stack([data[name].reshape(-1) for name in ['x','y','z']])
        self.metrics.coverage.observe(xyz,data['flags'].reshape(-1))

    def on_surface_update(self,message):
        value=json.loads(message.data)
        if self.alignment is not None:
            data=np.asarray(value['coverage'],float).reshape(-1,4)
            if len(data):
                aligned=self.alignment.apply(data[:,:3],[0,0,0])
                if aligned is None:return
                data[:,:3]=aligned[0];value=dict(value,coverage=data.tolist())
        if not self.surface_stream.apply(value):return
        while self.pending_status and self.surface_stream.covers(self.pending_status[0][1].get('layer_map_version',0)):
            _,value=self.pending_status.pop(0)
            self.metrics.defer_floor_closure=False
            self.metrics.update_status(value,time.monotonic(),self.now_sim())
            self.metrics.defer_floor_closure=bool(self.pending_status)
            if value.get('state') in ('mission_complete','exploration_complete','pct_region_complete','current_region_complete'):
                self.request_controller_finish();break

    def on_grid(self,message):
        if self.coverage_source!='occupancy_grid':return
        info=message.info;p=info.origin.position;q=info.origin.orientation
        if abs(q.x)+abs(q.y)+abs(q.z)>1e-6:
            self.metrics.odom_anomalies['rotated_coverage_grid']+=1;return
        try:
            self.metrics.coverage.observe_grid((p.x,p.y),info.resolution,info.width,info.height,message.data)
        except ValueError:
            self.metrics.odom_anomalies['coverage_grid_geometry_changed']+=1

    def event(self,kind,message):
        if self.metrics.finalized or self.metrics.started_wall is None:return
        value=json.loads(message.data)
        if kind=='planning':self.metrics.planning_result(value)
        else:self.metrics.execution_result(value)
        self.writer.event(kind,self.now_sim(),value)

    @staticmethod
    def _explorer_pid():
        found=[]
        for path in Path('/proc').glob('[0-9]*/cmdline'):
            try:
                args=path.read_bytes().split(b'\0')
                if args and args[0].endswith(b'/combined_exploration_cpp'):found.append(int(path.parent.name))
            except OSError:pass
        return found[0] if len(found)==1 else None

    def resources(self):
        if not self.pid:self.pid=self._explorer_pid()
        if not self.pid:return
        try:
            text=Path(f'/proc/{self.pid}/stat').read_text().split(') ',1)[1].split()
            ticks=int(text[11])+int(text[12]);now=time.monotonic()
            rss=int(text[21])*os.sysconf('SC_PAGE_SIZE')/1024**2
            if self.resource_last:
                elapsed=now-self.resource_last[0]
                cpu=100*(ticks-self.resource_last[1])/os.sysconf('SC_CLK_TCK')/elapsed
                if cpu>=0:self.cpu.append(cpu)
            self.rss.append(rss);self.resource_last=(now,ticks)
            self.resource=dict(explorer_pid=self.pid,cpu_one_core_percent=distribution(self.cpu),
                               resident_memory_mib=distribution(self.rss))
        except OSError:self.pid=None;self.resource_last=None

    def sample(self):
        if self.closed:return
        self.capture_parameters()
        self.metrics.tick(time.monotonic(),self.now_sim());self.resources()
        if self.comparison is not None:self.comparison.sample(self.now_sim(),time.monotonic())
        if self.voxel:self.voxel.sample(self.now_sim())
        no_progress=False
        if self.progress_window and self.comparison and self.comparison.start_sim is not None:
            c=self.comparison
            phase=(tuple(sorted(c.visited)),c.return_started_sim is not None,
                   c.exploration_phase is not None)
            no_progress=self.progress_window.observe(self.now_sim(),c.path_xy,
                float(c.coverage.seen.mean()),float((self.voxel.cache if self.voxel else {}).get('coverage_ratio') or 0.),phase)
        summary=self.metrics.summary();m=self.metrics.map_status
        row={name:summary[name] for name in ['elapsed_sim_seconds','elapsed_wall_seconds',
            'path_length_xy_m','mapped_surface_area_m2','covered_reference_area_m2','reference_area_m2',
            'coverage_ratio','exploration_speed_m2_per_sim_s','recent_exploration_speed_m2_per_sim_s',
            'current_physical_floor']}
        row.update(state=self.status.get('state'),frontier_cells=self.status.get('pct_frontier_cells'),
                   low_yield_deferred_clusters=self.status.get('pct_low_yield_deferred_clusters'),
                   low_yield_deferred_cells=self.status.get('pct_low_yield_deferred_cells'),
                   dropped_planning=m.get('dropped_planning'),cloud_messages_seen=m.get('cloud_messages_seen'),
                   map_publish_ms=m.get('update_ms'))
        self.writer.row(row)
        self.writer.snapshot(summary,self.extras())
        if self.context.ok():self.summary_pub.publish(String(data=json.dumps(summary,allow_nan=False)))
        if no_progress:
            self.writer.event('common_execution_no_progress',self.now_sim(),self.progress_window.summary())
            self.finalize('execution_no_progress')
        elif self.limit>0 and summary['elapsed_sim_seconds'] is not None and summary['elapsed_sim_seconds']>=self.limit:
            self.finalize('time_limit')
        elif self.capture>0 and time.monotonic()-self.wall_start>=self.capture:self.finalize('capture_window_ended')
        elif self.terminal_since is not None:self.request_controller_finish()
        elif self.metrics.finalized:
            if self.metrics.termination in ('controller_complete','mission_complete','exploration_complete'):
                self.request_controller_finish()
            else:self.finalize(self.metrics.termination)

    def finish_service(self,request,response):
        reason=('baseline_native_finish' if self.status.get('native_exploration_finished') and
                self.status.get('stopped') else 'manual_finish')
        if reason=='baseline_native_finish' and self.status.get('mission',{}).get('returning'):
            self.request_controller_finish(reason)
        else:self.finalize(reason)
        response.success=True
        response.message=str(self.writer.prefix.with_suffix('.json'));return response

    def extras(self):
        voxel=None if self.voxel is None else self.voxel.summary()
        common=None if self.comparison is None else self.comparison.summary()
        if voxel is not None:
            visited=len(self.comparison.visited)==len(self.protocol['floors'])
            returned=self.comparison.home or not self.protocol['return_home']
            voxel['full_window_coverage_and_return_success']=(bool(voxel['measurement_valid'] and voxel.get('coverage_success') and visited and returned)
                if self.comparison.finished else None)
            outcomes=mission_outcomes(common,voxel,self.protocol)
            voxel.update(outcomes)
            voxel['task_success']=outcomes['strict_task_success']
            voxel['success_definition']='exploration-phase fixed 3D coverage and per-floor ground thresholds, physical visits before phase boundary, independent native stopped return if required'
        return dict(pct_planning_metrics=pct_summary(self.metrics.plans.values()),
            experiment_progress=None if self.progress_window is None else self.progress_window.summary(),
            trajectory_record=self.trajectory.summary(),
            settlement_state=getattr(self,'settlement_state','recording'),
            voxel_metrics=voxel,
            evaluation_alignment=None if self.alignment is None else self.alignment.summary(),
            comparison_metrics=common,
            comparison_conditions=None if self.protocol is None else parameter_audit(self.protocol,self.runtime_parameters,self.method),
            comparison_sensor_pairing=None if self.comparison is None else self.pairs.summary(),
            runtime_parameters=self.runtime_parameters,
            parameter_snapshots=self.parameter_snapshotter.summary(),
            compute_status=self.metrics.map_status.get('pct_map'),
            map_timing=(None if self.metrics.map_status.get('timing_schema')!=2 else dict(
                schema=2,
                algorithm_updates=self.metrics.map_status.get('algorithm_updates'),
                algorithm_total_ms=self.metrics.map_status.get('algorithm_update_total_ms'),
                algorithm_mean_ms=(self.metrics.map_status.get('algorithm_update_total_ms',0)/
                    self.metrics.map_status['algorithm_updates'] if self.metrics.map_status.get('algorithm_updates') else None),
                algorithm_max_ms=self.metrics.map_status.get('algorithm_update_max_ms'),
                scopes=dict(algorithm='accepted_frame_preprocessing_plus_fusion_through_commit_excludes_lock_wait',
                    export='changed_buffer_capture_and_coverage_telemetry',
                    visualization='snapshot_render_and_rviz_publish',
                    system='wall_time_cpu_and_end_to_end_include_all_work'))),
            coverage_export=(None if self.surface_stream is None else dict(
            version=self.surface_stream.version,epoch=self.surface_stream.epoch,
            synchronized=self.surface_stream.synchronized,gaps=self.surface_stream.gaps,
            pending_closures=len(self.pending_status))),resources=self.resource,frontier_deferrals={k:self.status.get('pct_'+k) for k in
            ['low_yield_deferred_clusters','low_yield_deferred_cells']},
            frontier_deferral_peak_per_query=self.frontier_deferral_peaks,
            map_counters={k:self.metrics.map_status.get(k) for k in
            ['cloud_messages_seen','clouds_received','dropped_planning','rejected_frames']})

    def finalize(self,reason):
        if self.closed:return
        self.closed=True
        self.trajectory.close()
        finished_sim=self.now_sim();finished_wall=time.monotonic()
        self.parameter_snapshotter.close()
        if self.comparison is not None:self.comparison.finish(finished_sim,finished_wall)
        self.metrics.finish(reason,finished_wall,finished_sim)
        # Persist task termination BEFORE the potentially expensive final
        # geometry query. A forced shutdown keeps an explicitly incomplete
        # result rather than the previous misleading "running" snapshot.
        self.settlement_state='pending'
        if self.voxel:self.voxel.settlement='pending'
        self.writer.snapshot(self.metrics.summary(),self.extras())
        self.get_logger().info('Saved termination checkpoint; final measurement settlement pending')
        if self.voxel:self.voxel.finish(finished_sim)
        # Persist settled numerical measurements before optional file export or
        # plotting. Supervisors see pending until the bounded export finishes.
        self.writer.snapshot(self.metrics.summary(),self.extras())
        if self.voxel:
            self.voxel.export_point_clouds(dict(termination=reason,
                return_success=bool(getattr(self.comparison,'home',False))))
        self.settlement_state='complete' if not self.voxel or self.voxel.settlement=='complete' else 'failed'
        self.writer.event('finished',finished_sim,dict(reason=reason))
        self.writer.snapshot(self.metrics.summary(),self.extras())
        self.writer.close()
        self.get_logger().info('Saved quantitative result: '+str(self.writer.prefix.with_suffix('.json')))


def main():
    rclpy.init();node=None;reason='interrupted'
    try:
        node=BenchmarkRecorder()
        while rclpy.ok() and not node.closed:rclpy.spin_once(node,timeout_sec=.2)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    except Exception:
        reason='recorder_error'
        raise
    finally:
        if node is not None:
            node.finalize(reason);node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
