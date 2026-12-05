"""Common sensor/ground-truth measurements; no planner map or task IDs required."""
from collections import Counter, OrderedDict
import hashlib
import json
import math
from pathlib import Path
import numpy as np
from .benchmark_metrics import SurfaceCoverage
from .literature_metrics import OccupiedHits


def digest(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def protocol_digest(protocol):
    # Repetition IDs identify trials, not different experimental conditions.
    return digest({k:v for k,v in protocol.items() if k!='trial_id'})


def load_protocol(path):
    value=json.loads(Path(path).read_text())
    if value.get('schema_version')!=1:raise ValueError('unsupported comparison protocol')
    backend=value.get('local_backend','scan')
    if backend not in ('scan','ego'):raise ValueError('invalid local_backend')
    if backend=='scan':
        value.setdefault('scan_map_resolution',value['map_resolution'])
        value.setdefault('scan_execution_profile','legacy')
        if value['scan_execution_profile'] not in ('legacy','online'):raise ValueError('invalid scan_execution_profile')
    positive=('max_sim_seconds','metric_resolution','map_resolution','reference_step_max','reference_clearance',
              'sensor_max_range','path_sample_period','path_gap_seconds',
              'return_dwell_seconds','curve_period_sim_seconds')
    positive+=(('ego_map_resolution','ego_max_vel','ego_max_acc','ego_max_vy','ego_max_yaw_rate','robot_radius')
               if backend=='ego' else ('scan_map_resolution','scan_max_vel','scan_max_acc','scan_robot_radius'))
    nonnegative=('surface_height_tolerance','floor_height_tolerance','sensor_min_range',
                 'path_deadband','return_xy_tolerance','return_z_tolerance','return_speed_tolerance',
                 'return_angular_speed_tolerance','robot_reference_height',
                 'path_jump_speed','path_jump_margin','reference_max_slope_radians')
    if 'scan_require_free_evidence' in value and not isinstance(value['scan_require_free_evidence'],bool):
        raise ValueError('scan_require_free_evidence must be boolean')
    if 'scan_predict_occlusion' in value and not isinstance(value['scan_predict_occlusion'],bool):
        raise ValueError('scan_predict_occlusion must be boolean')
    positive+=tuple(k for k in ('scan_max_lateral_vel','scan_max_yaw_rate') if k in value)
    for key in positive+nonnegative:
        v=value[key]
        if isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) or v<0 or key in positive and v==0:
            raise ValueError('invalid protocol parameter: '+key)
    if value['sensor_min_range']>=value['sensor_max_range']:raise ValueError('invalid sensor range')
    for key in ('spawn_body_z','spawn_yaw'):
        if isinstance(value[key],bool) or not isinstance(value[key],(int,float)) or not math.isfinite(value[key]):
            raise ValueError('invalid '+key)
    for key in ('skip_start_floor_exploration','return_home','enable_ground_lidar'):
        if not isinstance(value[key],bool):raise ValueError('invalid '+key)
    # The connected simulation/global localization pipeline defines map as its
    # world frame. Reject unsupported changes rather than silently ignoring one.
    if value['frame_id']!='map':raise ValueError('current global simulation requires frame_id=map')
    if value.get('random_seed') is not None:raise ValueError('simulator seed wiring is not implemented; use null')
    for key in ('map_traversability_kernel_size','map_inflation_kernel_size'):
        if not isinstance(value[key],int) or value[key]<1 or value[key]%2!=1:raise ValueError('invalid '+key)
    if not 0<value['success_coverage_ratio']<=1:raise ValueError('invalid success coverage')
    thresholds=value['coverage_thresholds']
    if not thresholds or thresholds!=sorted(set(thresholds)) or any(not 0<v<=1 for v in thresholds):
        raise ValueError('invalid coverage thresholds')
    for key in ('sensor_pair_queue','repetitions'):
        if not isinstance(value[key],int) or isinstance(value[key],bool) or value[key]<1:raise ValueError('invalid '+key)
    value.setdefault('trial_id',1)
    if (not isinstance(value['trial_id'],int) or isinstance(value['trial_id'],bool) or
            not 1<=value['trial_id']<=value['repetitions']):raise ValueError('invalid trial_id')
    floors=value['floors']
    if not floors or len({f['name'] for f in floors})!=len(floors) or any(not math.isfinite(f['height']) for f in floors):
        raise ValueError('invalid floor definitions')
    if any(b['height']-a['height']<=2*value['floor_height_tolerance'] for a,b in zip(floors,floors[1:])):
        raise ValueError('floor bands must be ordered and disjoint')
    if value['target_floor'] not in {f['name'] for f in floors}:raise ValueError('unknown target floor')
    sensors=value['sensors']
    if not sensors or len({s['name'] for s in sensors})!=len(sensors):raise ValueError('invalid sensors')
    if len(value['spawn_ground'])!=3 or not all(math.isfinite(v) for v in value['spawn_ground']):raise ValueError('invalid spawn')
    return value


def parameter_audit(protocol,snapshots,method):
    """Audit effective ROS values, not merely requested launch arguments."""
    ego=protocol.get('local_backend','scan')=='ego'
    if ego:
        velocity=protocol['ego_max_vel'];acceleration=protocol['ego_max_acc']
        checks={'/ego_planner_node':{
            'manager.max_vel':velocity,'optimization.max_vel':velocity,'bspline.limit_vel':velocity,
            'manager.max_acc':acceleration,'optimization.max_acc':acceleration,'bspline.limit_acc':acceleration,
            'grid_map.resolution':protocol['ego_map_resolution']},
            '/traj_server':{'traj_server.max_command_speed':velocity},
            '/go2_command_adapter':{'max_vx':velocity,'max_vy':protocol['ego_max_vy'],
                                     'max_yaw_rate':protocol['ego_max_yaw_rate']}}
    else:
        checks={
            '/scan_planner_node':{'manager.max_vel':protocol['scan_max_vel'],
                'optimization.max_vel':protocol['scan_max_vel'],'manager.max_acc':protocol['scan_max_acc'],
                'optimization.max_acc':protocol['scan_max_acc'],'grid_map.resolution':protocol.get('scan_map_resolution',protocol['map_resolution']),
                'grid_map.double_cylinder_radius':protocol['scan_robot_radius']},
            '/scan_go2_cmd_adapter':{'max_vx':protocol['scan_max_vel']}}
    if not ego and 'scan_require_free_evidence' in protocol:
        checks['/scan_planner_node']['grid_map.require_free_evidence']=protocol['scan_require_free_evidence']
    if not ego and 'scan_predict_occlusion' in protocol:
        checks['/scan_planner_node']['grid_map.predict_occlusion']=protocol['scan_predict_occlusion']
    for field in ('terminal_stand_parameters','execution_parameters'):
        for node,parameters in protocol.get(field,{}).items():
            checks.setdefault(node,{}).update(parameters)
    if not ego and '/go2_command_adapter' in protocol.get('runtime_parameter_nodes',[]):
        checks['/go2_command_adapter']={'max_vx':protocol['scan_max_vel']}
        for key,adapter_key,control_key in (('scan_max_lateral_vel','max_vy','max_vy'),
                                            ('scan_max_yaw_rate','max_vyaw','max_yaw_rate')):
            if key in protocol:
                checks['/scan_go2_cmd_adapter'][adapter_key]=protocol[key]
                checks['/go2_command_adapter'][control_key]=protocol[key]
    if method in ('legbot_online_pct','legbot_online_pct_ego_native'):
        checks['/online_layer_map']={'xy_resolution':protocol['map_resolution'],
            'robot_radius':protocol['robot_radius'] if ego else protocol['scan_robot_radius'],
            'robot_reference_height':protocol['robot_reference_height'],
            'pct_traversability_kernel_size':protocol['map_traversability_kernel_size'],
            'pct_inflation_kernel_size':protocol['map_inflation_kernel_size']}
    mismatches=[];missing=[]
    for node,expected in checks.items():
        if node not in snapshots:missing.append(node);continue
        for key,value in expected.items():
            actual=snapshots[node].get(key)
            if actual!=value:mismatches.append(dict(node=node,parameter=key,expected=value,actual=actual))
    return dict(valid=not missing and not mismatches,missing_nodes=missing,mismatches=mismatches)


class SensorPairs:
    """Exact-stamp pairing per sensor; never borrow another sensor's origin."""
    def __init__(self,sensors,capacity,consume):
        self.capacity=capacity;self.consume=consume;self.counts=Counter()
        self.queues={s['name']:(OrderedDict(),OrderedDict()) for s in sensors}
        self.seen={s['name']:OrderedDict() for s in sensors}

    def put(self,name,kind,stamp,value):
        stamp=int(stamp);clouds,poses=self.queues[name];queue=(clouds,poses)[kind]
        if stamp in self.seen[name]:self.counts[name+'_duplicate']+=1;return
        queue[stamp]=value
        if stamp in clouds and stamp in poses:
            cloud=clouds.pop(stamp);pose=poses.pop(stamp)
            self.seen[name][stamp]=True
            if len(self.seen[name])>self.capacity*4:self.seen[name].popitem(last=False)
            self.counts[name+'_paired']+=1
            self.consume(name,stamp*1e-9,cloud,pose)
        while len(queue)>self.capacity:
            queue.popitem(last=False);self.counts[name+('_unpaired_cloud' if kind==0 else '_unpaired_pose')]+=1

    def summary(self):
        return dict(self.counts,**{name+'_pending_clouds':len(q[0]) for name,q in self.queues.items()})


class ComparisonTrial:
    """Fixed physical measurements shared by all exploration algorithms.

    Coverage is raw measured reference-surface hit coverage, not mature map
    support coverage, occupied volume, or a navigation safety certificate.
    """
    def __init__(self,protocol,reference):
        self.p=protocol
        self.coverage=SurfaceCoverage(protocol['metric_resolution'],protocol['surface_height_tolerance'],reference)
        self.occupied_hits=OccupiedHits(protocol['metric_resolution'])
        self.exploration_phase=None
        self.start_sim=self.start_wall=self.end_sim=self.end_wall=None
        self.last_sim=None;self.clock_reset=False;self.finished=False
        self.curve=[];self.last_curve=None;self.thresholds={};self.floor_thresholds={}
        self.coverage_complete_sim=None;self.coverage_complete_path=None
        self.path_xy=self.path_xyz=0.;self.anchor=None;self.anchor_stamp=None;self.last_pose_stamp=None
        self.return_since=None;self.home=False;self.visited=set();self.arrivals={};self.quality=Counter()
        self.sensor_frames=Counter();self.pose_frames=0
        self.floor_masks={f['name']:abs(self.coverage.reference[:,2]-f['height'])<=protocol['floor_height_tolerance']+1e-7
                          for f in protocol['floors']}
        # Compact, vectorized XY -> physical reference records. This evaluator
        # receives all returns; Python per-return dictionaries would itself
        # delay the system being measured.
        xy=np.rint(self.coverage.reference[:,:2]/self.coverage.resolution).astype(np.int64)
        columns,inverse,counts=np.unique(xy,axis=0,return_inverse=True,return_counts=True)
        self.key_type=np.dtype([('x','<i8'),('y','<i8')])
        self.hit_keys=np.ascontiguousarray(columns).view(self.key_type).ravel()
        self.hit_indices=np.full((len(columns),int(counts.max())),-1,dtype=np.int64)
        cursor=np.zeros(len(columns),dtype=int)
        for i,column in enumerate(inverse):
            self.hit_indices[column,cursor[column]]=i;cursor[column]+=1

    def start(self,sim,wall):
        if self.start_sim is not None:return
        self.start_sim=self.last_sim=float(sim);self.start_wall=float(wall)
        self.sample(sim,wall,force=True)

    def observe(self,name,stamp,points,origin,sim):
        if self.start_sim is None or self.finished or stamp<self.start_sim:return
        a=np.asarray(points,dtype=float).reshape(-1,3);o=np.asarray(origin,dtype=float)
        if o.shape!=(3,) or not np.isfinite(o).all():self.quality['invalid_sensor_origin']+=1;return
        distance=np.linalg.norm(a-o,axis=1)
        keep=np.isfinite(a).all(axis=1)&(distance>=self.p['sensor_min_range'])&(distance<=self.p['sensor_max_range'])
        self.sensor_frames[name]+=1
        # Only independent reference matches are of interest. Avoid storing a
        # second reconstructed map of walls and ceilings in the evaluator.
        a=a[keep]
        self.occupied_hits.observe(a)
        if len(a):
            xy=np.rint(a[:,:2]/self.coverage.resolution).astype(np.int64)
            keys=np.ascontiguousarray(xy).view(self.key_type).ravel()
            columns=np.minimum(np.searchsorted(self.hit_keys,keys),len(self.hit_keys)-1)
            same=self.hit_keys[columns]==keys
            candidates=self.hit_indices[columns[same]]
            errors=abs(self.coverage.reference[np.maximum(candidates,0),2]-a[same,2,None])
            errors[candidates<0]=np.inf
            best=errors.argmin(axis=1)
            rows=np.arange(len(best));valid=errors[rows,best]<=self.coverage.tolerance+1e-7
            self.coverage.seen[candidates[rows[valid],best[valid]]]=True
        self._thresholds(max(sim,self.last_sim))

    def _thresholds(self,sim):
        elapsed=max(0.,sim-self.start_sim);seen=self.coverage.seen
        for ratio in self.p['coverage_thresholds']:
            if seen.mean()+1e-12>=ratio:self.thresholds.setdefault(str(ratio),elapsed)
        for name,mask in self.floor_masks.items():
            history=self.floor_thresholds.setdefault(name,{})
            if mask.any():
                for ratio in self.p['coverage_thresholds']:
                    if seen[mask].mean()+1e-12>=ratio:history.setdefault(str(ratio),elapsed)
        if self.coverage_complete_sim is None and all(m.any() and seen[m].mean()+1e-12>=self.p['success_coverage_ratio']
                                                      for m in self.floor_masks.values()):
            self.coverage_complete_sim=elapsed;self.coverage_complete_path=self.path_xy

    def odometry(self,position,stamp,wall,speed=0.,angular_speed=0.):
        if self.start_sim is None or self.finished or stamp<self.start_sim:return
        p=np.asarray(position,dtype=float)
        if p.shape!=(3,) or not np.isfinite(p).all():self.quality['invalid_pose']+=1;return
        if self.last_pose_stamp is not None and stamp<=self.last_pose_stamp:
            self.quality['nonmonotonic_pose']+=1;return
        gap=None if self.last_pose_stamp is None else stamp-self.last_pose_stamp
        self.last_pose_stamp=stamp;self.pose_frames+=1
        if self.anchor is None:self.anchor=p;self.anchor_stamp=stamp
        elif stamp-self.anchor_stamp>=self.p['path_sample_period']-1e-8:
            delta=p-self.anchor;dt=stamp-self.anchor_stamp
            if gap>self.p['path_gap_seconds']:
                self.quality['odometry_gap']+=1;self.anchor=p;self.anchor_stamp=stamp
            elif np.linalg.norm(delta)>self.p['path_jump_speed']*dt+self.p['path_jump_margin']:
                self.quality['position_jump']+=1;self.anchor=p;self.anchor_stamp=stamp
            elif np.linalg.norm(delta[:2])>=self.p['path_deadband']:
                self.path_xy+=float(np.linalg.norm(delta[:2]));self.path_xyz+=float(np.linalg.norm(delta))
                self.anchor=p;self.anchor_stamp=stamp
        ground=p-[0,0,self.p['robot_reference_height']]
        floor=self.coverage.floor_at(ground,self.p['floors'],plane_tolerance=self.p['floor_height_tolerance'])
        if floor:
            self.visited.add(floor);self.arrivals.setdefault(floor,max(0.,stamp-self.start_sim))
        all_floors=len(self.visited)==len(self.p['floors'])
        near=(np.linalg.norm(ground[:2]-self.p['spawn_ground'][:2])<=self.p['return_xy_tolerance'] and
              abs(ground[2]-self.p['spawn_ground'][2])<=self.p['return_z_tolerance'])
        stable=(math.isfinite(speed) and math.isfinite(angular_speed) and
                speed<=self.p['return_speed_tolerance'] and angular_speed<=self.p['return_angular_speed_tolerance'])
        if all_floors and near and stable and (gap is None or gap<=self.p['path_gap_seconds']):
            if self.return_since is None:self.return_since=stamp
            if stamp-self.return_since>=self.p['return_dwell_seconds']:self.home=True
        else:self.return_since=None;self.home=False
        # A timer can have sampled a newer simulation time before this queued
        # odometry message is delivered; that is not a simulator clock reset.
        self.sample(max(stamp,self.last_sim),wall)

    def sample(self,sim,wall,force=False):
        if self.start_sim is None or self.finished:return
        if self.clock_reset:return
        if sim<self.last_sim-1e-6:self.clock_reset=True;self.quality['clock_reset']+=1;return
        self.last_sim=sim
        if force or self.last_curve is None or sim-self.last_curve>=self.p['curve_period_sim_seconds']:
            self.curve.append(dict(sim_seconds=max(0.,sim-self.start_sim),wall_seconds=max(0.,wall-self.start_wall),
                phase='exploration' if self.exploration_phase is None else 'after_exploration',
                occupied_hit_volume_m3=self.occupied_hits.volume,
                coverage_ratio=float(self.coverage.seen.mean()),path_length_xy_m=self.path_xy,
                floor_coverage_ratio={n:(float(self.coverage.seen[m].mean()) if m.any() else None) for n,m in self.floor_masks.items()}))
            self.last_curve=sim

    def finish(self,sim,wall):
        if self.finished:return
        self.sample(sim,wall,force=True);self.end_sim=sim;self.end_wall=wall;self.finished=True

    def mark_exploration_end(self,sim,wall,reason):
        """Declared phase boundary, not evidence of objective coverage success.

        TARE's published benchmark excludes return-home motion. Freeze this
        additional window without stopping common full-mission measurements.
        """
        if self.start_sim is None or self.exploration_phase is not None:return
        elapsed=max(0.,sim-self.start_sim)
        self.exploration_phase=dict(boundary=reason,elapsed_sim_seconds=elapsed,
            elapsed_wall_seconds=max(0.,wall-self.start_wall),path_length_xy_m=self.path_xy,
            body_path_length_xyz_m=self.path_xyz,coverage_ratio=float(self.coverage.seen.mean()),
            occupied_hit_volume_m3=self.occupied_hits.volume,
            occupied_hit_efficiency_m3_per_sim_s=self.occupied_hits.volume/elapsed if elapsed else None,
            floor_coverage_ratio={name:float(self.coverage.seen[mask].mean()) if mask.any() else None
                for name,mask in self.floor_masks.items()})

    def summary(self):
        started=self.start_sim is not None;seen=self.coverage.seen;resolution=self.coverage.resolution
        floors=[dict(name=f['name'],ground_height_m=f['height'],reference_area_m2=int(m.sum())*resolution**2,
                     observed_area_m2=int(seen[m].sum())*resolution**2,
                     coverage_ratio=float(seen[m].mean()) if m.any() else None,
                     visited=f['name'] in self.visited,arrival_sim_seconds=self.arrivals.get(f['name']),
                     coverage_threshold_sim_seconds=dict(self.floor_thresholds.get(f['name'],{})))
                for f in self.p['floors'] for m in [self.floor_masks[f['name']]]]
        complete=all(f['coverage_ratio'] is not None and f['coverage_ratio']+1e-12>=self.p['success_coverage_ratio'] for f in floors)
        valid=not self.clock_reset and all(f['reference_area_m2']>0 for f in floors) and all(self.sensor_frames[s['name']]>0 for s in self.p['sensors'])
        elapsed=None if not started else max(0.,(self.end_sim if self.finished else self.last_sim)-self.start_sim)
        return dict(definition='common measured reference-support hit coverage; not algorithm map coverage or occupied volume',
            exploration_phase=self.exploration_phase,
            started=started,measurement_valid=valid if started else False,finalized=self.finished,
            success=(bool(started and valid and complete and len(self.visited)==len(floors) and (self.home or not self.p['return_home'])) if self.finished else None),
            coverage_ratio=float(seen.mean()) if started else None,
            reference_area_m2=len(seen)*resolution**2,observed_area_m2=int(seen.sum())*resolution**2,
            elapsed_sim_seconds=elapsed,elapsed_wall_seconds=None if not started else
                max(0.,(self.end_wall if self.finished else self.start_wall+(self.curve[-1]['wall_seconds'] if self.curve else 0.))-self.start_wall),
            path_length_xy_m=self.path_xy,body_path_length_xyz_m=self.path_xyz,
            occupied_hit_voxels=len(self.occupied_hits.keys),occupied_hit_volume_m3=self.occupied_hits.volume,
            occupied_hit_efficiency_m3_per_sim_s=self.occupied_hits.volume/elapsed if elapsed else None,
            occupied_volume_estimator='unique range-filtered measured hit voxels; static-scene union, not solid volume or RAEM internal occupancy',
            raem_reference_coverage_ratio=None,
            returned_home=self.home,all_floors_coverage_reached=complete,
            all_floors_coverage_sim_seconds=self.coverage_complete_sim,
            path_at_all_floors_coverage_m=self.coverage_complete_path,
            coverage_threshold_sim_seconds=dict(self.thresholds),floors=floors,curve=list(self.curve),
            sensor_frames=dict(self.sensor_frames),odometry_messages=self.pose_frames,data_quality=dict(self.quality))
