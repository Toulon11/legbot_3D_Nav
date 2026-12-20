"""Independent voxel map, fixed survey coverage, and surface precision/recall."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import threading
import time
import numpy as np
from scipy.spatial.transform import Rotation
from _legbot_voxel_eval import VoxelMap
from .voxel_geometry import score_surface


def pose_matrix(message):
    p=message.pose.pose.position;q=message.pose.pose.orientation
    matrix=np.eye(4);matrix[:3,3]=(p.x,p.y,p.z)
    matrix[:3,:3]=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
    return matrix


class FixedEvaluationAlignment:
    """One initial SE3 for evaluation only. Never publishes a TF or nav data."""
    def __init__(self,enabled):
        self.enabled=enabled;self.transform=None if enabled else np.eye(4)
        self.truths=deque(maxlen=64);self.estimates=deque(maxlen=64)
        self.errors=[];self.first_pair=None

    def put(self,truth,stamp,matrix):
        own=self.truths if truth else self.estimates;other=self.estimates if truth else self.truths
        own.append((stamp,matrix))
        if not other:return
        nearest=min(other,key=lambda v:abs(v[0]-stamp))
        if abs(nearest[0]-stamp)>.035:return
        gt,estimate=(matrix,nearest[1]) if truth else (nearest[1],matrix)
        if self.transform is None:
            self.transform=gt@np.linalg.inv(estimate);self.first_pair=[stamp,nearest[0]]
        if not truth:self.errors.append(float(np.linalg.norm((self.transform@estimate)[:3,3]-gt[:3,3])))

    def apply(self,points,origin):
        if self.transform is None:return None
        t=self.transform
        return np.asarray(points)@t[:3,:3].T+t[:3,3],np.asarray(origin)@t[:3,:3].T+t[:3,3]

    def summary(self):
        return dict(definition='one fixed initial SE3, nearest odometry stamps <=35ms, evaluation only',
            ready=self.transform is not None,initial_pair_stamps=self.first_pair,
            transform=None if self.transform is None else self.transform.tolist(),
            translation_rmse_m=float(np.sqrt(np.mean(np.square(self.errors)))) if self.errors else None,
            translation_error_samples=len(self.errors))


class VoxelEvaluation:
    def __init__(self,p,reference):
        cfg=p['voxel_evaluation'];self.p=p;self.cfg=cfg
        with np.load(reference,allow_pickle=False) as f:
            self.reference_points=f['points'];self.reference_keys=f['keys'];self.triangles=f['triangles']
            self.metadata=json.loads(str(f['metadata']))
        if self.metadata['evaluation']!=cfg or self.metadata['sensor']!=p['sensor_profile']:
            raise ValueError('frozen 3D reference protocol differs')
        for key,expected in (('spawn',p.get('spawn_ground')),('floors',p.get('floors')),
                ('robot_radius',p.get('robot_radius')),('reference_step_max',p.get('reference_step_max')),
                ('reference_clearance',p.get('reference_clearance'))):
            if expected is not None and self.metadata.get(key)!=expected:
                raise ValueError('frozen 3D reference differs: '+key)
        if not len(self.reference_keys):raise ValueError('empty reference denominator')
        self.reference_set={tuple(k) for k in self.reference_keys}
        self.map=VoxelMap(cfg['resolution'],cfg['surface_sample_resolution'],cfg['hit_log_odds'],
            cfg['miss_log_odds'],cfg['min_log_odds'],cfg['max_log_odds'],cfg['occupied_log_odds'])
        self.reference_file=str(reference)
        self.cache={};self.phase=None;self.curve=[];self.dropped=0;self.failed=None
        self.settlement='recording';self.settlement_seconds=None
        self.geometry_jobs=[]
        self.artifact_directory=None
        self.point_cloud_jobs=[]
        self.pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix='voxel_evaluation')
        self.slots=threading.BoundedSemaphore(32);self.pending=0;self.closed=False;self.last_snapshot=-float('inf');self.started=None;self.thresholds={};self.phase_queued=False;self.last_admitted_stamp=None;self.phase_boundary_late=False

    def start(self,stamp):
        if self.started is None:self.started=float(stamp)

    def observe(self,name,stamp,points,origin,free_only=False):
        if self.closed:return
        if not self.slots.acquire(blocking=False):self.dropped+=1;return
        if self.phase is not None and not self.phase_queued and stamp>self.phase['boundary_stamp']:
            self._queue_phase_freeze()
        self.last_admitted_stamp=stamp if self.last_admitted_stamp is None else max(stamp,self.last_admitted_stamp)
        self.pending+=1
        def work():
            try:self.map.observe(np.asarray(points,dtype=float),np.asarray(origin,dtype=float),stamp,name,
                                 self.p['sensor_min_range'],self.p['sensor_max_range'],free_only)
            except Exception as e:self.failed=repr(e)
            finally:self.pending-=1;self.slots.release()
        self.pool.submit(work)

    def _snapshot(self,stamp,geometry=False,stage='final_end'):
        started=time.monotonic()
        keys=self.map.occupied();reference_hits=sum(tuple(k) in self.reference_set for k in keys)
        stats=self.map.stats();r=self.cfg['resolution'];coverage=reference_hits/len(self.reference_keys)
        elapsed=None if self.started is None else max(0.,stamp-self.started)
        if elapsed is not None:
            for threshold in self.p.get('coverage_thresholds',[]):
                if coverage>=threshold:self.thresholds.setdefault(str(threshold),elapsed)
        result=dict(schema_version=1,elapsed_sim_seconds=elapsed,
            occupied_efficiency_m3_per_sim_s=len(keys)*r**3/elapsed if elapsed else None,
            coverage_threshold_sim_seconds=dict(self.thresholds),coverage_sampling_period_sim_s=5.,
            coverage_success=coverage>=self.p.get('success_coverage_ratio',.95),definition='Bayesian ray-updated occupied surface voxels / fixed GT survey surface voxels',
            resolution_m=r,occupied_voxels=len(keys),occupied_volume_m3=len(keys)*r**3,
            reference_occupied_voxels=len(self.reference_keys),reference_matched_voxels=reference_hits,
            coverage_ratio=coverage,reference_signature=self.metadata['signature'],map_statistics=dict(stats),
            ray_model='deskewed hit endpoints plus finite far-return free-only prefixes; one frame-stamp origin; no NaN/Inf/max-range no-return inference',
            occupancy_threshold_log_odds=self.cfg['occupied_log_odds'],sensor_stamp=stamp)
        if geometry:
            # Copy the phase-exact measured samples on the map worker, then
            # score after recording ends. Starting Open3D here previously
            # stalled this same worker for ~5s, overflowing its 32-frame queue
            # while return scans were still arriving. No frames or boundaries
            # are discarded to make the evaluator keep up.
            points=self.map.points()
            result['geometry_status']='deferred_until_settlement'
            result['geometry_backend']='isolated_cpu_process_after_recording'
            result['geometry_definition']='fine-grid measured hit samples vs full static mesh precision; fixed survey sample recall'
            result['geometry_sample_copy_wall_seconds']=time.monotonic()-started
            self.geometry_jobs.append((result,points))
            if self.artifact_directory is not None:
                result['point_cloud_export']={'status':'pending'}
                self.point_cloud_jobs.append((stage,result,keys,points))
        self.cache=result;self.curve.append({k:result[k] for k in ('sensor_stamp','coverage_ratio','occupied_volume_m3')})
        return result

    def sample(self,stamp):
        if self.closed or stamp-self.last_snapshot<5:return
        self.last_snapshot=stamp
        # The one worker serializes map updates and snapshots. The ROS thread
        # never waits for ray traversal, geometry scoring, or a GPU context.
        if self.pending<24:self.pool.submit(self._snapshot,stamp)

    def mark_exploration_end(self,stamp):
        if self.phase is not None:return
        self.phase={'pending':True,'boundary_stamp':stamp}
        self.phase_boundary_late=self.last_admitted_stamp is not None and self.last_admitted_stamp>stamp

    def _queue_phase_freeze(self):
        self.phase_queued=True;stamp=self.phase['boundary_stamp']
        # Admit queued pre-boundary sensor frames, then freeze BEFORE the first
        # post-boundary frame. Status callback order must not credit return rays.
        def freeze():
            self.phase=self._snapshot(stamp,True,stage='exploration_end')
            self.phase.update(boundary_stamp=stamp,
                sensor_window_valid=not self.phase_boundary_late)
        self.pool.submit(freeze)

    def finish(self,stamp):
        if self.closed:return
        self.closed=True;self.settlement='pending';started=time.monotonic()
        if self.phase is not None and not self.phase_queued:self._queue_phase_freeze()
        future=self.pool.submit(self._snapshot,stamp,True)
        try:
            future.result(timeout=30)
            for result,points in getattr(self,'geometry_jobs',[]):
                remaining=30-(time.monotonic()-started)
                if remaining<=0:raise TimeoutError('geometry settlement deadline')
                geometry_started=time.monotonic()
                result['surface_geometry']=score_surface(points,self.reference_file,
                    self.cfg['geometry_thresholds_m'],timeout=min(20.,remaining))
                result['geometry_status']='complete'
                result['geometry_snapshot_wall_seconds']=time.monotonic()-geometry_started
            self.geometry_jobs=[]
            self.settlement='complete' if self.failed is None else 'failed'
        except Exception as e:
            self.failed='final scoring: '+repr(e);self.settlement='failed'
            for result,_ in getattr(self,'geometry_jobs',[]):
                if result.get('geometry_status')!='complete':
                    result['geometry_status']='failed'
                    result['geometry_error']=self.failed
        # A timed-out native scoring task must not block writing the failure
        # checkpoint. Launch retains a bounded grace period for worker exit.
        self.pool.shutdown(wait=False,cancel_futures=self.settlement=='failed')
        self.settlement_seconds=time.monotonic()-started

    def export_point_clouds(self, context):
        """Run only after metric settlement, using the phase-exact copies."""
        from .point_cloud_export import save_snapshot, render_snapshots
        jobs = list(getattr(self, 'point_cloud_jobs', []))
        saved = []
        for label, result, keys, points in jobs:
            if label == 'final_end' and context.get('return_success'):
                label = 'return_end'
            metadata = dict(
                stage=label, frame_id=self.p.get('frame_id', 'map'), context=context,
                measurement_valid=self.summary()['measurement_valid'],
                sensor_window_valid=result.get('sensor_window_valid', True),
                metrics={key: value for key, value in result.items() if key != 'point_cloud_export'},
                reference_file=self.reference_file,
                surface_sample_resolution_m=self.cfg['surface_sample_resolution'])
            try:
                artifact = save_snapshot(self.artifact_directory, label, points, keys, metadata)
                result['point_cloud_export'] = artifact
                saved.append((result, artifact))
            except Exception as error:
                result['point_cloud_export'] = dict(status='failed', error=repr(error))
        try:
            if saved:
                render_snapshots([artifact['npz'] for _, artifact in saved])
            for _, artifact in saved:
                artifact.update(status='complete', png=str(Path(artifact['npz']).with_suffix('.png')))
        except Exception as error:
            for _, artifact in saved:
                artifact.update(status='saved_plot_failed', plot_error=repr(error))
        self.point_cloud_jobs = []

    def summary(self):
        return dict(self.cache,exploration_phase=self.phase,curve=list(self.curve),
            reference_metadata=self.metadata,evaluator_dropped_frames=self.dropped,evaluator_error=self.failed,
            settlement_state=self.settlement,settlement_wall_seconds=self.settlement_seconds,
            measurement_valid=bool(self.settlement not in ('pending','failed') and self.cache and not self.failed and self.dropped==0 and self.cache.get('map_statistics',{}).get('frames',0)>0))
