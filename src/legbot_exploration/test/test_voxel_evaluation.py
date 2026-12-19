import json
import numpy as np
import pytest
from _legbot_voxel_eval import VoxelMap
from legbot_exploration.voxel_metrics import FixedEvaluationAlignment
from legbot_exploration.voxel_reference import scene_from_triangles,cast,legal_viewpoints


def mapping():return VoxelMap(.2,.05,.85,-.4,-2.,3.5,.5)

def keys(m):return {tuple(k) for k in m.occupied()}

def ray(m,stamp,points,origin=(0,0,0),sensor='main',minimum=0.):
    return m.observe(np.asarray(points,float).reshape(-1,3),np.array(origin,float),stamp,sensor,minimum,4.)


def test_only_valid_free_rays_clear_retained_hits():
    m=mapping();ray(m,1,[[1.1,.1,.1]])
    key=(5,0,0);assert key in keys(m)
    ray(m,2,[[np.nan,0,0],[8,0,0]])
    assert key in keys(m)
    assert not ray(m,1.5,[[2.1,.1,.1]])
    assert key in keys(m)
    ray(m,3,[[2.1,.1,.1]]);assert key not in keys(m)


def test_same_frame_hits_win_and_blind_zone_not_cleared():
    m=mapping();ray(m,1,[[.3,0,0]])
    ray(m,2,[[1.3,0,0]],minimum=.7)
    assert (1,0,0) in keys(m)
    m=mapping()
    ray(m,3,[[1.1,0,0],[2.1,0,0]])
    assert (5,0,0) in keys(m)
    assert (10,0,0) in keys(m)


def test_corner_dda_and_cross_sensor_old_frame():
    m=mapping();ray(m,5,[[1.1,1.1,1.1]])
    ray(m,2,[[2.1,2.1,2.1]],sensor='late')
    assert (5,5,5) in keys(m)
    ray(m,6,[[2.1,2.1,2.1]])
    assert (5,5,5) not in keys(m)


def test_invalid_parameters():
    with pytest.raises(ValueError):VoxelMap(float('inf'),.05,.8,-.4,-2.,3.5,.5)
    with pytest.raises(ValueError):mapping().observe(np.zeros((2,3)),np.zeros((1,3)),1,'x',0,4)


def test_alignment_is_frozen_not_per_frame_truth_warp():
    a=FixedEvaluationAlignment(True);gt=np.eye(4);est=np.eye(4);gt[0,3]=5
    a.put(True,1,gt);a.put(False,1.01,est)
    before=a.transform.copy();est[0,3]=1
    a.put(True,2,gt);a.put(False,2.01,est)
    assert np.array_equal(before,a.transform)
    assert a.summary()['translation_rmse_m']>0
    p,o=a.apply([[0,0,0]],[0,0,0]);assert np.allclose(p,[[5,0,0]])


def test_first_hit_reference_does_not_see_behind_wall():
    wall=np.array([[[1,-2,-2],[1,2,-2],[1,2,2]],[[1,-2,-2],[1,2,2],[1,-2,2]],
                   [[2,-2,-2],[2,2,-2],[2,2,2]],[[2,-2,-2],[2,2,2],[2,-2,2]]],float)
    scene=scene_from_triangles(wall)
    assert np.allclose(cast(scene,[[0,0,0]],[[1,0,0]]),[1])


def test_footprint_rejects_rail_top_and_wall_adjacent_center():
    grid=np.array([(x/10,y/10,0) for x in range(-12,13) for y in range(-12,13)])
    wall=np.array([[[.8,-2,0],[.8,2,0],[.8,2,2]],[[.8,-2,0],[.8,2,2],[.8,-2,2]]])
    p=dict(robot_radius=.35,reference_clearance=.5,reference_step_max=.16)
    legal=legal_viewpoints(grid,wall,(0,0,0),p)
    assert legal[:,0].max()<.4
    rail=np.array([(0,y/10,1.) for y in range(-12,13)])
    with pytest.raises(ValueError):legal_viewpoints(rail,np.empty((0,3,3)),(0,0,1),p)


def test_controller_complete_waits_for_independent_return_evidence():
    from types import SimpleNamespace
    from legbot_exploration.benchmark_recorder import BenchmarkRecorder
    # Exercise the real finalization gate without starting a robot or ROS graph.
    r=object.__new__(BenchmarkRecorder);r.protocol=dict(independent_stop_confirmation=True,
        independent_return_wait_seconds=10.,return_home=True)
    r.terminal_since=None;r.comparison=SimpleNamespace(home=False)
    now=[0.];results=[];r.now_sim=lambda:now[0];r.finalize=results.append
    r.request_controller_finish();assert results==[]
    now[0]=2;r.request_controller_finish();assert results==[]
    r.comparison.home=True;r.request_controller_finish();assert results==['controller_complete']
    results.clear();r.comparison.home=False;now[0]=10.1;r.request_controller_finish()
    assert results==['independent_return_unverified']


def test_zero_command_is_exact_and_nonzero_revokes_confirmation():
    from geometry_msgs.msg import Twist
    from legbot_exploration.benchmark_recorder import BenchmarkRecorder
    r=object.__new__(BenchmarkRecorder);r.now_sim=lambda:12.
    message=Twist();r.on_command(message);assert r.zero_command_at==12.
    message.linear.x=1e-12;r.on_command(message);assert r.zero_command_at is None


def test_bounded_geometry_recall_matches_full_nearest_neighbors():
    from scipy.spatial import cKDTree
    from legbot_exploration.voxel_geometry import recall_distances
    rng=np.random.default_rng(1701)
    points=rng.uniform(-1.,1.,(300,3));samples=rng.uniform(-10.,10.,(4000,3))
    samples=np.vstack((samples,points[:10],points[:10]+[.1,0.,0.]))
    thresholds=[.05,.1,.2]
    full=cKDTree(points).query(samples,workers=1)[0]
    bounded=recall_distances(points,samples,thresholds)
    for threshold in thresholds:
        assert np.array_equal(full<=threshold,bounded<=threshold)
    boundary=np.array([[0.,0.,0.]])
    tests=np.array([[.05,0,0],[.1,0,0],[.2,0,0],[np.nextafter(.2,np.inf),0,0],[100.,0,0]])
    full=cKDTree(boundary).query(tests,workers=1)[0]
    bounded=recall_distances(boundary,tests,thresholds)
    for threshold in thresholds:
        assert np.array_equal(full<=threshold,bounded<=threshold)


def test_fixed_denominator_and_geometry_reject_drifted_surface(tmp_path):
    from legbot_exploration.voxel_metrics import VoxelEvaluation
    cfg=dict(resolution=.2,surface_sample_resolution=.05,hit_log_odds=.85,miss_log_odds=-.4,
        min_log_odds=-2.,max_log_odds=3.5,occupied_log_odds=.5,geometry_thresholds_m=[.05,.1,.2])
    p=dict(voxel_evaluation=cfg,sensor_profile={'fixture':True},sensor_min_range=0.,sensor_max_range=4.)
    triangles=np.array([[[1,-2,-2],[1,2,-2],[1,2,2]],[[1,-2,-2],[1,2,2],[1,-2,2]]],float)
    ref=tmp_path/'ref.npz';np.savez(ref,keys=np.array([[5,0,0]]),points=np.array([[1.,.1,.1]]),triangles=triangles,
        metadata=json.dumps(dict(evaluation=cfg,sensor=p['sensor_profile'],signature='frozen_fixture')))
    for x,expected in ((1.,1.),(1.6,0.)):
        e=VoxelEvaluation(p,ref);e.observe('main',1,[[x,.1,.1]],[0,0,0]);e.finish(1)
        summary=e.summary();assert summary['measurement_valid']
        assert summary['reference_occupied_voxels']==1
        assert summary['coverage_ratio']==expected
        assert summary['surface_geometry']['0.2']['f1']==expected


def test_phase_freeze_uses_sensor_boundary_before_return_rays(tmp_path):
    from legbot_exploration.voxel_metrics import VoxelEvaluation
    cfg=dict(resolution=.2,surface_sample_resolution=.05,hit_log_odds=.85,miss_log_odds=-.4,
        min_log_odds=-2.,max_log_odds=3.5,occupied_log_odds=.5,geometry_thresholds_m=[.1])
    p=dict(voxel_evaluation=cfg,sensor_profile={'fixture':True},sensor_min_range=0.,sensor_max_range=4.)
    points=np.array([[1.1,.1,.1],[.1,1.1,.1],[.1,.1,1.1]])
    wall=np.array([[[1.1,-2,-2],[1.1,2,-2],[1.1,2,2]],[[1.1,-2,-2],[1.1,2,2],[1.1,-2,2]]])
    triangles=np.concatenate((wall,wall[:,:,[1,0,2]],wall[:,:,[2,1,0]]))
    ref=tmp_path/'ref.npz';np.savez(ref,keys=np.floor(points/.2).astype(int),points=points,triangles=triangles,
        metadata=json.dumps(dict(evaluation=cfg,sensor=p['sensor_profile'],signature='phase_fixture')))
    e=VoxelEvaluation(p,ref);e.start(0);e.observe('main',1,points[:1],[0,0,0])
    e.mark_exploration_end(1.5)
    e.observe('main',1.4,points[1:2],[0,0,0])  # queued but belongs to exploration
    e.observe('main',2,points[2:],[0,0,0])    # return phase cannot backfill exploration
    e.finish(2);s=e.summary()
    assert s['exploration_phase']['coverage_ratio']==2/3
    assert s['exploration_phase']['sensor_window_valid']
    assert s['coverage_ratio']==1.


def test_phase_geometry_never_blocks_return_scan_ingestion(tmp_path,monkeypatch):
    from legbot_exploration import voxel_metrics
    import time
    cfg=dict(resolution=.2,surface_sample_resolution=.05,hit_log_odds=.85,miss_log_odds=-.4,
        min_log_odds=-2.,max_log_odds=3.5,occupied_log_odds=.5,geometry_thresholds_m=[.1])
    p=dict(voxel_evaluation=cfg,sensor_profile={'fixture':True},sensor_min_range=0.,sensor_max_range=4.)
    points=np.array([[1.1,.1,.1],[.1,1.1,.1]])
    ref=tmp_path/'ref.npz'
    np.savez(ref,keys=np.floor(points/.2).astype(int),points=points,
        triangles=np.empty((0,3,3)),metadata=json.dumps(dict(evaluation=cfg,
        sensor=p['sensor_profile'],signature='deferred_geometry_fixture')))
    scored=[]
    def score(data,*args,**kwargs):
        scored.append(np.array(data,copy=True))
        return {'fixture':'scored'}
    monkeypatch.setattr(voxel_metrics,'score_surface',score)
    e=voxel_metrics.VoxelEvaluation(p,ref)
    e.start(0);e.observe('main',1,points[:1],[0,0,0]);e.mark_exploration_end(1.5)
    # More than the admission queue capacity, as would arrive during slow
    # geometry scoring. Drain each ray update while scoring remains deferred.
    for n in range(80):
        e.observe('main',2+n/10,points[1:],[0,0,0])
        e.pool.submit(lambda:None).result(timeout=2)
    assert scored==[], 'surface geometry must not run during recording'
    assert e.dropped==0 and e.map.stats()['frames']==81
    assert e.phase['coverage_ratio']==.5
    e.finish(10);summary=e.summary()
    assert len(scored)==2 and len(scored[0])==1 and len(scored[1])==2
    assert summary['measurement_valid'] and summary['coverage_ratio']==1.
    assert summary['exploration_phase']['geometry_status']=='complete'


def test_geometry_failure_stays_invalid_and_cannot_claim_deferred_success(tmp_path,monkeypatch):
    from legbot_exploration import voxel_metrics
    cfg=dict(resolution=.2,surface_sample_resolution=.05,hit_log_odds=.85,miss_log_odds=-.4,
        min_log_odds=-2.,max_log_odds=3.5,occupied_log_odds=.5,geometry_thresholds_m=[.1])
    p=dict(voxel_evaluation=cfg,sensor_profile={'fixture':True},sensor_min_range=0.,sensor_max_range=4.)
    points=np.array([[1.1,.1,.1]])
    ref=tmp_path/'ref.npz'
    np.savez(ref,keys=np.floor(points/.2).astype(int),points=points,
        triangles=np.empty((0,3,3)),metadata=json.dumps(dict(evaluation=cfg,
        sensor=p['sensor_profile'],signature='geometry_failure_fixture')))
    def fail(*args,**kwargs):raise TimeoutError('fixture geometry deadline')
    monkeypatch.setattr(voxel_metrics,'score_surface',fail)
    e=voxel_metrics.VoxelEvaluation(p,ref);e.start(0)
    e.observe('main',1,points,[0,0,0]);e.mark_exploration_end(1.5)
    e.observe('main',2,points,[0,0,0]);e.finish(3)
    summary=e.summary()
    assert summary['coverage_ratio']==1. and not summary['measurement_valid']
    assert summary['settlement_state']=='failed'
    for result in (summary,summary['exploration_phase']):
        assert result['geometry_status']=='failed'
        assert 'fixture geometry deadline' in result['geometry_error']
        assert 'surface_geometry' not in result


def test_finite_far_return_adds_free_prefix_but_no_boundary_occupied_hit():
    m=mapping();ray(m,1,[[1.1,0,0]])
    assert (5,0,0) in keys(m)
    m.observe(np.array([[8.,0,0],[np.nan,0,0],[np.inf,0,0]]),np.zeros(3),2,'main_free',0.,4.,True)
    assert not keys(m),'neither far return nor the 4m cut is an occupied endpoint'
    assert np.all(m.occupied().shape==np.array([0,3]))


def test_separate_same_frame_hit_and_free_streams_are_order_independent():
    results=[]
    for hit_first in (False,True):
        m=mapping()
        hit=lambda:m.observe(np.array([[1.1,0,0]]),np.zeros(3),1.,'main',0.,4.)
        free=lambda:m.observe(np.array([[8.,0,0]]),np.zeros(3),1.+1e-9,'main_free',0.,4.,True)
        if hit_first:hit();free()
        else:free();hit()
        results.append(keys(m))
    assert results==[{(5,0,0)},{(5,0,0)}]
