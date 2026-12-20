"""Exported point clouds must match their frozen metric and sensor windows."""
import json
from pathlib import Path

import numpy as np
import pytest

from legbot_exploration import point_cloud_export, voxel_metrics


@pytest.fixture
def evaluator(tmp_path, monkeypatch):
    config = dict(resolution=.2, surface_sample_resolution=.05, hit_log_odds=.85,
                  miss_log_odds=-.4, min_log_odds=-2., max_log_odds=3.5,
                  occupied_log_odds=.5, geometry_thresholds_m=[.1])
    protocol = dict(voxel_evaluation=config, sensor_profile={'fixture': True},
                    sensor_min_range=0., sensor_max_range=4., frame_id='map')
    reference = tmp_path / 'reference.npz'
    points = np.array([[1.1, .1, .1], [.1, 1.1, .1]])
    np.savez(reference, points=points, keys=np.floor(points/.2).astype(int),
             triangles=np.empty((0, 3, 3)), metadata=json.dumps(dict(
                 evaluation=config, sensor=protocol['sensor_profile'], signature='export_fixture')))
    monkeypatch.setattr(voxel_metrics, 'score_surface', lambda *a, **kw: {})
    result = voxel_metrics.VoxelEvaluation(protocol, reference)
    result.artifact_directory = tmp_path / 'run.pointcloud'
    result.start(0.)
    yield result
    if not result.closed:
        result.finish(3.)


def read_ply(path):
    with Path(path).open('rb') as stream:
        header = bytearray()
        while not header.endswith(b'end_header\n'):
            header.extend(stream.readline())
        return np.frombuffer(stream.read(), dtype='<f8').reshape(-1, 3)


def test_real_phase_and_return_exports_match_frozen_counts(evaluator):
    import open3d as o3d
    e = evaluator
    first = np.array([[1.1, .1, .1]])
    second = np.array([[.1, 1.1, .1]])
    e.observe('main', 1., first, [0., 0., 0.])
    e.mark_exploration_end(1.5)
    e.observe('main', 2., second, [0., 0., 0.])
    e.pool.submit(lambda: None).result(timeout=2)
    assert not e.artifact_directory.exists(), 'file I/O must stay outside live observation'
    e.finish(3.)
    e.export_point_clouds(dict(return_success=True, termination='controller_complete'))
    summary = e.summary()
    for result, stage, count in ((summary['exploration_phase'], 'exploration_end', 1),
                                 (summary, 'return_end', 2)):
        artifact = result['point_cloud_export']
        assert artifact['status'] == 'complete'
        assert Path(artifact['png']).read_bytes().startswith(b'\x89PNG')
        with np.load(artifact['npz'], allow_pickle=False) as data:
            assert len(data['points']) == count
            assert len(data['occupied_keys']) == result['occupied_voxels'] == count
            assert set(map(tuple, np.floor(data['points']/.2).astype(int))) == set(map(tuple, data['occupied_keys']))
            assert np.array_equal(data['points'], read_ply(artifact['ply']))
            pcd_points = np.asarray(o3d.io.read_point_cloud(artifact['pcd']).points)
            assert np.array_equal(pcd_points, data['points'].astype(np.float32).astype(float))
            assert Path(artifact['pcd']).name == stage + '.pcd'
            metadata = json.loads(str(data['metadata']))
            assert metadata['stage'] == stage
            assert metadata['metrics']['sensor_stamp'] == result['sensor_stamp']
            assert metadata['metrics']['coverage_ratio'] == result['coverage_ratio']
            assert metadata['measurement_valid'] and metadata['sensor_window_valid']
    assert e.summary()['measurement_valid']
    before = sorted(e.artifact_directory.iterdir())
    e.export_point_clouds(dict(return_success=True))
    assert sorted(e.artifact_directory.iterdir()) == before


def test_plot_failure_preserves_measured_data_and_validity(evaluator, monkeypatch):
    e = evaluator
    e.observe('main', 1., [[1.1, .1, .1]], [0., 0., 0.])
    e.finish(3.)
    def timeout(*args, **kwargs):
        raise TimeoutError('fixture plot deadline')
    monkeypatch.setattr(point_cloud_export, 'render_snapshots', timeout)
    e.export_point_clouds(dict(return_success=False, termination='interrupted'))
    result = e.summary()
    artifact = result['point_cloud_export']
    assert artifact['status'] == 'saved_plot_failed'
    assert Path(artifact['npz']).name == 'final_end.npz'
    assert Path(artifact['ply']).is_file()
    assert Path(artifact['pcd']).is_file()
    assert 'fixture plot deadline' in artifact['plot_error']
    assert result['measurement_valid'] and result['settlement_state'] == 'complete'
    assert not (e.artifact_directory / 'return_end.npz').exists()


def test_empty_snapshot_remains_readable(tmp_path):
    artifact = point_cloud_export.save_snapshot(tmp_path, 'final_end',
        np.empty((0, 3)), np.empty((0, 3), dtype=int), dict(stage='final_end'))
    assert read_ply(artifact['ply']).shape == (0, 3)
    pcd_header, pcd_payload = Path(artifact['pcd']).read_bytes().split(b'DATA binary\n', 1)
    assert b'POINTS 0\n' in pcd_header and pcd_payload == b''
    point_cloud_export.render_snapshots([artifact['npz']])
    assert Path(artifact['npz']).with_suffix('.png').is_file()
