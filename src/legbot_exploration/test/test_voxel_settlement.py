"""Interrupted runs must survive expensive or failed final scoring."""
import copy
from pathlib import Path
from concurrent.futures import TimeoutError
from types import SimpleNamespace

from legbot_exploration.benchmark_recorder import BenchmarkRecorder
from legbot_exploration.voxel_metrics import VoxelEvaluation


def test_termination_checkpoint_precedes_scoring_and_freezes_end_time():
    recorder=object.__new__(BenchmarkRecorder)
    now=[12.]
    recorder.now_sim=lambda:now[0]
    recorder.closed=False
    recorder.trajectory=SimpleNamespace(close=lambda:None)
    recorder.parameter_snapshotter=SimpleNamespace(close=lambda:None)
    times=[];snapshots=[]
    recorder.comparison=SimpleNamespace(finish=lambda sim,wall:times.append(sim))
    recorder.metrics=SimpleNamespace(
        finish=lambda reason,wall,sim:times.append(sim),
        summary=lambda:dict(finalized=True,termination='interrupted'))
    recorder.writer=SimpleNamespace(
        prefix=Path('/tmp/settlement_fixture'),
        snapshot=lambda summary,extra:snapshots.append(copy.deepcopy(dict(summary,**extra))),
        event=lambda *args:None,close=lambda:None)
    def finish(stamp):
        # This corresponds to a launch killed while scoring is still pending.
        assert snapshots==[dict(finalized=True,termination='interrupted',settlement_state='pending')]
        assert stamp==12.
        now[0]=99.
        recorder.voxel.settlement='complete'
    def export(context):
        assert len(snapshots)==2,'settled numerical data must be saved before plotting'
        assert context==dict(termination='interrupted',return_success=False)
    recorder.voxel=SimpleNamespace(settlement='recording',finish=finish,export_point_clouds=export)
    recorder.extras=lambda:dict(settlement_state=recorder.settlement_state)
    recorder.get_logger=lambda:SimpleNamespace(info=lambda message:None)
    recorder.finalize('interrupted')
    assert times==[12.,12.],'scoring time must not extend the task window'
    assert snapshots[-1]['settlement_state']=='complete'
    recorder.finalize('interrupted')
    assert len(snapshots)==3,'shutdown callbacks must not settle twice'


def test_scoring_timeout_returns_invalid_result_without_waiting_for_worker():
    evaluator=object.__new__(VoxelEvaluation)
    evaluator.closed=False;evaluator.phase=None;evaluator.failed=None
    evaluator.cache=dict(map_statistics=dict(frames=1))
    evaluator.curve=[];evaluator.metadata={};evaluator.dropped=0
    calls=[]
    def timeout(timeout):
        calls.append(timeout)
        raise TimeoutError()
    evaluator.pool=SimpleNamespace(submit=lambda *args:SimpleNamespace(result=timeout),
        shutdown=lambda **args:calls.append(args))
    evaluator.finish(12.)
    result=evaluator.summary()
    assert calls==[30,dict(wait=False,cancel_futures=True)]
    assert result['settlement_state']=='failed' and not result['measurement_valid']
    assert 'final scoring' in result['evaluator_error']


def test_pending_scoring_does_not_report_valid_measurement():
    evaluator=object.__new__(VoxelEvaluation)
    evaluator.cache=dict(map_statistics=dict(frames=10))
    evaluator.phase=None;evaluator.curve=[];evaluator.metadata={}
    evaluator.failed=None;evaluator.dropped=0
    evaluator.settlement='pending';evaluator.settlement_seconds=None
    assert not evaluator.summary()['measurement_valid']


def test_checkpoint_state_is_preserved_in_actual_json_writer(tmp_path):
    import json
    from legbot_exploration.benchmark_metrics import ExperimentMetrics,ResultWriter
    metrics=ExperimentMetrics();metrics.finish('interrupted',12.,12.)
    writer=ResultWriter(tmp_path,{})
    writer.snapshot(metrics.summary(),dict(settlement_state='pending',
        voxel_metrics=dict(measurement_valid=False,settlement_state='pending')))
    result=json.loads(writer.prefix.with_suffix('.json').read_text())
    assert result['finalized'] and result['termination']=='interrupted'
    assert result['settlement_state']=='pending' and not result['voxel_metrics']['measurement_valid']
