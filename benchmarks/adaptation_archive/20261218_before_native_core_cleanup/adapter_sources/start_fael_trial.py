#!/usr/bin/env python3
"""Start a recorded integration trial. Source tools/env.sh before invoking."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import time
import signal
import yaml
import hashlib
import shutil
import shlex
from stop_trial import stop
from snapshot_execution import snapshot


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('directory', type=Path)
    parser.add_argument('--protocol-file',type=Path)
    parser.add_argument('--method',choices=['FAEL','TARE','HPHS'],default='FAEL')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    out = args.directory.resolve()
    out.mkdir(parents=True, exist_ok=False)
    env = os.environ.copy()
    method=args.method
    env.update(ROS_DOMAIN_ID='0', GZ_PARTITION=method.lower()+'_'+str(int(time.time())),
               ROS_LOG_DIR=str(out/'roslogs'))
    processes = []

    def start(name, command):
        p = subprocess.Popen(command, cwd=root, env=env, start_new_session=True,
            stdout=(out/(name+'.log')).open('w'), stderr=subprocess.STDOUT)
        processes.append(dict(name=name, pid=p.pid,
            start_ticks=Path(f'/proc/{p.pid}/stat').read_text().split(') ',1)[1].split()[19]))
        (out/'processes.json').write_text(json.dumps(dict(partition=env['GZ_PARTITION'],
            domain=env['ROS_DOMAIN_ID'], processes=processes), indent=2))

    protocol_file=args.protocol_file or root/'benchmarks/src_protocol.json'
    protocol = json.loads(protocol_file.read_text())
    if (protocol['localization_source']!='gazebo' or protocol['sensor_max_range']!=4. or
            protocol['sensor_profile']['mount_rpy']!=[0.,.7853981633974483,0.]):
        raise ValueError('baseline overlay requires the frozen truth/single45/4m profile')
    # Existing common EGO profile is centered at (0,0), 50m in X/Y.
    # Reject bad scene coordinates before spawning, not as algorithm failure.
    if any(abs(v)+protocol['sensor_max_range']>=25. for v in protocol['spawn_ground'][:2]):
        raise ValueError('spawn/sensor window outside shared 50m EGO map; recenter common scene')
    protocol['protocol_id'] += '_'+method+'_integration'
    protocol['experiment_stage']='interface_validation'
    protocol['native_return_supported']=method=='TARE'
    protocol['baseline_return_policy']='native_only_no_our_return_planner'
    protocol['runtime_parameter_nodes'] = [n for n in protocol['runtime_parameter_nodes']
        if n not in ('/legbot_explorer', '/online_layer_map', '/ego_task_gateway', '/local_recovery_owner')]
    protocol['runtime_parameter_nodes'].append('/ego_native_inputs')
    protocol['execution_parameters'] = {n:v for n,v in protocol['execution_parameters'].items()
        if n in protocol['runtime_parameter_nodes']}
    protocol['execution_parameters'].setdefault('/ego_planner_node',{})['fsm.standalone_preprocess_reference']=False
    # An integration run, separately from the immutable paper result.
    lock=json.loads((root/'benchmarks/upstream_lock.json').read_text())
    required_sources={method,'CMU_ENV_dependency'} if method=='TARE' else {method}
    protocol['baseline_revision']=[{k:s[k] for k in ('method','url','commit')}
        for s in lock['sources'] if s['method'] in required_sources]
    shutil.copy2(root/'benchmarks/upstream_lock.json',out/'upstream_lock_snapshot.json')
    native={
        'FAEL':['runtime/workspace/fael/devel/lib/planner/topo_planner_node',
                'runtime/workspace/fael/devel/lib/path_execution/path_execution_node'],
        'TARE':['runtime/workspace/tare_calibrated/devel/lib/tare_planner/tare_planner_node',
                'runtime/workspace/cmu_dependencies/devel/lib/terrain_analysis/terrainAnalysis',
                'runtime/workspace/cmu_dependencies/devel/lib/terrain_analysis_ext/terrainAnalysisExt'],
        'HPHS':['runtime/focal/opt/ros/noetic/lib/octomap_server/octomap_server_node',
                'runtime/focal/opt/ros/noetic/lib/move_base/move_base']}[method]
    native_hashes={rel:hashlib.sha256((root/'benchmarks'/rel).read_bytes()).hexdigest() for rel in native}
    adapter_files={p.name:p for p in (root/'benchmarks').glob(method.lower()+'*') if p.is_file()}
    for name in ('wire.py','sensor_evidence.py','frame_evidence.py','fael_ros2_bridge.py',
                 'fael_building.launch.py','start_fael_trial.py','run_'+method.lower()+'_ros1.py',
                 'run_tare_ros1.py','prepare_'+method.lower()+'_overlay.py','snapshot_execution.py','stop_trial.py'):
        adapter_files[name]=root/'benchmarks'/name
    adapter_hashes={name:hashlib.sha256(path.read_bytes()).hexdigest() for name,path in adapter_files.items()}
    protocol['baseline_adapter_sha256']=hashlib.sha256(json.dumps(adapter_hashes,sort_keys=True).encode()).hexdigest()
    protocol['baseline_native_executables_sha256']=hashlib.sha256(json.dumps(native_hashes,sort_keys=True).encode()).hexdigest()
    protocol['baseline_overlay_sha256']=hashlib.sha256((root/'benchmarks/runtime/workspace'/
        (method.lower()+'_overlay/manifest.json')).read_bytes()).hexdigest()
    (out/'protocol.json').write_text(json.dumps(protocol,indent=2))
    env['LEGBOT_BENCHMARK_PROTOCOL']=str(out/'protocol.json')
    local_trial=root/'benchmarks/runtime/workspace/active_trials'/out.name
    local_trial.mkdir(parents=True,exist_ok=True)
    shutil.copy2(out/'protocol.json',local_trial/'protocol.json')
    ros1_protocol='/workspace/active_trials/'+out.name+'/protocol.json'
    frozen=out/'integration_sources';frozen.mkdir()
    manifest={}
    for path in sorted((root/'benchmarks').glob(method.lower()+'*')):
        if path.is_file():
            shutil.copy2(path,frozen/path.name)
            manifest[path.name]=hashlib.sha256(path.read_bytes()).hexdigest()
    for name in ['wire.py','sensor_evidence.py','frame_evidence.py','run_'+method.lower()+'_ros1.py',
                 'start_fael_trial.py','fael_ros2_bridge.py','fael_building.launch.py','run_tare_ros1.py','stop_trial.py']:
        path=root/'benchmarks'/name
        shutil.copy2(path,frozen/name);manifest[name]=hashlib.sha256(path.read_bytes()).hexdigest()
    prepare=root/'benchmarks'/('prepare_'+method.lower()+'_overlay.py')
    shutil.copy2(prepare,frozen/prepare.name);manifest[prepare.name]=hashlib.sha256(prepare.read_bytes()).hexdigest()
    overlay=root/'benchmarks/runtime/workspace'/(method.lower()+'_overlay')
    overlay_manifest=json.loads((overlay/'manifest.json').read_text())
    source_root=overlay/({'FAEL':'planner','TARE':'tare_planner','HPHS':'HPHS'}[method])
    # A hash alone cannot reconstruct an adapted executable. Archive every
    # changed source alongside the original revision and exact patch.
    for name,expected in overlay_manifest['files'].items():
        path=source_root/name
        if hashlib.sha256(path.read_bytes()).hexdigest()!=expected:
            raise RuntimeError('overlay source changed since preparation: '+name)
        target=frozen/'overlay'/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(path,target)
    shutil.copy2(root/'benchmarks/runtime/workspace'/(method.lower()+'_overlay')/'manifest.json',out/'overlay_manifest.json')
    (out/'native_executables.json').write_text(json.dumps(native_hashes,indent=2)+'\n')
    (out/'revision_manifest.json').write_text(json.dumps(manifest,indent=2))
    snapshot(out/'common_execution_snapshot')
    reference = root/'src/legbot_exploration/result/.reference_cache'
    # The exact same builder/cache is used by our method and all baselines.
    # Never reuse a Building denominator for a flat scene or a different spawn.
    manifest=out/'reference_manifest.json'
    subprocess.run(['.venv-jazzy/bin/python','-u','-m','legbot_exploration.voxel_reference',
        str(out/'protocol.json'),str(root/'src/legbot_bringup/worlds'/protocol['world']),
        str(root/'src/legbot_bringup/models'),str(reference),'--manifest',str(manifest)],
        cwd=root,env=env,check=True,timeout=protocol['voxel_evaluation']['reference_build_timeout_seconds'])
    references=json.loads(manifest.read_text())
    setup={'FAEL':'source /workspace/fael/devel/setup.bash',
        'TARE':('source /workspace/tare_calibrated/devel/setup.bash && '
                'export CMAKE_PREFIX_PATH=/workspace/cmu_dependencies/devel:$CMAKE_PREFIX_PATH '
                'ROS_PACKAGE_PATH=/workspace/cmu_dependencies/src:$ROS_PACKAGE_PATH '
                'LD_LIBRARY_PATH=/workspace/cmu_dependencies/devel/lib:$LD_LIBRARY_PATH'),
        'HPHS':'source /workspace/hphs/devel/setup.bash'}[method]
    start('ros1', ['python3','benchmarks/run_noetic.py','/bin/bash','-lc',
        setup+' && python3 /integration/run_'+method.lower()+'_ros1.py '+shlex.quote(ros1_protocol)])
    time.sleep(4)
    start('bridge', ['.venv-jazzy/bin/python','benchmarks/'+method.lower()+'_ros2_bridge.py',
        '--output',str(out/'transport.jsonl'),'--ros-args','-p','use_sim_time:=true'])
    parameters = dict(use_sim_time=True, localization_source='gazebo',
        metric_resolution=protocol['metric_resolution'],
        surface_height_tolerance=protocol['surface_height_tolerance'],
        robot_reference_height=protocol['robot_reference_height'],
        target_floor=protocol['target_floor'], start_floor_skip_option='false',
        world=str(root/'src/legbot_bringup/worlds'/protocol['world']),
        coverage_source='public_sensor_only', comparison_protocol_file=str(out/'protocol.json'),
        reference_file=references['ground'],voxel_reference_file=references['voxel'],
        floor_definitions_json=json.dumps(protocol['floors']), spawn_ground=protocol['spawn_ground'],
        method_label=method+'_EGO_adapted_integration',max_sim_seconds=protocol['max_sim_seconds'],
        result_directory=str(out/'results'))
    (out/'recorder.yaml').write_text(yaml.safe_dump({'/**':{'ros__parameters':parameters}}))
    start('recorder', ['.venv-jazzy/bin/python',
        'install/legbot_exploration/lib/legbot_exploration/record_exploration_metrics',
        '--ros-args','--params-file',str(out/'recorder.yaml')])
    start('launch', ['ros2','launch',str(root/'benchmarks/fael_building.launch.py')])
    print(json.dumps(processes,indent=2), flush=True)
    def finish(*_):
        stop(out)
        raise SystemExit()
    signal.signal(signal.SIGINT, finish)
    signal.signal(signal.SIGTERM, finish)
    # bwrap deliberately dies when its parent exits; keep supervision alive.
    while True:
        for result in (out/'results').glob('*.json'):
            try:row=json.loads(result.read_text())
            except (ValueError,OSError):continue
            if row.get('finalized') and row.get('settlement_state') in ('complete','failed'):
                (out/'observed_completion.json').write_text(json.dumps(dict(result=str(result),
                    termination=row.get('termination'),settlement_state=row['settlement_state']),indent=2)+'\n')
                finish()
        for item in processes:
            proc = Path('/proc')/str(item['pid'])
            if not proc.exists() or proc.joinpath('stat').read_text().split(') ',1)[1].startswith('Z '):
                print('component exited:',item['name'],flush=True)
                finish()
        time.sleep(1)


if __name__ == '__main__':
    main()
