#!/usr/bin/env python3
"""Sequential, resumable common-platform preexperiments; no planner commands.

Every trial has its own launch, immutable protocol, original logs and recorder
settlement. Input admission failure is not an algorithm failure or a timeout.
Only recorded process groups may be stopped. Baseline core audits run before
every trial; an upstream or shared-source change aborts the batch.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

from audit_native_core import audit
from stop_trial import stop

ROOT=Path(__file__).resolve().parents[1]


def digest_files(paths):
    return {str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(set(paths)) if p.is_file() and '__pycache__' not in p.parts
            and p.suffix not in ('.pyc','.log')}


def code_identity():
    paths=[]
    for package in ('go2_description','legbot_runtime','unitree_go','unitree_api'):
        paths.extend(p for p in (ROOT/'src'/package).rglob('*') if p.is_file())
    for package in ('legbot_exploration','ego_planner','legbot_ego_bringup','legbot_bringup'):
        paths.extend(p for p in (ROOT/'src'/package).rglob('*') if p.is_file()
            and p.suffix in ('.cpp','.hpp','.h','.inc','.py','.json','.yaml','.xacro','.urdf','.xml')
            and 'result' not in p.parts)
    paths.extend(p for p in (ROOT/'benchmarks').glob('*') if p.suffix in ('.py','.launch','.json'))
    paths.extend((ROOT/'benchmarks/protocols').glob('*.json'))
    return digest_files(paths)


def load_result(trial):
    records=[]
    for p in (trial/'results').glob('*.json'):
        try:r=json.loads(p.read_text())
        except (OSError,ValueError):continue
        if isinstance(r,dict) and r.get('metadata',{}).get('run_id'):
            records.append((p,r))
    return max(records,key=lambda item:item[0].stat().st_mtime,default=(None,None))


def inputs(trial):
    path=trial/'transport.jsonl'
    if not path.exists():return False,[]
    admitted=False;issues=[]
    with path.open() as f:
        for line in f:
            try:r=json.loads(line)
            except ValueError:continue
            kind=r.get('kind')
            admitted|=kind=='native_start_admitted'
            if kind in ('transport_error','invalid_physical_configuration','invalid_native_perception',
                        'invalid_reference_frame'):issues.append(r)
    return admitted,issues


def native_resolution_audit(trial,method):
    if method=='ours':return dict(valid=True,scope='ROS2_parameter_audit_in_recorder')
    file=trial/'native_runtime_parameters.json'
    if not file.exists():return dict(valid=False,reason='native_runtime_parameters_missing')
    params=json.loads(file.read_text())['packet']['parameters']
    expected={
        'HPHS':{'/octomap_server':{'resolution':.2},
                '/move_base':{'global_costmap/resolution':.2,'local_costmap/resolution':.2}},
        'TARE':{'/sensor_coverage_planner/tare_planner_node':{
            'rolling_occupancy_grid/resolution_x':.2,'rolling_occupancy_grid/resolution_y':.2,
            'rolling_occupancy_grid/resolution_z':.2,'kSurfaceCloudDwzLeafSize':.2}},
        'FAEL':{'/topo_planner_node':{'UFOMap/resolution':.2,'GridMap2D/grid_size':.2}}
    }[method]
    mismatches=[]
    for node,values in expected.items():
        for key,value in values.items():
            actual=params.get(node,{})
            for part in key.split('/'):
                actual=actual.get(part) if isinstance(actual,dict) else None
            if actual!=value:mismatches.append(dict(node=node,parameter=key,actual=actual,expected=value))
    return dict(valid=not mismatches,mismatches=mismatches)


def cleanup(trial):
    if not (trial/'processes.json').exists():return
    stop(trial)
    deadline=time.monotonic()+55
    items=json.loads((trial/'processes.json').read_text())['processes']
    while time.monotonic()<deadline:
        alive=[]
        for item in items:
            try:fields=Path(f'/proc/{item["pid"]}/stat').read_text().split(') ',1)[1].split()
            except FileNotFoundError:continue
            if fields[0]!='Z' and fields[19]==item['start_ticks']:alive.append(item)
        if not alive:return
        time.sleep(.5)
    # The recorder has had its complete settlement grace period. Refuse a
    # second simulator while any owned process still lives; do not kill broadly.
    raise RuntimeError('Owned process groups remain after settlement: '+str(alive))


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('directory',type=Path)
    ap.add_argument('--max-trials',type=int)
    ap.add_argument('--resume',action='store_true')
    args=ap.parse_args();out=args.directory.resolve()
    if args.resume:
        batch=json.loads((out/'batch.json').read_text())
    else:
        out.mkdir(parents=True,exist_ok=False)
        batch=dict(batch_id='raem_common_preexperiment_20261218_v3',stage='preexperiment',
            repetitions=3,formal_repetitions=20,methods=['HPHS','TARE','FAEL','ours'],
            scene_protocols=['benchmarks/protocols/raem_preexperiment_flat.json',
                             'benchmarks/protocols/raem_preexperiment_building.json'],
            native_input_admission_limit_sim_s=90.,startup_wall_limit_s=600.,
            trial_wall_limit_s=18000.,source_identity=code_identity(),trials=[])
        (out/'batch.json').write_text(json.dumps(batch,indent=2)+'\n')
    if batch['source_identity']!=code_identity():raise RuntimeError('Frozen code changed; use a new batch')
    current=None
    def interrupted(*_):
        if current is not None:cleanup(current)
        raise SystemExit(130)
    signal.signal(signal.SIGINT,interrupted);signal.signal(signal.SIGTERM,interrupted)
    completed={r['trial_key'] for r in batch['trials']}
    count=0
    for protocol_path in batch['scene_protocols']:
        base=json.loads((ROOT/protocol_path).read_text())
        for index in range(1,4):
            for method in batch['methods']:
                key=f'{Path(base["world"]).stem}_{index}_{method}'
                if key in completed:continue
                if args.max_trials and count>=args.max_trials:return
                if code_identity()!=batch['source_identity']:raise RuntimeError('Frozen code changed')
                for port in (11371,11379):
                    with socket.socket() as sock:
                        sock.settimeout(.2)
                        if sock.connect_ex(('127.0.0.1',port))==0:
                            raise RuntimeError(f'Port {port} still in use; refusing simultaneous trials')
                if method!='ours':audit(method)
                directory=out/key
                directory.mkdir(exist_ok=False)
                p=dict(base,trial_id=index,quantification_batch_id=batch['batch_id'])
                proto=directory/'input_protocol.json';proto.write_text(json.dumps(p,indent=2)+'\n')
                current=directory/'trial'
                launcher='start_ours_trial.py' if method=='ours' else 'start_baseline_trial.py'
                command=[sys.executable,str(ROOT/'benchmarks'/launcher),str(current),'--protocol-file',str(proto)]
                if method!='ours':command+=['--method',method]
                began=time.monotonic();reason=None;next_progress=0.
                print(json.dumps(dict(event='trial_start',key=key,protocol=str(proto))),flush=True)
                with (directory/'supervisor.log').open('w') as log:
                    proc=subprocess.Popen(command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
                    while True:
                        elapsed=time.monotonic()-began
                        path,r=load_result(current)
                        if r and r.get('finalized') and r.get('settlement_state') in ('complete','failed'):
                            reason='recorder_settled';break
                        admitted,issues=(True,[]) if method=='ours' else inputs(current)
                        sim=(r or {}).get('comparison_metrics',{}).get('elapsed_sim_seconds')
                        if r and r.get('comparison_conditions',{}).get('mismatches'):
                            reason='common_runtime_parameter_mismatch';break
                        if issues:reason='invalid_native_input_or_configuration';break
                        if sim is not None and sim>=batch['native_input_admission_limit_sim_s'] and not admitted:
                            reason='native_inputs_not_admitted';break
                        if (r is None or not r.get('comparison_metrics',{}).get('started')) and elapsed>batch['startup_wall_limit_s']:
                            reason='startup_wall_timeout';break
                        if elapsed>batch['trial_wall_limit_s']:reason='trial_wall_timeout';break
                        if proc.poll() is not None:reason='supervisor_exited_before_settlement';break
                        if elapsed>=next_progress:
                            print(json.dumps(dict(event='trial_progress',key=key,wall_s=round(elapsed),
                                sim_s=sim,native_admitted=admitted)),flush=True)
                            next_progress=elapsed+30
                        time.sleep(2.)
                    cleanup(current)
                    try:proc.wait(timeout=15)
                    except subprocess.TimeoutExpired:raise RuntimeError('Trial supervisor did not exit')
                path,r=load_result(current)
                admitted,issues=(True,[]) if method=='ours' else inputs(current)
                item=dict(trial_key=key,method=method,scene=base['world'],trial_id=index,
                    observer_end_reason=reason,native_inputs_admitted=admitted,input_issues=issues,
                    result=str(path) if path else None,termination=(r or {}).get('termination'),
                    settlement_state=(r or {}).get('settlement_state'),wall_s=round(time.monotonic()-began,2))
                item['native_resolution_audit']=native_resolution_audit(current,method)
                (directory/'trial_observation.json').write_text(json.dumps(item,indent=2)+'\n')
                batch['trials'].append(item)
                batch['source_unchanged_after_trials']=batch['source_identity']==code_identity()
                (out/'batch.json').write_text(json.dumps(batch,indent=2)+'\n')
                print(json.dumps(dict(event='trial_end',**item)),flush=True)
                subprocess.run([sys.executable,str(ROOT/'tools/summarize_raem_comparison.py'),str(out),
                    '--output',str(out/'summary')],cwd=ROOT,check=True)
                current=None;count+=1
    batch['status']='preexperiments_finished_not_formal_admission'
    (out/'batch.json').write_text(json.dumps(batch,indent=2)+'\n')


if __name__=='__main__':main()
