#!/usr/bin/env python3
"""Run the paper entry with owned cleanup and immutable trial provenance."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from snapshot_execution import snapshot
from stop_trial import stop


def main():
    parser=argparse.ArgumentParser();parser.add_argument('directory',type=Path)
    parser.add_argument('--protocol-file',type=Path)
    parser.add_argument('--trial-id',type=int)
    args=parser.parse_args();root=Path(__file__).resolve().parents[1]
    out=args.directory.resolve();out.mkdir(parents=True,exist_ok=False)
    protocol_file=args.protocol_file or root/'src/legbot_ego_bringup/config/paper_benchmark.json'
    protocol=json.loads(protocol_file.read_text())
    if args.trial_id is not None:protocol['trial_id']=args.trial_id
    if not 1<=protocol['trial_id']<=protocol['repetitions']:raise ValueError('trial index outside protocol repetition range')
    stage=protocol.get('experiment_stage','pipeline_validation')
    if stage not in ('pipeline_validation','preexperiment','formal'):
        raise ValueError('Unsupported experiment stage')
    if stage=='pipeline_validation':
        protocol['protocol_id']+='_geometry_v2_pipeline_20261215'
    protocol['experiment_stage']=stage
    if protocol.get('quantification',{}).get('schema')=='raem_style_v1':
        protocol['quantification_method']='ours'
        protocol['native_return_supported']=True
    (out/'protocol.json').write_text(json.dumps(protocol,indent=2)+'\n')
    snapshot(out/'common_execution_snapshot')
    sources={}
    for path in sorted((root/'src/legbot_exploration').rglob('*')):
        if path.is_file() and path.suffix in {'.cpp','.h','.hpp','.inc','.py','.json','.yaml'} and 'result' not in path.parts:
            sources[str(path.relative_to(root))]=hashlib.sha256(path.read_bytes()).hexdigest()
    (out/'exploration_sources.json').write_text(json.dumps(sources,indent=2)+'\n')
    env=os.environ.copy();env.update(ROS_DOMAIN_ID='0',GZ_PARTITION='ours_'+str(int(time.time())),
        ROS_LOG_DIR=str(out/'roslogs'))
    command=['ros2','launch','legbot_ego_native','ego_exploration.launch.py',
        'protocol_file:='+str(out/'protocol.json'),'result_directory:='+str(out/'results'),
        'gazebo_gui:=false','show_layer_rviz:=false']
    child=subprocess.Popen(command,cwd=root,env=env,start_new_session=True,
        stdout=(out/'launch.log').open('w'),stderr=subprocess.STDOUT)
    item=dict(name='launch',pid=child.pid,
        start_ticks=Path(f'/proc/{child.pid}/stat').read_text().split(') ',1)[1].split()[19])
    (out/'processes.json').write_text(json.dumps(dict(partition=env['GZ_PARTITION'],domain='0',processes=[item]),indent=2))
    def finish(*_):stop(out);raise SystemExit()
    signal.signal(signal.SIGINT,finish);signal.signal(signal.SIGTERM,finish)
    print(json.dumps(dict(pid=child.pid,stage=stage,protocol=protocol['protocol_id'])),flush=True)
    while child.poll() is None:
        for result in (out/'results').glob('*.json'):
            try:row=json.loads(result.read_text())
            except (ValueError,OSError):continue
            if row.get('finalized') and row.get('settlement_state') in ('complete','failed'):
                (out/'observed_completion.json').write_text(json.dumps(dict(result=str(result),
                    termination=row.get('termination'),settlement_state=row['settlement_state']),indent=2)+'\n')
                finish()
        time.sleep(1.)
    print('paper launch exited:',child.returncode,flush=True);finish()


if __name__=='__main__':main()
