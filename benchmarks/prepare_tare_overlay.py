#!/usr/bin/env python3
"""Calibrated TARE copy; upstream remains read-only and hash-locked."""
import difflib
import hashlib
import json
from pathlib import Path
import shutil
import subprocess


def main():
    base=Path(__file__).resolve().parent
    upstream=base/'upstream/TARE'
    lock=next(s for s in json.loads((base/'upstream_lock.json').read_text())['sources'] if s['method']=='TARE')
    if subprocess.check_output(['git','-C',str(upstream),'rev-parse','HEAD'],text=True).strip()!=lock['commit']:
        raise RuntimeError('TARE revision differs from lock')
    if subprocess.check_output(['git','-C',str(upstream),'status','--porcelain'],text=True).strip():
        raise RuntimeError('Upstream TARE must remain clean')
    target=base/'runtime/workspace/tare_overlay/tare_planner'
    if target.exists():shutil.rmtree(target)
    shutil.copytree(upstream/'src/tare_planner',target)
    changes={}
    def edit(name,old,new,count=1):
        p=target/name;s=p.read_text()
        if s.count(old)!=count:raise RuntimeError(f'Patch context drift: {name}: {old[:60]}')
        changes.setdefault(name,s)
        p.write_text(s.replace(old,new))
    controller='src/sensor_coverage_planner/sensor_coverage_planner_ground.cpp'
    edit(controller,'  exploration_finish_pub_.publish(exploration_finished_msg);',
        '''  exploration_finish_pub_.publish(exploration_finished_msg);
  static ros::Publisher benchmark_stopped_pub = ros::NodeHandle().advertise<std_msgs::Bool>("/benchmark/tare_stopped",1,true);
  std_msgs::Bool benchmark_stopped; benchmark_stopped.data=stopped_;
  benchmark_stopped_pub.publish(benchmark_stopped);''')
    diff=''.join(''.join(difflib.unified_diff(before.splitlines(True),(target/name).read_text().splitlines(True),
        fromfile='a/'+name,tofile='b/'+name)) for name,before in changes.items())
    (base/'tare_interface.patch').write_text(diff)
    manifest=dict(upstream_commit=lock['commit'],patch_sha256=hashlib.sha256(diff.encode()).hexdigest(),
        stage='interface_validation',scope='native_core_v1_existing_stopped_feedback_only',
        candidate_heading_assumption='upstream unchanged',
        pending=['native_sensor_assumptions_disclosure','complete exploration and return trial'],
        files={name:hashlib.sha256((target/name).read_bytes()).hexdigest() for name in changes})
    (target.parent/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(json.dumps(manifest,indent=2))


if __name__=='__main__':main()
