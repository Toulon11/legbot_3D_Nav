#!/usr/bin/env python3
"""Record the exact shared executor/evaluator used by an adapted baseline.

An upstream revision alone does not identify the modified common EGO backend.
Copy sources/configuration and hash installed executables before starting a run.
This captures provenance only; it does not certify benchmark eligibility.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess


def snapshot(directory, timing='before_launch'):
    root=Path(__file__).resolve().parents[1]
    out=Path(directory);out.mkdir(parents=True,exist_ok=False)
    sources={}
    suffixes={'.cpp','.h','.hpp','.inc','.py','.yaml','.json','.xml','.cmake','.txt','.msg'}
    for package in ('ego_planner','legbot_runtime','legbot_ego_bringup'):
        for p in sorted((root/'src'/package).rglob('*')):
            if (not p.is_file() or p.suffix not in suffixes or
                    any(part in {'test','__pycache__','.git'} for part in p.parts)):
                continue
            rel=p.relative_to(root);target=out/'sources'/rel
            target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,target)
            sources[str(rel)]=hashlib.sha256(target.read_bytes()).hexdigest()
    for rel in ('src/legbot_bringup/config/ego.yaml',
                'src/legbot_exploration/python/legbot_exploration/benchmark_recorder.py',
                'src/legbot_exploration/python/legbot_exploration/voxel_metrics.py',
                'src/legbot_exploration/python/legbot_exploration/voxel_geometry.py',
                'src/legbot_exploration/python/legbot_exploration/voxel_reference.py',
                'src/legbot_exploration/python/legbot_exploration/comparison_metrics.py',
                'src/legbot_exploration/python/legbot_exploration/evaluation_trajectory.py',
                'src/legbot_exploration/python/legbot_exploration/literature_metrics.py',
                'src/legbot_exploration/python/legbot_exploration/experiment_progress.py',
                'src/legbot_exploration/python/legbot_exploration/raem_comparison.py',
                'src/legbot_exploration/python/legbot_exploration/comparison_summary.py',
                'src/legbot_exploration/python/legbot_exploration/paper_tables.py'):
        p=root/rel;target=out/'sources'/rel;target.parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(p,target);sources[rel]=hashlib.sha256(target.read_bytes()).hexdigest()
    binaries={}
    for name in ('ego_planner_node','traj_server'):
        p=root/'install/ego_planner/lib/ego_planner'/name
        binaries[str(p.relative_to(root))]=hashlib.sha256(p.read_bytes()).hexdigest()
    revision=subprocess.check_output(['git','-C',str(root),'rev-parse','HEAD'],text=True).strip()
    result=dict(stage='provenance_only_not_experiment_admission',capture_timing=timing,
                repository_revision=revision,sources=sources,installed_executables=binaries)
    (out/'manifest.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('directory',type=Path)
    parser.add_argument('--timing',default='before_launch')
    args=parser.parse_args();r=snapshot(args.directory,args.timing)
    print(json.dumps(dict(source_files=len(r['sources']),executables=len(r['installed_executables']))))
