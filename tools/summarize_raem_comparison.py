#!/usr/bin/env python3
"""Export the agreed RAEM-style tables from explicitly named trial directories."""
import argparse
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/legbot_exploration/python'))
from legbot_exploration.raem_comparison import export_raem
from legbot_exploration.paper_tables import write_csv


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('inputs',nargs='+',type=Path)
    parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args();records=[];seen=set();identity_audit=[]
    for p in args.inputs:
        for path in ([p] if p.is_file() else sorted(p.rglob('results/*.json'))):
            if path.resolve() in seen:continue
            seen.add(path.resolve())
            try:r=json.loads(path.read_text())
            except (OSError,ValueError):continue
            if not isinstance(r,dict) or not r.get('comparison_metrics'):continue
            observation=path.parent.parent.parent/'trial_observation.json'
            if observation.exists():
                r['preexperiment_observation']=json.loads(observation.read_text())
            # Older baseline launches omitted the recorder's redundant ROS
            # trial_id argument. The frozen per-run protocol and the supervisor
            # observation still identify each physical run unambiguously. Use
            # that identity only when all three independent copies agree; never
            # edit the original result or resolve a real duplicate by selection.
            meta=r['metadata'];protocol=meta.get('comparison_protocol',{})
            expected=protocol.get('trial_id')
            if expected is not None and meta.get('trial_id')!=expected:
                frozen=path.parent.parent/'protocol.json'
                observed=r.get('preexperiment_observation',{})
                verified=(frozen.exists() and json.loads(frozen.read_text()).get('trial_id')==expected
                          and observed.get('trial_id')==expected)
                identity_audit.append(dict(source=str(path.resolve()),
                    recorder_trial_id=meta.get('trial_id'),protocol_trial_id=expected,
                    correction_verified_by_frozen_protocol_and_supervisor=verified))
                if verified:
                    meta['recorder_reported_trial_id']=meta.get('trial_id')
                    meta['trial_id']=expected
            r['metadata']['source_result_file']=str(path.resolve());records.append(r)
    result=export_raem(records,args.output)
    by_source={r['metadata']['source_result_file']:r for r in records}
    floor_endpoints=[]
    for row in result['trials']:
        record=by_source[row['source_record']]
        c=record['comparison_metrics'];p=record['metadata']['comparison_protocol']
        phase=c.get('exploration_phase') or {}
        declared=row['native_exploration_finished']
        coverage=(phase.get('floor_coverage_ratio',{}) if declared else
                  {f['name']:f.get('coverage_ratio') for f in c.get('floors',[])})
        visited=(set(phase.get('physically_visited_floors',[])) if declared else
                 {f['name'] for f in c.get('floors',[]) if f.get('visited')})
        for floor in p['floors']:
            name=floor['name']
            floor_endpoints.append(dict(scene=row['scene'],method=row['method'],
                trial_id=row['trial_id'],run_id=row['run_id'],valid=row['valid'],
                endpoint=row['endpoint'],floor=name,physically_visited=name in visited,
                ground_coverage_ratio=coverage.get(name),
                success_threshold=p['success_coverage_ratio'],
                floor_success=row['per_floor_success'][name],source_record=row['source_record']))
    write_csv(args.output/'raem_floor_endpoints.csv',floor_endpoints)
    (args.output/'raem_identity_audit.json').write_text(json.dumps(identity_audit,indent=2)+'\n')
    print(json.dumps(dict(records=len(records),tables=len(result['tables']),
        output=str(args.output.resolve())),ensure_ascii=False))


if __name__=='__main__':main()
