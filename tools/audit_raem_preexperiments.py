#!/usr/bin/env python3
"""Audit completed preexperiment slots and original evidence without rewriting it."""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path
import runpy
import sys

ROOT=Path(__file__).resolve().parents[1]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch',type=Path)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args();root=args.batch.resolve()
    batch=json.loads((root/'batch.json').read_text())
    summary=json.loads((root/'summary/raem_comparison.json').read_text())
    sys.path.insert(0,str(ROOT/'benchmarks'))
    runner=runpy.run_path(str(ROOT/'benchmarks/run_raem_preexperiments.py'))
    unchanged=batch['source_identity']==runner['code_identity']()
    issues=[]
    if not unchanged:issues.append('source_changed_since_batch_freeze')
    planned={(json.loads((ROOT/p).read_text())['world'],m)
             for p in batch['scene_protocols'] for m in batch['methods']}
    grouped=defaultdict(list)
    originals={};native_audits={};references=defaultdict(set);hardware=set();drops={}
    for row in summary['trials']:
        grouped[(row['scene'],row['method'])].append(row)
        source=Path(row['source_record'])
        originals[str(source)]=hashlib.sha256(source.read_bytes()).hexdigest()
        if row['valid']:
            raw=json.loads(source.read_text());voxel=raw['voxel_metrics'];meta=raw['metadata']
            references[row['scene']].add((voxel.get('reference_signature'),voxel.get('reference_occupied_voxels')))
            hardware.add(json.dumps({k:meta.get(k) for k in ('platform','cpu','logical_cpus','gpu')},sort_keys=True))
            drops[str(source)]=voxel.get('evaluator_dropped_frames')
            if drops[str(source)]!=0:issues.append('evaluator_drops_or_missing_counter:'+str(source))
        if row['valid'] and row['method']!='ours':
            audit=source.parent.parent/'native_core_audit.json'
            passed=audit.exists() and json.loads(audit.read_text()).get('passed') is True
            native_audits[str(audit)]=passed
            if not passed:issues.append('native_core_audit_failed:'+str(source))
    counts=[]
    for scene,method in sorted(planned):
        rows=grouped[(scene,method)];valid=[r for r in rows if r['valid']]
        ids=sorted(r['trial_id'] for r in valid)
        versions={r['version_sha256'] for r in valid}
        if ids!=list(range(1,batch['repetitions']+1)):
            issues.append(f'incomplete_or_ambiguous_slots:{scene}:{method}:{ids}')
        if len(versions)!=1:issues.append(f'mixed_method_versions:{scene}:{method}')
        if any(r['experiment_stage']!='preexperiment' for r in valid):
            issues.append(f'wrong_stage:{scene}:{method}')
        counts.append(dict(scene=scene,method=method,valid_trials=len(valid),valid_trial_ids=ids,
            invalid_attempts=len(rows)-len(valid),versions=sorted(versions),
            terminations=dict(Counter(r['termination'] for r in valid))))
    for scene in {s for s,_ in planned}:
        conditions={r['condition_sha256'] for (s,_),rows in grouped.items() if s==scene
                    for r in rows if r['valid']}
        if len(conditions)!=1:issues.append('incompatible_common_conditions:'+scene)
        if len(references[scene])!=1:issues.append('inconsistent_fixed_voxel_reference:'+scene)
    if len(hardware)!=1:issues.append('hardware_changed_between_trials')
    scene_provenance=json.loads((ROOT/'benchmarks/scene_provenance.json').read_text())
    flat=json.loads((ROOT/'benchmarks/protocols/flat_scene_provenance.json').read_text())
    expected_assets={scene_provenance[k]['path']:scene_provenance[k]['sha256']
                     for k in ('local_mesh','local_world')}
    expected_assets.update({flat['source']:flat['source_sha256'],flat['derived']:flat['derived_sha256']})
    assets={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in expected_assets}
    if assets!=expected_assets:issues.append('scene_asset_provenance_mismatch')
    report=dict(passed=not issues,stage='preexperiment',issues=issues,
        expected_measured_trials=len(planned)*batch['repetitions'],
        valid_measured_trials=sum(r['valid'] for r in summary['trials']),
        invalid_measurement_attempts=sum(not r['valid'] for r in summary['trials']),
        unstarted_launch_attempts=[r for r in batch['trials'] if not r.get('result')],
        source_unchanged_through_dataset_completion=unchanged,groups=counts,
        native_core_audits=native_audits,original_result_sha256=originals,
        fixed_voxel_references={s:[dict(signature=k,occupied_voxels=n) for k,n in sorted(v)]
                                for s,v in references.items()},
        hardware=[json.loads(h) for h in sorted(hardware)],evaluator_dropped_frames=drops,
        scene_asset_sha256=assets,
        note='Measured execution failures and native early finishes remain valid; no outcome selection.')
    output=args.output or root/'summary/preexperiment_integrity.json'
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(dict(passed=report['passed'],valid=report['valid_measured_trials'],
                         issues=issues,output=str(output)),ensure_ascii=False))
    return 0 if report['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
