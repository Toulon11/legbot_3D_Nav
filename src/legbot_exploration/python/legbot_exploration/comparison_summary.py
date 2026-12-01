"""Aggregate common-measurement trials without pooling incompatible protocols."""
from collections import defaultdict
from .benchmark_metrics import distribution


def summarize_common(records):
    grouped=defaultdict(list)
    for result in records:
        if 'comparison_metrics' not in result:continue
        m=result['metadata']
        key=tuple(m.get(k) for k in ('method','comparison_protocol_sha256','world_sha256',
            'reference_sha256','common_assets_sha256','source_sha256','config_sha256'))
        grouped[key].append(result)
    output=[]
    for key,runs in grouped.items():
        finished=[r for r in runs if r.get('finalized') and r['comparison_metrics'].get('started') and not r.get('partial_run')]
        valid=[r for r in finished if r['comparison_metrics'].get('measurement_valid') and r.get('comparison_conditions',{}).get('valid')]
        # Reusing a repetition index is visible and excludes that index rather
        # than allowing selective replacement of an inconvenient trial.
        ids=defaultdict(list)
        for r in finished:ids[r['metadata'].get('trial_id')].append(r)
        duplicate=[trial for trial,rows in ids.items() if len(rows)>1]
        valid=[r for r in valid if r['metadata'].get('trial_id') not in duplicate]
        def stats(values):
            values=list(values);return dict(distribution(values),minimum=min(values) if values else None)
        fields=('elapsed_sim_seconds','elapsed_wall_seconds','path_length_xy_m','coverage_ratio',
                'all_floors_coverage_sim_seconds','path_at_all_floors_coverage_m')
        floors=sorted({(f['ground_height_m'],f['name']) for r in runs for f in r['comparison_metrics']['floors']})
        output.append(dict(method=key[0],protocol_sha256=key[1],world_sha256=key[2],reference_sha256=key[3],
            common_assets_sha256=key[4],source_sha256=key[5],config_sha256=key[6],
            runs_found=len(runs),finished_runs=len(finished),valid_trials=len(valid),
            invalid_or_duplicate_finished_runs=len(finished)-len(valid),duplicate_trial_ids=duplicate,
            success_count=sum(r['comparison_metrics']['success'] is True for r in valid),
            success_rate=None if not valid else sum(r['comparison_metrics']['success'] is True for r in valid)/len(valid),
            per_run_metrics={name:stats(r['comparison_metrics'][name] for r in valid if r['comparison_metrics'].get(name) is not None) for name in fields},
            floors=[dict(name=name,ground_height_m=height,
                coverage_ratio=stats(f['coverage_ratio'] for r in valid for f in r['comparison_metrics']['floors'] if f['name']==name and f['coverage_ratio'] is not None),
                physical_arrival_count=sum(f['visited'] for r in valid for f in r['comparison_metrics']['floors'] if f['name']==name),
                coverage_success_count=sum(f['coverage_ratio'] is not None and f['coverage_ratio']>=r['metadata']['comparison_protocol']['success_coverage_ratio']
                    for r in valid for f in r['comparison_metrics']['floors'] if f['name']==name)) for height,name in floors]))
    return output
