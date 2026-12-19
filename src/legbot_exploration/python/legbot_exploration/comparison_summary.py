"""Aggregate common-measurement trials without pooling incompatible protocols."""
from collections import defaultdict
import math
from .benchmark_metrics import distribution
from .literature_metrics import statistics


def binomial_summary(successes,trials):
    """Wilson 95% interval; an absent experiment is not a zero success rate."""
    if not 0<=successes<=trials:raise ValueError('invalid success/trial counts')
    if not trials:return dict(successes=0,trials=0,rate=None,ci95=None)
    z=1.959963984540054;p=successes/trials;denominator=1+z*z/trials
    centre=(p+z*z/(2*trials))/denominator
    half=z*math.sqrt(p*(1-p)/trials+z*z/(4*trials*trials))/denominator
    return dict(successes=successes,trials=trials,rate=p,
        ci95=[max(0.,centre-half),min(1.,centre+half)],interval='Wilson 95%')


def summarize_common(records):
    grouped=defaultdict(list)
    for result in records:
        if not result.get('comparison_metrics'):continue
        m=result['metadata']
        key=tuple(m.get(k) for k in ('method','comparison_protocol_sha256','world_sha256',
            'reference_sha256','common_assets_sha256','source_sha256','config_sha256','measurement_schema'))
        grouped[key].append(result)
    output=[]
    for key,runs in grouped.items():
        finished=[r for r in runs if r.get('finalized') and r['comparison_metrics'].get('started') and not r.get('partial_run')]
        nonformal={'interface_validation','pipeline_validation','preexperiment'}
        eligible=[r for r in finished if r['metadata'].get('comparison_protocol',{}).get('experiment_stage') not in nonformal]
        valid=[r for r in eligible if r['comparison_metrics'].get('measurement_valid') and r.get('comparison_conditions',{}).get('valid')]
        valid=[r for r in valid if not r['metadata'].get('comparison_protocol',{}).get('voxel_evaluation',{}).get('enabled')
            or r.get('voxel_metrics',{}).get('measurement_valid')]
        # Retain every invalid measurement. A replacement can supply the one
        # valid observation for that index; two valid outcomes (including a
        # genuine algorithm failure) remain ambiguous and are both excluded.
        ids=defaultdict(list)
        for r in eligible:ids[r['metadata'].get('trial_id')].append(r)
        duplicate=[trial for trial,rows in ids.items() if len(rows)>1]
        valid_ids=defaultdict(list)
        for r in valid:valid_ids[r['metadata'].get('trial_id')].append(r)
        ambiguous=[trial for trial,rows in valid_ids.items() if len(rows)>1]
        valid=[r for r in valid if r['metadata'].get('trial_id') not in ambiguous]
        def stats(values):
            values=list(values);return dict(distribution(values),minimum=min(values) if values else None)
        fields=('elapsed_sim_seconds','elapsed_wall_seconds','path_length_xy_m','coverage_ratio',
                'all_floors_coverage_sim_seconds','path_at_all_floors_coverage_m',
                'body_path_length_xyz_m','occupied_hit_volume_m3','occupied_hit_efficiency_m3_per_sim_s')
        floors=sorted({(f['ground_height_m'],f['name']) for r in runs for f in r['comparison_metrics']['floors']})
        output.append(dict(method=key[0],experiment_stage=runs[0]['metadata'].get('comparison_protocol',{}).get('experiment_stage','unspecified'),protocol_sha256=key[1],world_sha256=key[2],reference_sha256=key[3],
            common_assets_sha256=key[4],source_sha256=key[5],config_sha256=key[6],measurement_schema=key[7],
            runs_found=len(runs),finished_runs=len(finished),valid_trials=len(valid),
            formal_comparison_eligible=runs[0]['metadata'].get('comparison_protocol',{}).get('experiment_stage')=='formal',
            nonformal_finished_runs=len(finished)-len(eligible),
            interface_validation_finished_runs=sum(r['metadata'].get('comparison_protocol',{}).get('experiment_stage')=='interface_validation' for r in finished),
            pipeline_validation_finished_runs=sum(r['metadata'].get('comparison_protocol',{}).get('experiment_stage')=='pipeline_validation' for r in finished),
            preexperiment_finished_runs=sum(r['metadata'].get('comparison_protocol',{}).get('experiment_stage')=='preexperiment' for r in finished),
            invalid_or_duplicate_finished_runs=len(eligible)-len(valid),duplicate_trial_ids=duplicate,
            ambiguous_valid_trial_ids=ambiguous,
            success_count=sum(r['comparison_metrics']['success'] is True for r in valid),
            success_rate=None if not valid else sum(r['comparison_metrics']['success'] is True for r in valid)/len(valid),
            strict_mission_success=binomial_summary(sum(r.get('voxel_metrics',{}).get('strict_task_success') is True
                for r in valid),sum(r.get('voxel_metrics',{}).get('strict_task_success') is not None for r in valid)),
            native_return=binomial_summary(sum(r['comparison_metrics'].get('return_attempted') is True and
                r['comparison_metrics'].get('returned_home') is True for r in valid),
                sum(r['comparison_metrics'].get('return_attempted') is True for r in valid)),
            return_attempt_count=sum(r['comparison_metrics'].get('return_attempted') is True for r in valid),
            return_success_count=sum(r['comparison_metrics'].get('return_attempted') is True and
                r['comparison_metrics'].get('returned_home') is True for r in valid),
            all_floor_exploration_visit_count=sum(set((r['comparison_metrics'].get('exploration_phase') or {}).get(
                'physically_visited_floors',[])) >= {f['name'] for f in r['metadata']['comparison_protocol'].get('floors',[])}
                and bool(r['metadata']['comparison_protocol'].get('floors')) for r in valid),
            per_run_metrics={name:stats(r['comparison_metrics'][name] for r in valid if r['comparison_metrics'].get(name) is not None) for name in fields},
            exploration_phase_per_run={name:stats(r['comparison_metrics']['exploration_phase'][name]
                for r in valid if (r['comparison_metrics'].get('exploration_phase') or {}).get(name) is not None)
                for name in ('elapsed_sim_seconds','elapsed_wall_seconds','path_length_xy_m','coverage_ratio',
                             'occupied_hit_volume_m3','occupied_hit_efficiency_m3_per_sim_s')},
            pct_planning_per_run={name:statistics(r['pct_planning_metrics'][name]['mean']
                for r in valid if r.get('pct_planning_metrics',{}).get(name,{}).get('mean') is not None)
                for name in ('query_total_ms','search_only_ms','native_discovered_nodes','complete_path_length_xyz_m','complete_path_mean_curvature_m_inv')},
            voxel_success_count=sum(r.get('voxel_metrics',{}).get('task_success') is True for r in valid),
            voxel_success_rate=(sum(r.get('voxel_metrics',{}).get('task_success') is True for r in valid)/
                sum(r.get('voxel_metrics',{}).get('task_success') is not None for r in valid))
                if any(r.get('voxel_metrics',{}).get('task_success') is not None for r in valid) else None,
            voxel_per_run={name:stats(r['voxel_metrics'][name] for r in valid
                if r.get('voxel_metrics',{}).get(name) is not None)
                for name in ('coverage_ratio','occupied_volume_m3')},
            voxel_exploration_per_run={name:stats(r['voxel_metrics']['exploration_phase'][name] for r in valid
                if (r.get('voxel_metrics',{}).get('exploration_phase') or {}).get(name) is not None)
                for name in ('coverage_ratio','occupied_volume_m3')},
            pct_complete_success_per_run=statistics(r['pct_planning_metrics']['complete_success_rate']
                for r in valid if r.get('pct_planning_metrics',{}).get('complete_success_rate') is not None),
            floors=[dict(name=name,ground_height_m=height,
                coverage_ratio=stats(f['coverage_ratio'] for r in valid for f in r['comparison_metrics']['floors'] if f['name']==name and f['coverage_ratio'] is not None),
                physical_arrival_count=sum(f['visited'] for r in valid for f in r['comparison_metrics']['floors'] if f['name']==name),
                exploration_success_count=sum(r.get('voxel_metrics',{}).get('per_floor_exploration_success',{}).get(name) is True
                    for r in valid if isinstance(r.get('voxel_metrics',{}).get('per_floor_exploration_success'),dict)),
                coverage_success_count=sum(f['visited'] and f['coverage_ratio'] is not None and f['coverage_ratio']>=r['metadata']['comparison_protocol']['success_coverage_ratio']
                    for r in valid for f in r['comparison_metrics']['floors'] if f['name']==name)) for height,name in floors]))
    return output
