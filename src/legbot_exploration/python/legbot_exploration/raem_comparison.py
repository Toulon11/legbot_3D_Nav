"""RAEM-style reporting on common measurements; never controls a planner.

Partial-floor trials remain in the table. Native completion, experimental
timeout, measurement failure and independent return are separate observations.
RAEM's private occupancy implementation is not claimed to be reproduced.
"""
from collections import Counter, defaultdict
import hashlib
import json
import math
from pathlib import Path

from .literature_metrics import statistics


SCHEMA = 'raem_style_v1'
INVALID_TERMINATIONS = {'interrupted', 'recorder_error', 'capture_window_ended',
                        'manual_finish',
                        'invalid_native_perception', 'invalid_physical_configuration',
                        'invalid_reference_frame', 'transport_error'}


def _finite(value):
    return isinstance(value, (float, int)) and not isinstance(value, bool) and math.isfinite(value)


def _digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


def trial_row(record):
    m = record.get('metadata', {})
    p = m.get('comparison_protocol', {})
    if p.get('quantification', {}).get('schema') != SCHEMA:
        return None
    c, v = record.get('comparison_metrics') or {}, record.get('voxel_metrics') or {}
    phase, phase3d = c.get('exploration_phase') or {}, v.get('exploration_phase') or {}
    declared = bool(phase and phase3d and not phase3d.get('pending'))
    # A timeout has a measured endpoint but never an invented native finish.
    endpoint = phase if declared else c
    surface = phase3d if declared else v
    end = record.get('termination')
    issues = []
    observation=record.get('preexperiment_observation')
    if observation is not None:
        if observation.get('observer_end_reason')!='recorder_settled':issues.append('observer_stopped_trial')
        if not observation.get('native_inputs_admitted'):issues.append('native_inputs_not_admitted')
        if observation.get('input_issues'):issues.append('native_input_or_configuration_error')
        if not observation.get('native_resolution_audit',{}).get('valid'):issues.append('native_resolution_audit_failed')
    for passed, issue in [
        (record.get('finalized') and record.get('settlement_state') == 'complete', 'unsettled'),
        (not record.get('partial_run'), 'partial_capture'),
        (c.get('started'), 'not_started'), (c.get('measurement_valid'), 'invalid_ground_measurement'),
        (v.get('measurement_valid'), 'invalid_voxel_measurement'),
        (record.get('comparison_conditions', {}).get('valid'), 'common_conditions_invalid'),
        (end not in INVALID_TERMINATIONS, 'external_or_input_termination'),
        (not declared or phase3d.get('sensor_window_valid'), 'late_phase_sensor_boundary'),
        (all(_finite(endpoint.get(k)) for k in ('elapsed_sim_seconds', 'path_length_xy_m')),
         'missing_endpoint_time_or_distance'),
        (_finite(surface.get('occupied_volume_m3')), 'missing_occupied_volume'),
    ]:
        if not passed:
            issues.append(issue)
    floor_rows = c.get('floors', [])
    coverage = (phase.get('floor_coverage_ratio', {}) if declared else
                {f['name']: f.get('coverage_ratio') for f in floor_rows})
    visited = (set(phase.get('physically_visited_floors', [])) if declared else
               {f['name'] for f in floor_rows if f.get('visited')})
    floor_success = {f['name']: bool(f['name'] in visited and _finite(coverage.get(f['name']))
        and coverage[f['name']] + 1e-12 >= p['success_coverage_ratio']) for f in p['floors']}
    method = p.get('quantification_method', m.get('method'))
    if method=='ours' and p.get('return_home'):
        actual_home=record.get('runtime_parameters',{}).get('/legbot_explorer',{}).get('mission_home')
        if actual_home is not None and actual_home!=p.get('spawn_ground'):
            issues.append('return_target_differs_from_protocol_spawn')
    if bool(phase)!=bool(phase3d) or phase3d.get('pending'):
        issues.append('inconsistent_exploration_phase_snapshot')
    supported = p.get('native_return_supported', method == 'ours')
    attempted = bool(c.get('return_attempted'))
    returned = bool(attempted and c.get('returned_home'))
    return_state = ('not_provided' if not supported else 'success' if returned else
                    'attempted_unconfirmed' if attempted else 'not_attempted')
    common = {k: p.get(k) for k in ('world', 'spawn_ground', 'spawn_body_z', 'spawn_yaw',
        'sensor_profile', 'localization_source', 'ego_map_resolution', 'ego_max_vel', 'ego_max_acc',
        'ego_max_vy', 'ego_max_yaw_rate', 'robot_radius', 'metric_resolution', 'max_sim_seconds',
        'success_coverage_ratio', 'floors', 'voxel_evaluation', 'return_xy_tolerance',
        'return_z_tolerance', 'return_speed_tolerance', 'return_angular_speed_tolerance',
        'return_dwell_seconds', 'independent_stop_confirmation', 'return_home', 'quantification')}
    common.update({k: m.get(k) for k in ('world_sha256', 'reference_sha256',
        'common_assets_sha256', 'measurement_schema')})
    common['batch_id'] = p.get('quantification_batch_id')
    version = {k: m.get(k) for k in ('source_sha256', 'config_sha256', 'comparison_protocol_sha256')}
    version['core'] = p.get('baseline_core_source_sha256')
    row = dict(run_id=m.get('run_id'), trial_id=m.get('trial_id'), method=method,
        scene=p.get('world'), experiment_stage=p.get('experiment_stage'),
        condition_sha256=_digest(common), version_sha256=_digest(version),
        expected_repetitions=p.get('repetitions'), valid=not issues, invalid_reasons=issues,
        native_exploration_finished=declared,
        termination=end, endpoint='native_exploration_end' if declared else 'unfinished_observation_end',
        exploration_time_s=endpoint.get('elapsed_sim_seconds') if declared else None,
        observed_time_s=endpoint.get('elapsed_sim_seconds'),
        xy_distance_m=endpoint.get('path_length_xy_m'),
        occupied_volume_m3=surface.get('occupied_volume_m3'),
        fixed_reference_3d_coverage=surface.get('coverage_ratio'),
        per_floor_success=floor_success, return_supported=supported,
        return_attempted=attempted, return_state=return_state,
        independent_return_success=returned if supported else None,
        full_task_success=v.get('strict_task_success'), source_record=m.get('source_result_file'))
    return row


def representative(rows):
    eligible = [r for r in rows if r['valid'] and r['native_exploration_finished']
                and _finite(r['exploration_time_s'])]
    if not eligible:
        return None
    mean = sum(r['exploration_time_s'] for r in eligible) / len(eligible)
    return min(eligible, key=lambda r: (abs(r['exploration_time_s']-mean),
        r['trial_id'] if isinstance(r['trial_id'], int) else math.inf, str(r['run_id'])))


def summarize_raem(records):
    groups, originals = defaultdict(list), {}
    for r in records:
        row = trial_row(r)
        if row is None:
            continue
        key = (row['condition_sha256'], row['experiment_stage'], row['method'], row['version_sha256'])
        groups[key].append(row)
        originals[(row['condition_sha256'], row['method'], row['run_id'])] = r
    tables, trial_rows, curves = [], [], []
    for (condition, stage, method, version), rows in sorted(groups.items()):
        counts = Counter(r['trial_id'] for r in rows if r['valid'])
        for r in rows:
            if r['valid'] and counts[r['trial_id']] > 1:
                r['valid'] = False
                r['invalid_reasons'].append('ambiguous_duplicate_valid_trial_id')
        valid = [r for r in rows if r['valid']]
        rep = representative(valid)
        floors = sorted({f for r in rows for f in r['per_floor_success']})
        support = {r['return_supported'] for r in rows}
        if len(support) != 1:
            raise ValueError('Inconsistent native return support within frozen method version')
        supported = support.pop()
        tables.append(dict(condition_sha256=condition, experiment_stage=stage, method=method,
            scene=rows[0]['scene'], version_sha256=version, runs_found=len(rows),
            planned_repetitions=rows[0]['expected_repetitions'], valid_trials=len(valid),
            invalid_trials=len(rows)-len(valid),
            formal_comparison_eligible=stage == 'formal' and len(valid) == rows[0]['expected_repetitions'],
            native_finish_count=sum(r['native_exploration_finished'] for r in valid),
            unfinished_count=sum(not r['native_exploration_finished'] for r in valid),
            termination_counts=dict(Counter(r['termination'] for r in rows)),
            exploration_time_s=statistics(r['exploration_time_s'] for r in valid),
            unfinished_observation_time_s=statistics(r['observed_time_s'] for r in valid
                if not r['native_exploration_finished']),
            xy_distance_m=statistics(r['xy_distance_m'] for r in valid),
            occupied_volume_m3=statistics(r['occupied_volume_m3'] for r in valid),
            fixed_reference_3d_coverage=statistics(r['fixed_reference_3d_coverage'] for r in valid),
            floor_success_counts={f:sum(r['per_floor_success'].get(f, False) for r in valid) for f in floors},
            native_return_supported=supported,
            return_success_count=sum(r['independent_return_success'] is True for r in valid) if supported else None,
            return_denominator=len(valid) if supported else None,
            return_attempt_count=sum(r['return_attempted'] for r in valid),
            full_task_success_count=sum(r['full_task_success'] is True for r in valid),
            representative_run_id=rep['run_id'] if rep else None))
        trial_rows.extend(rows)
    # One reference representative per scene/condition/stage, never one per baseline.
    for table in tables:
        peers = [t for t in tables if t['condition_sha256'] == table['condition_sha256']
                 and t['experiment_stage'] == table['experiment_stage'] and t['method'] == 'ours']
        ours = peers[0] if len(peers) == 1 else None
        ref = next((r for r in trial_rows if ours and r['method'] == 'ours'
                    and r['condition_sha256'] == table['condition_sha256']
                    and r['experiment_stage'] == table['experiment_stage']
                    and r['run_id'] == ours['representative_run_id']), None)
        denominator = ref['occupied_volume_m3'] if ref else None
        table['relative_coverage_reference_run_id'] = ref['run_id'] if ref else None
        table['relative_coverage_reference_volume_m3'] = denominator
        table['relative_curve_status'] = ('available' if denominator and denominator > 0
                                           else 'no_valid_completed_ours_representative')
        selected = next((r for r in trial_rows if r['condition_sha256'] == table['condition_sha256']
                        and r['method'] == table['method'] and r['run_id'] == table['representative_run_id']), None)
        if selected is None:
            continue
        record = originals[(table['condition_sha256'], table['method'], selected['run_id'])]
        c, v = record['comparison_metrics'], record['voxel_metrics']
        end = selected['exploration_time_s']
        surface = v['exploration_phase']
        clock_origin = surface.get('boundary_stamp', surface.get('sensor_stamp'))
        if clock_origin is None:
            continue
        clock_origin -= surface['elapsed_sim_seconds']
        common = c.get('curve', [])
        for point in v.get('curve', []):
            elapsed = point['sensor_stamp']-clock_origin
            if elapsed < -1e-6 or elapsed > end+1e-6:
                continue
            # Associate the last measured odometry sample at/before this snapshot.
            # No interpolation across sensor gaps or credit for return scans.
            before = [q for q in common if q['sim_seconds'] <= elapsed+1e-6]
            distance = before[-1]['path_length_xy_m'] if before else None
            curves.append(dict(condition_sha256=table['condition_sha256'], experiment_stage=table['experiment_stage'],
                method=table['method'], run_id=selected['run_id'], elapsed_sim_seconds=elapsed,
                actual_xy_distance_m=distance, occupied_volume_m3=point['occupied_volume_m3'],
                fixed_reference_3d_coverage=point.get('coverage_ratio'),
                relative_occupied_coverage=(point['occupied_volume_m3']/denominator if denominator and denominator > 0 else None),
                reference_run_id=ref['run_id'] if ref else None))
    return dict(schema=SCHEMA, tables=tables, trials=trial_rows, representative_curves=curves,
                occupancy_definition='common Bayesian ray-updated occupied surface voxels; not RAEM private code',
                table_admission='valid measurement; no whole-building or minimum-floor success gate')


def export_raem(records, root):
    from .paper_tables import write_csv
    result = summarize_raem(records)
    root = Path(root)
    root.mkdir(parents=True, exist_ok=True)
    (root/'raem_comparison.json').write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    flattened = []
    for table in result['tables']:
        row = {}
        for k, value in table.items():
            if isinstance(value, dict):
                row.update({k+'_'+str(name): v for name, v in value.items()})
            else:
                row[k] = value
        flattened.append(row)
    write_csv(root/'raem_main_table.csv', flattened)
    write_csv(root/'raem_trials.csv', result['trials'])
    write_csv(root/'raem_representative_curves.csv', result['representative_curves'])
    return result
