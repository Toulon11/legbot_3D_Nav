#!/usr/bin/env python3
"""Audit a five/ten-repeat checkpoint or the complete formal batch."""
import argparse
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path

from run_raem_formal import (
    METHODS, REPETITIONS, REPETITION_LIMITS, digest, read_json, settled_attempts,
    summary_directory, validate_settled, write_json,
)


def write_csv(path, rows):
    with path.open('w', newline='', encoding='utf-8-sig') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def audit_formal(out, through=REPETITIONS):
    if through not in REPETITION_LIMITS:
        raise ValueError('Unsupported formal audit scope.')
    batch = read_json(out / 'batch.json')
    summary_dir = summary_directory(out, through)
    summary = read_json(summary_dir / 'raem_comparison.json')
    all_slots = {slot['slot'] for slot in batch['plan']}
    expected = {slot['slot'] for slot in batch['plan'] if slot['trial_id'] <= through}
    target = len(METHODS) * 2 * through
    full = through == REPETITIONS
    if (batch['stage'] != 'formal' or batch['repetitions'] != REPETITIONS or
            len(all_slots) != 160 or len(expected) != target):
        raise ValueError('Frozen plan or requested checkpoint has the wrong number of slots.')
    observations = [row for row in settled_attempts(out) if row['trial_key'] in expected]
    slots = validate_settled(observations)
    if set(slots) != expected:
        raise ValueError(f'Missing or unexpected formal slots: {sorted(expected ^ set(slots))}')
    valid_rows = [row for row in summary['trials'] if row['valid']]
    if len(valid_rows) != target or len(summary['tables']) != 8:
        raise ValueError('The summary does not cover the requested runs and groups.')
    if any(t['experiment_stage'] != 'formal' or t['formal_comparison_eligible'] != full or t['valid_trials'] != through
           for t in summary['tables']):
        raise ValueError('A formal group is ineligible or has the wrong size.')
    by_source = {row['result']: row for row in slots.values()}
    if set(by_source) != {row['source_record'] for row in valid_rows}:
        raise ValueError('Summary and settled trial records disagree.')
    if read_json(summary_dir / 'raem_identity_audit.json'):
        raise ValueError('Formal trials require matching original trial IDs.')
    references, hardware = defaultdict(set), set()
    outcome_rows = []
    groups = defaultdict(list)
    for row in valid_rows:
        scene, method = row['scene'], row['method']
        source = Path(row['source_record'])
        raw = read_json(source)
        meta = raw['metadata']
        voxel = raw['voxel_metrics']
        protocol = meta['comparison_protocol']
        observed = by_source[str(source)]
        if (protocol.get('quantification_batch_id') != batch['batch_id'] or
                protocol['experiment_stage'] != 'formal' or protocol['trial_id'] != observed['trial_id'] or
                meta['trial_id'] != observed['trial_id'] or voxel.get('evaluator_dropped_frames') != 0):
            raise ValueError(f'Protocol or measurement audit failed: {source}')
        references[scene].add((voxel['reference_signature'], voxel['reference_occupied_voxels']))
        hardware.add(json.dumps({key: meta.get(key) for key in ('platform', 'cpu', 'logical_cpus', 'gpu')}, sort_keys=True))
        if method != 'ours':
            native = read_json(source.parent.parent / 'native_core_audit.json')
            if not native['passed'] or not observed['native_resolution_audit']['valid']:
                raise ValueError(f'Native core or resolution audit failed: {source}')
        comparison = raw['comparison_metrics']
        if row['native_exploration_finished']:
            visited = set(comparison['exploration_phase']['physically_visited_floors'])
        else:
            visited = {floor['name'] for floor in comparison['floors'] if floor['visited']}
        floor_names = {floor['name'] for floor in protocol['floors']}
        start_floor = protocol['floors'][0]['name']
        upper_visit = bool(visited & (floor_names - {start_floor}))
        all_visit = floor_names <= visited
        outcome = dict(scene=scene, method=method, trial_id=row['trial_id'], run_id=row['run_id'],
                       termination=row['termination'], native_exploration_finished=row['native_exploration_finished'],
                       physically_visited_floors=';'.join(sorted(visited)),
                       upper_floor_visited=upper_visit, all_floors_visited=all_visit,
                       per_floor_success=';'.join(name for name, passed in sorted(row['per_floor_success'].items()) if passed),
                       return_supported=row['return_supported'], return_attempted=row['return_attempted'],
                       independent_return_success=row['independent_return_success'],
                       strict_mission_success=row['full_task_success'], source_record=str(source))
        outcome_rows.append(outcome)
        groups[scene, method].append(outcome)
    if len(hardware) != 1 or any(len(ref) != 1 for ref in references.values()):
        raise ValueError('Hardware or fixed reference changed within the formal batch.')
    counts = []
    for (scene, method), rows in sorted(groups.items()):
        if method not in METHODS or sorted(row['trial_id'] for row in rows) != list(range(1, through + 1)):
            raise ValueError(f'Inconsistent repetition IDs for {scene}, {method}.')
        upper = [row for row in rows if row['upper_floor_visited']]
        complete = [row for row in rows if row['all_floors_visited']]
        visit_counts = Counter(name for row in rows for name in row['physically_visited_floors'].split(';') if name)
        supported = rows[0]['return_supported']
        counts.append(dict(scene=scene, method=method, valid_trials=len(rows),
                           floor_1_visited=visit_counts['floor_1'], floor_2_visited=visit_counts['floor_2'] if scene.startswith('Building') else None,
                           floor_3_visited=visit_counts['floor_3'] if scene.startswith('Building') else None,
                           floor_4_visited=visit_counts['floor_4'] if scene.startswith('Building') else None,
                           upper_floor_visited=len(upper) if scene.startswith('Building') else None,
                           all_floors_visited=len(complete), return_supported=supported,
                           return_attempts=sum(row['return_attempted'] for row in rows) if supported else None,
                           return_success=sum(row['independent_return_success'] is True for row in rows) if supported else None,
                           return_success_after_upper_visit=sum(row['independent_return_success'] is True for row in upper)
                           if supported and scene.startswith('Building') else None,
                           return_success_after_all_floors=sum(row['independent_return_success'] is True for row in complete)
                           if supported and scene.startswith('Building') else None,
                           strict_mission_success=sum(row['strict_mission_success'] is True for row in rows),
                           termination_counts=json.dumps(Counter(row['termination'] for row in rows), sort_keys=True)))
    for item in observations:
        if item['result'] and digest(Path(item['result'])) != item['result_sha256']:
            raise ValueError(f"Original result changed: {item['result']}")
    write_csv(summary_dir / 'raem_formal_missions.csv', outcome_rows)
    write_csv(summary_dir / 'raem_formal_floor_return.csv', counts)
    report = dict(passed=True, stage='formal', batch_id=batch['batch_id'], through_repetition=through,
                  full_formal_batch=full, valid_measured_trials=target, planned_trials=160,
                  total_settled_attempts=len(observations),
                  invalid_measurements=[row for row in observations if not row['valid']],
                  original_result_sha256={row['result']: row['result_sha256'] for row in observations if row['result']},
                  hardware=json.loads(next(iter(hardware))), evaluator_dropped_frames=0,
                  reference_by_scene={scene: list(ref)[0] for scene, ref in references.items()},
                  floor_and_return=counts)
    write_json(summary_dir / 'formal_integrity.json', report)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--through-repetition', type=int,
                        choices=REPETITION_LIMITS, default=REPETITIONS)
    args = parser.parse_args()
    report = audit_formal(args.directory.resolve(), args.through_repetition)
    print(json.dumps(dict(passed=report['passed'], valid_trials=report['valid_measured_trials'])))
