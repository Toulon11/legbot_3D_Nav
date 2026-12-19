#!/usr/bin/env python3
"""Run or resume the 20-repeat RAEM comparison without changing planners."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'benchmarks'), str(ROOT / 'src/legbot_exploration/python')]
from audit_native_core import audit
from legbot_exploration.raem_comparison import trial_row
from run_raem_preexperiments import cleanup, code_identity, digest_files, inputs, load_result, native_resolution_audit

METHODS = ('HPHS', 'TARE', 'FAEL', 'ours')
SCENES = ('flat', 'building')
REPETITIONS = 20
CHECKPOINT_REPETITIONS = 10
REPETITION_LIMITS = (5, CHECKPOINT_REPETITIONS, REPETITIONS)
PREVIOUS = ROOT / 'log/raem_preexperiment_20261218_v3'
PREVIOUS_AUDIT = ROOT / 'output/paper/20261218/raem_preexperiments/preexperiment_integrity.json'
LIMITS = dict(native_input_admission_limit_sim_s=90, startup_wall_limit_s=600, trial_wall_limit_s=18000)


def read_json(path):
    return json.loads(path.read_text())


def write_json(path, value):
    temp = path.with_name(path.name + '.tmp')
    temp.write_text(json.dumps(value, indent=2, ensure_ascii=False) + '\n')
    temp.replace(path)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def process_stat(pid):
    try:
        fields = Path(f'/proc/{pid}/stat').read_text().rsplit(') ', 1)[1].split()
    except FileNotFoundError:
        return None
    return fields[19] if fields[0] != 'Z' else None


def alive(identity):
    return bool(identity and identity.get('start_ticks')
                and process_stat(identity['pid']) == identity['start_ticks'])


def emit(event, **fields):
    print(json.dumps(dict(event=event, **fields), ensure_ascii=False), flush=True)


def execution_assets():
    previous_audit = read_json(PREVIOUS_AUDIT)
    if not previous_audit['passed'] or previous_audit['valid_measured_trials'] != 24:
        raise RuntimeError('The corresponding preexperiment integrity audit is missing or incomplete.')
    assets = dict(previous_audit['scene_asset_sha256'])
    for method in METHODS:
        trial = PREVIOUS / f'BuildingCrossLayerTest_1_{method}/trial'
        if method != 'ours':
            for name, sha256 in read_json(trial / 'native_executables.json').items():
                assets[f'benchmarks/{name}'] = sha256
            overlay = ROOT / f'benchmarks/runtime/workspace/{method.lower()}_overlay/manifest.json'
            if digest(overlay) != digest(trial / 'overlay_manifest.json'):
                # The trial snapshot is reserialized, so compare the JSON values.
                if read_json(overlay) != read_json(trial / 'overlay_manifest.json'):
                    raise RuntimeError(f'{method} native overlay differs from the audited preexperiment.')
        common = trial / 'common_execution_snapshot/manifest.json'
        if common.is_file():
            assets.update(read_json(common)['installed_executables'])
    for name, sha256 in assets.items():
        if digest(ROOT / name) != sha256:
            raise RuntimeError(f'Installed executable or scene differs from the audited preexperiment: {name}')
    extra = set()
    for name in ('legbot_bringup', 'ego_planner', 'legbot_exploration', 'rl_quadruped_controller'):
        package = ROOT / f'install/{name}'
        extra.update(p for p in (package / 'lib').rglob('*')
                     if p.is_file() and '__pycache__' not in p.parts)
    extra.update(p for p in (ROOT / 'src/rl_quadruped_controller').rglob('*')
                 if p.is_file() and '.git' not in p.parts)
    for world in ('ExplorationFlatCentered', 'BuildingCrossLayerTest'):
        result = load_result(PREVIOUS / f'{world}_1_ours/trial')[1]
        reference = Path(result['metadata']['reference_file'])
        extra.add(reference)
        manifest = reference.with_suffix('.json')
        if manifest.is_file():
            extra.add(manifest)
        extra.add(ROOT / f'install/legbot_bringup/share/legbot_bringup/worlds/{world}.sdf')
    extra.add(ROOT / 'install/legbot_bringup/share/legbot_bringup/models/Building.dae')
    return assets | digest_files(extra)


def reporting_identity():
    names = ('run_raem_formal.py', 'audit_raem_formal.py', 'summarize_raem_comparison.py',
             'render_raem_table.py', 'plot_raem_comparison.py', 'publish_raem_formal_paper.py')
    paths = [ROOT / 'tools' / name for name in names]
    paths.append(ROOT / 'benchmarks/raem_formal_paper_section.tex')
    return digest_files(paths)


def summary_directory(out, through):
    return out / ('summary' if through == REPETITIONS else f'checkpoint_{through:02d}')


def verify_frozen(batch):
    if code_identity() != batch['source_identity']:
        raise RuntimeError('Frozen source changed. Resume only with the recorded source version.')
    if reporting_identity() != batch['orchestration_identity']:
        raise RuntimeError('Frozen runner or reporting tools changed.')
    for name, sha256 in batch['execution_assets'].items():
        if digest(ROOT / name) != sha256:
            raise RuntimeError(f'Frozen execution asset changed: {name}')
    for scene, sha256 in batch['protocol_sha256'].items():
        path = Path(batch['directory']) / 'protocols' / f'{scene}.json'
        if digest(path) != sha256:
            raise RuntimeError(f'Frozen protocol changed: {path}')


def initialize(out):
    source_identity = code_identity()
    if source_identity != read_json(PREVIOUS / 'batch.json')['source_identity']:
        raise RuntimeError('Navigation/evaluation source differs from the audited preexperiment.')
    assets = execution_assets()
    for method in METHODS[:-1]:
        audit(method)

    protocols = out / 'protocols'
    protocols.mkdir(exist_ok=True)
    batch_id = out.name
    scene_protocols = {}
    plan = []
    for scene in SCENES:
        existing = ROOT / f'benchmarks/protocols/raem_preexperiment_{scene}.json'
        protocol = read_json(existing)
        protocol.update(protocol_id=f'{batch_id}_{scene}', experiment_stage='formal',
                        repetitions=REPETITIONS, quantification_batch_id=batch_id)
        file = protocols / f'{scene}.json'
        write_json(file, protocol)
        scene_protocols[scene] = digest(file)
    for index in range(1, REPETITIONS + 1):
        for scene in SCENES:
            for method in METHODS:
                plan.append(dict(slot=f'{scene}_{index:02d}_{method}', scene=scene, trial_id=index, method=method))
    batch = dict(batch_id=batch_id, directory=str(out), stage='formal', repetitions=REPETITIONS,
                 plan=plan, protocol_sha256=scene_protocols, source_identity=source_identity,
                 orchestration_identity=reporting_identity(), execution_assets=assets,
                 status='prepared', valid_trials=0, planned_trials=len(plan), limits=LIMITS)
    write_json(out / 'batch.json', batch)
    return batch


def observation(directory, attempt, reason):
    trial = directory / 'trial'
    path, raw = load_result(trial)
    method = attempt['method']
    admitted, issues = (True, []) if method == 'ours' else inputs(trial)
    item = dict(trial_key=attempt['slot'], method=method, scene=attempt['world'],
                trial_id=attempt['trial_id'], observer_end_reason=reason,
                native_inputs_admitted=admitted, input_issues=issues,
                result=str(path) if path else None, termination=(raw or {}).get('termination'),
                settlement_state=(raw or {}).get('settlement_state'),
                native_resolution_audit=native_resolution_audit(trial, method))
    row = None
    if raw:
        raw['preexperiment_observation'] = item
        raw['metadata']['source_result_file'] = str(path)
        row = trial_row(raw)
        if row and (row['scene'] != attempt['world'] or row['method'] != method
                    or row['trial_id'] != attempt['trial_id'] or row['experiment_stage'] != 'formal'
                    or raw['metadata']['comparison_protocol'].get('quantification_batch_id') != attempt['batch_id']):
            raise RuntimeError(f'Trial identity mismatch: {path}')
    item.update(valid=bool(row and row['valid']), invalid_reasons=row['invalid_reasons'] if row else ['no_measurement'])
    if row:
        item.update(version_sha256=row['version_sha256'], condition_sha256=row['condition_sha256'])
    if path:
        item['result_sha256'] = digest(path)
    write_json(directory / 'trial_observation.json', item)
    emit('trial_settled', attempt=str(directory), **item)
    return item


def check_ports():
    for port in (11371, 11379):
        with socket.socket() as sock:
            sock.settimeout(.2)
            if sock.connect_ex(('127.0.0.1', port)) == 0:
                raise RuntimeError(f'Native ROS port {port} in use.')


def owned_descendants(trials):
    """Find live members of recorded trial groups, even after their leaders exit."""
    ownership = {}
    for trial in trials:
        manifest = trial / 'processes.json'
        if not manifest.exists():
            continue
        record = read_json(manifest)
        partition = ('GZ_PARTITION=' + record['partition']).encode()
        for process in record['processes']:
            ownership[process['pid'], partition] = int(process['start_ticks'])
    descendants = {}
    if not ownership:
        return descendants
    groups = {group for group, _ in ownership}
    for proc in Path('/proc').iterdir():
        if not proc.name.isdecimal():
            continue
        try:
            fields = (proc / 'stat').read_text().rsplit(') ', 1)[1].split()
            group, ticks = int(fields[2]), int(fields[19])
            if fields[0] == 'Z' or group not in groups:
                continue
            environment = (proc / 'environ').read_bytes().split(b'\0')
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        for partition in environment:
            if not partition.startswith(b'GZ_PARTITION='):
                continue
            leader_ticks = ownership.get((group, partition))
            if leader_ticks is not None and ticks >= leader_ticks:
                descendants[int(proc.name)] = str(ticks)
    return descendants


def signal_owned_descendants(descendants, signum):
    for pid, ticks in descendants.items():
        try:
            descriptor = os.pidfd_open(pid)
        except ProcessLookupError:
            continue
        try:
            if process_stat(pid) == ticks:
                signal.pidfd_send_signal(descriptor, signum)
                emit('signalled_owned_descendant', pid=pid, start_ticks=ticks, signal=signum.name)
        except ProcessLookupError:
            pass
        finally:
            os.close(descriptor)


def drain_trial_descendants(trials):
    """Release controller/DDS services before the next serial trial starts."""
    trials = tuple(trials)
    survivors = owned_descendants(trials)
    for signum, grace_s in ((signal.SIGTERM, 15), (signal.SIGKILL, 5)):
        if not survivors:
            return
        signal_owned_descendants(survivors, signum)
        deadline = time.monotonic() + grace_s
        while survivors and time.monotonic() < deadline:
            time.sleep(.25)
            survivors = owned_descendants(trials)
    if survivors:
        raise RuntimeError(f'Owned trial descendants still alive: {survivors}')


def start_attempt(directory, slot, batch):
    check_ports()
    protocol = read_json(Path(batch['directory']) / 'protocols' / f"{slot['scene']}.json")
    protocol['trial_id'] = slot['trial_id']
    method = slot['method']
    if method != 'ours':
        audit(method)
    directory.mkdir(parents=True, exist_ok=False)
    proto = directory / 'input_protocol.json'
    write_json(proto, protocol)
    launcher = 'start_ours_trial.py' if method == 'ours' else 'start_baseline_trial.py'
    command = [sys.executable, str(ROOT / 'benchmarks' / launcher), str(directory / 'trial'),
               '--protocol-file', str(proto)]
    if method != 'ours':
        command += ['--method', method]
    attempt = dict(slot, batch_id=batch['batch_id'], world=protocol['world'], started_unix_s=time.time())
    write_json(directory / 'attempt.json', attempt)
    with (directory / 'supervisor.log').open('w') as log:
        proc = subprocess.Popen(command, cwd=ROOT, start_new_session=True,
                                stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT)
    attempt['launcher'] = dict(pid=proc.pid, start_ticks=process_stat(proc.pid))
    write_json(directory / 'attempt.json', attempt)
    emit('trial_started', slot=slot['slot'], attempt=str(directory), launcher_pid=proc.pid)
    return attempt, proc


def observe_attempt(directory, attempt, proc, limits, stop_requested):
    trial = directory / 'trial'
    next_report = 0
    while True:
        elapsed = time.time() - attempt['started_unix_s']
        _, raw = load_result(trial)
        raw = raw or {}
        if raw.get('finalized') and raw.get('settlement_state') in ('complete', 'failed'):
            reason = 'recorder_settled'
            break
        if stop_requested():
            reason = 'supervisor_interrupted'
            break
        admitted, issues = (True, []) if attempt['method'] == 'ours' else inputs(trial)
        comparison = raw.get('comparison_metrics') or {}
        sim = comparison.get('elapsed_sim_seconds')
        if raw.get('comparison_conditions', {}).get('mismatches') or issues:
            reason = 'invalid_native_input_or_configuration'
            break
        if not admitted and sim is not None and sim >= limits['native_input_admission_limit_sim_s']:
            reason = 'native_inputs_not_admitted'
            break
        if not comparison.get('started') and elapsed >= limits['startup_wall_limit_s']:
            reason = 'startup_wall_timeout'
            break
        if elapsed >= limits['trial_wall_limit_s']:
            reason = 'trial_wall_timeout'
            break
        if not (proc.poll() is None if proc else alive(attempt.get('launcher'))):
            # A live recorder can outlast its launcher after host interruption.
            processes = trial / 'processes.json'
            if not processes.exists() or not any(alive(p) for p in read_json(processes)['processes']):
                reason = 'supervisor_exited_before_settlement'
                break
        if elapsed >= next_report:
            emit('trial_progress', slot=attempt['slot'], sim_s=sim, wall_s=round(elapsed),
                 native_admitted=admitted, path_m=comparison.get('path_length_xy_m'))
            next_report = elapsed + 30
        time.sleep(2)
    cleanup(trial)
    if proc:
        proc.wait(timeout=15)
    elif alive(attempt.get('launcher')):
        deadline = time.monotonic() + 15
        while alive(attempt.get('launcher')) and time.monotonic() < deadline:
            time.sleep(.2)
        if alive(attempt.get('launcher')):
            raise RuntimeError('Owned launcher did not exit.')
    drain_trial_descendants([trial])
    return observation(directory, attempt, reason)


def settled_attempts(out):
    return [read_json(f) for f in sorted((out / 'attempts').glob('*/*/trial_observation.json'))]


def validate_settled(rows):
    slots = {}
    conditions = {}
    versions = {}
    for row in rows:
        if not row['valid']:
            continue
        key = row['trial_key']
        if key in slots:
            raise RuntimeError(f'Multiple valid results for {key}.')
        path = Path(row['result'])
        if digest(path) != row['result_sha256']:
            raise RuntimeError(f'Settled result changed: {path}')
        slots[key] = row
        scene, method = row['scene'], row['method']
        condition = row['condition_sha256']
        version = row['version_sha256']
        if conditions.setdefault(scene, condition) != condition:
            raise RuntimeError(f'Incompatible common conditions for {scene}.')
        if versions.setdefault((scene, method), version) != version:
            raise RuntimeError(f'Mixed method versions for {scene}, {method}.')
    return slots


def run(out, batch, through):
    interrupted = False

    def request_stop(*_):
        nonlocal interrupted
        interrupted = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    write_json(out / 'runner_process.json', dict(pid=os.getpid(), start_ticks=process_stat(os.getpid())))
    existing = settled_attempts(out)
    completed = validate_settled(existing)
    drain_trial_descendants(p.parent / 'trial' for p in (out / 'attempts').glob('*/*/trial_observation.json'))
    batch.update(status='running', valid_trials=len(completed), active_repetition_limit=through)
    write_json(out / 'batch.json', batch)
    selected = [slot for slot in batch['plan'] if slot['trial_id'] <= through]
    for slot in selected:
        if interrupted:
            break
        key = slot['slot']
        if key in completed:
            continue
        verify_frozen(batch)
        parent = out / 'attempts' / key
        directories = sorted(parent.glob('attempt_*'))
        pending = [d for d in directories if (d / 'attempt.json').exists()
                   and not (d / 'trial_observation.json').exists()]
        if len(pending) > 1:
            raise RuntimeError(f'Multiple unfinished attempts for {key}.')
        # At most two new attempts per slot in one invocation. Resume always picks
        # this same unfinished slot. Valid failures are final and never retried.
        for _ in range(2 + bool(pending)):
            if interrupted:
                break
            if pending:
                directory = pending.pop()
                attempt, proc = read_json(directory / 'attempt.json'), None
                emit('resuming_attempt', slot=key, attempt=str(directory))
            else:
                directory = parent / f'attempt_{len(directories) + 1:04d}'
                directories.append(directory)
                attempt, proc = start_attempt(directory, slot, batch)
            item = observe_attempt(directory, attempt, proc, batch['limits'], lambda: interrupted)
            existing.append(item)
            completed = validate_settled(existing)
            status = 'paused' if interrupted else 'running'
            batch.update(status=status, valid_trials=len(completed), last_attempt=item)
            write_json(out / 'batch.json', batch)
            if item['valid'] or interrupted:
                break
        if key not in completed and not interrupted:
            batch.update(status='measurement_retry_required', pending_slot=key)
            write_json(out / 'batch.json', batch)
            return 1
    if interrupted:
        batch.update(status='paused', valid_trials=len(completed))
        write_json(out / 'batch.json', batch)
        return 130
    verify_frozen(batch)
    expected = {slot['slot'] for slot in selected}
    if not expected <= completed.keys():
        raise RuntimeError('Requested trial prefix is incomplete.')
    summary = summary_directory(out, through)
    records = [row['result'] for row in existing if row['trial_key'] in expected and row['result']]
    subprocess.run([sys.executable, str(ROOT / 'tools/summarize_raem_comparison.py'), *records,
                    '--output', str(summary)], cwd=ROOT, check=True)
    subprocess.run([sys.executable, str(ROOT / 'tools/audit_raem_formal.py'), str(out),
                    '--through-repetition', str(through)], cwd=ROOT, check=True)
    status = 'measured_and_audited' if through == REPETITIONS else 'checkpoint_audited'
    batch.update(status=status, valid_trials=len(completed))
    batch.pop('pending_slot', None)
    checkpoints = batch.setdefault('audited_checkpoints', {})
    checkpoint = checkpoints.setdefault(str(through), {})
    checkpoint.update(valid_trials=len(expected), summary=str(summary))
    write_json(out / 'batch.json', batch)
    if through < REPETITIONS:
        manuscript = ROOT / 'output/paper' / batch['batch_id'] / f'checkpoint_{through:02d}/manuscript'
        if not manuscript.exists():
            subprocess.run([sys.executable, str(ROOT / 'tools/publish_raem_formal_paper.py'),
                            str(out), str(manuscript), '--through-repetition', str(through)], cwd=ROOT, check=True)
        audit = read_json(manuscript / 'experiments/formal/formal_integrity.json')
        if audit != read_json(summary / 'formal_integrity.json') or not (manuscript / 'main.pdf').is_file():
            raise RuntimeError('Existing checkpoint manuscript does not match the audited checkpoint.')
        checkpoint['manuscript_pdf'] = str(manuscript / 'main.pdf')
        batch['status'] = 'checkpoint_manuscript_compiled'
        write_json(out / 'batch.json', batch)
    emit('batch_complete' if through == REPETITIONS else 'checkpoint_complete',
         valid_trials=len(expected), through_repetition=through, directory=str(summary))
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--prepare-only', action='store_true')
    parser.add_argument('--through-repetition', type=int,
                        choices=REPETITION_LIMITS)
    args = parser.parse_args()
    out = args.directory.resolve()
    out.mkdir(parents=True, exist_ok=True)
    with (out / 'runner.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        batch = read_json(out / 'batch.json') if (out / 'batch.json').exists() else initialize(out)
        verify_frozen(batch)
        if args.prepare_only:
            emit('batch_prepared', directory=str(out), planned=batch['planned_trials'], valid=batch['valid_trials'])
            return 0
        through = args.through_repetition or batch.get('active_repetition_limit', REPETITIONS)
        return run(out, batch, through)


if __name__ == '__main__':
    raise SystemExit(main())
