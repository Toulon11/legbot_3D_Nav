"""Visible, cancellable launch preparation before navigation is allowed to start."""
import json
import math
import os
from pathlib import Path
import tempfile

from launch.actions import ExecuteProcess,LogInfo,OpaqueFunction,RegisterEventHandler,TimerAction
from launch.event_handlers import OnProcessExit
from .evaluation_runtime import evaluation_python


def prepare_actions(*,protocol_file,world,models,cache,timeout,on_ready):
    fd,name=tempfile.mkstemp(prefix='legbot_reference_',suffix='.json');os.close(fd)
    manifest=Path(name)
    command=[evaluation_python(),'-u','-m','legbot_exploration.voxel_reference',
        str(protocol_file),str(world),str(models),str(cache),'--manifest',str(manifest)]
    return process_actions(command,manifest,timeout,on_ready)


def process_actions(command,manifest,timeout,on_ready):
    if not math.isfinite(timeout) or timeout<=0:raise ValueError('reference preparation timeout must be positive')
    manifest=Path(manifest);finished=False
    process=ExecuteProcess(cmd=command,name='public_reference',output='screen',
        sigterm_timeout='2',sigkill_timeout='2')

    def expired(context):
        if not finished and not context.is_shutdown:
            raise RuntimeError('Public reference preparation timed out; navigation was not started. See reference progress above.')
        return []

    timer=TimerAction(period=float(timeout),actions=[OpaqueFunction(function=expired)])

    def exited(event,context):
        nonlocal finished
        finished=True;timer.cancel()
        try:
            if context.is_shutdown:return [] # A cancel must never start navigation.
            if event.returncode:
                raise RuntimeError(f'Public reference preparation failed (exit {event.returncode}); navigation was not started. See output above.')
            try:
                references=json.loads(manifest.read_text())
                if any(not Path(references[key]).is_file() for key in ('voxel','ground')):
                    raise ValueError('missing reference files')
            except (OSError,ValueError,KeyError,TypeError) as error:
                raise RuntimeError('Public reference preparation returned no valid result; navigation was not started') from error
            return [LogInfo(msg='Public reference ready; starting simulation and navigation.'),*on_ready(references)]
        finally:manifest.unlink(missing_ok=True)

    return [LogInfo(msg='Preparing fixed public evaluation reference before simulation. '
            'First build may take a few minutes; progress follows. Ctrl+C cancels preparation.'),
        RegisterEventHandler(OnProcessExit(target_action=process,on_exit=exited)),timer,process]
