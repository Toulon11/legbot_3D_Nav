"""Exercise actual launch subprocess completion, cancellation, and timeout."""
import json
from pathlib import Path
import sys
import time

from launch import LaunchDescription,LaunchService
from launch.actions import EmitEvent,TimerAction
from launch.events import Shutdown
from legbot_exploration.reference_preparation import process_actions


def run(actions):
    service=LaunchService();service.include_launch_description(LaunchDescription(actions))
    return service.run()


def test_navigation_waits_for_manifest_and_deadline_is_cancelled(tmp_path):
    ground=tmp_path/'ground.npz';voxel=tmp_path/'voxel.npz'
    ground.touch();voxel.touch();manifest=tmp_path/'ready.json';ready=[]
    result=dict(ground=str(ground),voxel=str(voxel))
    code='import sys,time;from pathlib import Path;time.sleep(.1);Path(sys.argv[1]).write_text(sys.argv[2])'
    actions=process_actions([sys.executable,'-c',code,str(manifest),json.dumps(result)],
        manifest,10.,lambda refs:ready.append(refs) or [])
    before=time.monotonic();assert run(actions)==0
    assert ready==[result] and time.monotonic()-before<4.
    assert not manifest.exists()


def test_cancel_during_preparation_never_launches_navigation(tmp_path):
    marker=tmp_path/'started';manifest=tmp_path/'ready.json';ready=[]
    code='import sys,time;from pathlib import Path;Path(sys.argv[1]).touch();time.sleep(20)'
    actions=process_actions([sys.executable,'-c',code,str(marker)],manifest,10.,lambda refs:ready.append(refs) or [])
    before=time.monotonic()
    run([*actions,TimerAction(period=.4,actions=[EmitEvent(event=Shutdown(reason='test cancellation'))])])
    assert marker.exists() and not ready and time.monotonic()-before<4.


def test_preparation_timeout_stops_without_navigation(tmp_path):
    ready=[]
    actions=process_actions([sys.executable,'-c','import time;time.sleep(20)'],
        tmp_path/'ready.json',.3,lambda refs:ready.append(refs) or [])
    before=time.monotonic();assert run(actions)!=0
    assert not ready and time.monotonic()-before<4.


def test_failed_builder_does_not_start_navigation(tmp_path):
    ready=[]
    actions=process_actions([sys.executable,'-c','raise SystemExit(7)'],
        tmp_path/'ready.json',5.,lambda refs:ready.append(refs) or [])
    assert run(actions)!=0 and not ready
