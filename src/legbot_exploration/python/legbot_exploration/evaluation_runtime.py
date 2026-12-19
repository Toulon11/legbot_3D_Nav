"""Select the optional 3D evaluation runtime independently of ros2's shebang.

Do not resolve the Python executable symlink: invoking /usr/bin/python3 instead
of the venv/bin/python path loses the virtual environment's site-packages.
Navigation nodes keep their existing interpreters and dependencies.
"""
import importlib.util
import os
from pathlib import Path
import sys


def evaluation_python():
    for directory in Path(__file__).resolve().parents:
        candidate=directory/'.venv-jazzy/bin/python'
        if candidate.is_file() and os.access(candidate,os.X_OK):
            return str(candidate)
    if importlib.util.find_spec('open3d') is not None:
        return sys.executable
    raise RuntimeError(
        '3D evaluation requires Open3D. Restore the workspace .venv-jazzy '
        'with src/legbot_exploration/requirements-evaluation.txt installed, '
        'or use a Python environment containing Open3D. Navigation was not started.')
