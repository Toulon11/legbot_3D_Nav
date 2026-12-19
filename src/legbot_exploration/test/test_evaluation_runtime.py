"""System ros2 must still use the project venv for both Open3D subprocesses."""
from pathlib import Path
import subprocess
from unittest.mock import patch
import pytest
from legbot_exploration import evaluation_runtime


def test_keep_venv_executable_symlink_instead_of_system_target(tmp_path):
    workspace=tmp_path/'work space';module=workspace/'install/pkg/lib/python3.12/site-packages/legbot_exploration/evaluation_runtime.py'
    module.parent.mkdir(parents=True);module.write_text('')
    python=workspace/'.venv-jazzy/bin/python';python.parent.mkdir(parents=True)
    python.symlink_to('/usr/bin/python3')
    with patch.object(evaluation_runtime,'__file__',str(module)):
        assert evaluation_runtime.evaluation_python()==str(python)
    assert python.resolve()!=python


def test_missing_runtime_reports_before_starting_simulation(tmp_path):
    with patch.object(evaluation_runtime,'__file__',str(tmp_path/'pkg/runtime.py')),\
         patch.object(evaluation_runtime.importlib.util,'find_spec',return_value=None):
        with pytest.raises(RuntimeError,match='Navigation was not started'):
            evaluation_runtime.evaluation_python()


def test_current_environment_is_supported_outside_workspace(tmp_path):
    with patch.object(evaluation_runtime,'__file__',str(tmp_path/'pkg/runtime.py')),\
         patch.object(evaluation_runtime.importlib.util,'find_spec',return_value=object()),\
         patch.object(evaluation_runtime.sys,'executable','/deployment/env/bin/python'):
        assert evaluation_runtime.evaluation_python()=='/deployment/env/bin/python'


def test_system_interpreter_selects_runtime_that_imports_open3d():
    # Regression trigger: /opt/ros/jazzy/bin/ros2 uses /usr/bin/python3 even
    # after tools/env.sh prepends the project virtual environment to PATH.
    script='from legbot_exploration.evaluation_runtime import evaluation_python;print(evaluation_python())'
    selected=subprocess.check_output(['/usr/bin/python3','-c',script],text=True).strip()
    assert selected.endswith('/.venv-jazzy/bin/python')
    output=subprocess.check_output([selected,'-c','import open3d, rclpy; print(open3d.__version__)'],text=True)
    assert output.strip()
