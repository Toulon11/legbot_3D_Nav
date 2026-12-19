#!/usr/bin/env python3
"""Compile the diagnostic against the real native TARE libraries."""
from pathlib import Path
import shlex
import subprocess

build=Path('/workspace/tare_calibrated/build/tare_planner/CMakeFiles/tare_planner_node.dir')
flags=next(s.split(' = ',1)[1] for s in (build/'flags.make').read_text().splitlines() if s.startswith('CXX_INCLUDES = '))
subprocess.run(['g++','-std=c++17','-O2','-UNDEBUG',*shlex.split(flags),'-c',
    '/integration/test_tare_stair_height.cpp','-o','/workspace/test_tare_stair_height.o'],check=True)
command=shlex.split((build/'link.txt').read_text())
command=[('/workspace/test_tare_stair_height.o' if s.endswith('tare_planner_node.cpp.o') else s) for s in command]
command[command.index('-o')+1]='/workspace/test_tare_stair_height'
# The fixture references a different subset of native static libraries than
# the production main. Resolve their cyclic dependencies without changing code.
command.insert(command.index('/workspace/test_tare_stair_height.o')+1,'-Wl,--start-group')
command.append('-Wl,--end-group')
subprocess.run(command,cwd='/workspace/tare_calibrated/build/tare_planner',check=True)
subprocess.run(['rosparam','load','/workspace/tare_calibrated/src/tare_planner/config/indoor.yaml',
    '/tare_stair_height_fixture'],check=True)
subprocess.run(['/workspace/test_tare_stair_height'],check=True)
