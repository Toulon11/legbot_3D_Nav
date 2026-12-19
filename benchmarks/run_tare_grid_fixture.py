#!/usr/bin/env python3
"""Reuse the exact native catkin build flags for the free-evidence fixture."""
from pathlib import Path
import shlex
import subprocess
import sys

build=Path('/workspace/tare_calibrated/build/tare_planner/CMakeFiles/tare_planner_node.dir')
flags=next(s.split(' = ',1)[1] for s in (build/'flags.make').read_text().splitlines() if s.startswith('CXX_INCLUDES = '))
subprocess.run(['g++','-std=c++17','-O2','-UNDEBUG',*shlex.split(flags),'-c',
    '/integration/test_tare_free_evidence.cpp','-o','/workspace/test_tare_free.o'],check=True)
command=shlex.split((build/'link.txt').read_text())
command=[('/workspace/test_tare_free.o' if s.endswith('tare_planner_node.cpp.o') else s) for s in command]
command[command.index('-o')+1]='/workspace/test_tare_free'
subprocess.run(command,cwd='/workspace/tare_calibrated/build/tare_planner',check=True)
if '--build-only' not in sys.argv:subprocess.run(['/workspace/test_tare_free'],check=True)
