#!/usr/bin/env python3
"""Supervise official ROS 1 nodes inside the project-local runtime."""
import os
from pathlib import Path
import signal
import subprocess
import time
import sys
import json

children = []


def close(*_):
    for child in reversed(children):
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
    for child in children:
        try:
            child.wait(timeout=8)
        except subprocess.TimeoutExpired:
            child.terminate()
    raise SystemExit()


signal.signal(signal.SIGINT, close)
signal.signal(signal.SIGTERM, close)
children.append(subprocess.Popen(['roscore', '-p', '11371']))
time.sleep(2)
children.append(subprocess.Popen(['python3', '/integration/fael_ros1_bridge.py']+sys.argv[1:]))
protocol=json.load(open(sys.argv[1]));args=[]
if 'baseline_map_resolution_m' in protocol:
    if protocol['baseline_map_resolution_m']!=0.2:raise ValueError('Unreviewed map resolution')
    args=['map_resolution:=0.2','terrain_resolution:=0.2']
children.append(subprocess.Popen(['roslaunch', '/integration/fael_building.launch']+args))
while True:
    if any(p.poll() is not None for p in children):
        print('ROS 1 component exited; terminating integration trial', flush=True)
        close()
    time.sleep(1)
