#!/usr/bin/env python3
"""Run HPHS's native planner and map; no CMU simulator or local cmd owner."""
import signal
import subprocess
import time
import sys
import json
from run_tare_ros1 import children,close


def main():
    protocol=json.load(open(sys.argv[1]));args=[]
    if 'baseline_map_resolution_m' in protocol:
        if protocol['baseline_map_resolution_m']!=0.2:raise ValueError('Unreviewed map resolution')
        args=['map_resolution:=0.2']
    signal.signal(signal.SIGINT,close);signal.signal(signal.SIGTERM,close)
    children.append(subprocess.Popen(['roscore','-p','11371']));time.sleep(2)
    children.append(subprocess.Popen(['python3','/integration/hphs_ros1_bridge.py']+sys.argv[1:]))
    children.append(subprocess.Popen(['roslaunch','/integration/hphs_benchmark.launch']+args))
    while True:
        # The native explorer exits on its own completion; retain transport and
        # map until the independent recorder has confirmed a stopped robot.
        if any(p.poll() is not None for p in children):close()
        time.sleep(1)


if __name__=='__main__':main()
