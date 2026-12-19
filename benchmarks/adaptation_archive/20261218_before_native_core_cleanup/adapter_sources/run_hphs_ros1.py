#!/usr/bin/env python3
"""Run HPHS's native planner and map; no CMU simulator or local cmd owner."""
import signal
import subprocess
import time
from run_tare_ros1 import children,close


def main():
    signal.signal(signal.SIGINT,close);signal.signal(signal.SIGTERM,close)
    children.append(subprocess.Popen(['roscore','-p','11371']));time.sleep(2)
    children.append(subprocess.Popen(['python3','/integration/hphs_ros1_bridge.py']))
    children.append(subprocess.Popen(['roslaunch','/integration/hphs_benchmark.launch']))
    children.append(subprocess.Popen(['python3','/workspace/hphs_overlay/HPHS/scripts/explorer.py']))
    while True:
        # The native explorer exits on its own completion; retain transport and
        # map until the independent recorder has confirmed a stopped robot.
        if any(p.poll() is not None for p in children[:3]):close()
        if children[-1].poll() not in (None,0):close()
        time.sleep(1)


if __name__=='__main__':main()
