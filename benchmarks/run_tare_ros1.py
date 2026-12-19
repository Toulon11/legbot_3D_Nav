#!/usr/bin/env python3
"""Supervise only TARE and official perception, never its native simulator."""
import signal
import subprocess
import time
import roslib.packages
import sys
import json

children=[]
def close(*_):
    for child in reversed(children):
        if child.poll() is None:child.send_signal(signal.SIGINT)
    for child in children:
        try:child.wait(timeout=8)
        except subprocess.TimeoutExpired:child.terminate()
    raise SystemExit()

def main():
    # ROS_PACKAGE_PATH finds launch files, but does not expose catkin binaries.
    # Refuse a partial launch: roslaunch can otherwise keep TARE alive while
    # reporting that both required terrain executables cannot be located.
    for package,executable in [('tare_planner','tare_planner_node'),
            ('terrain_analysis','terrainAnalysis'),('terrain_analysis_ext','terrainAnalysisExt')]:
        if not roslib.packages.find_node(package,executable):
            raise RuntimeError('Missing native executable in sourced catkin environment: '+package+'/'+executable)
    with open(sys.argv[1]) as stream:
        protocol=json.load(stream)
    overrides=protocol.get('native_parameter_overrides',{})
    allowed={'kMinAddPointNumSmall':'gain_points_small','kMinAddPointNumBig':'gain_points_big',
             'kMinAddFrontierPointNum':'gain_frontier_points'}
    if set(overrides)-set(allowed):raise ValueError('Unreviewed native parameter override')
    if any(type(v)is not int or v<1 for v in overrides.values()):raise ValueError('Invalid native gain setting')
    args=[allowed[k]+':='+str(v) for k,v in overrides.items()]
    if 'baseline_map_resolution_m' in protocol:
        if protocol['baseline_map_resolution_m']!=0.2:raise ValueError('Unreviewed map resolution')
        args.append('map_resolution:=0.2')
    signal.signal(signal.SIGINT,close);signal.signal(signal.SIGTERM,close)
    children.append(subprocess.Popen(['roscore','-p','11371']));time.sleep(2)
    children.append(subprocess.Popen(['python3','/integration/tare_ros1_bridge.py']+sys.argv[1:]))
    children.append(subprocess.Popen(['roslaunch','/integration/tare_benchmark.launch']+args))
    while True:
        if any(p.poll() is not None for p in children):close()
        time.sleep(1)

if __name__=='__main__':main()
