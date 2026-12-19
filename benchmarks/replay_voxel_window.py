#!/usr/bin/env python3
"""Replay a real recorded phase window through the public evaluator only.

This validates recorder throughput/boundary handling, not exploration quality.
It never publishes navigation data, and cannot turn a partial window into a
valid full-building result. A serial map provides an exact ray-update oracle.
"""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import time
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from _legbot_voxel_eval import VoxelMap
from legbot_exploration.voxel_metrics import VoxelEvaluation


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--bag',required=True);p.add_argument('--protocol',required=True)
    p.add_argument('--reference',required=True);p.add_argument('--output',required=True)
    p.add_argument('--start',type=float,default=1123.);p.add_argument('--end',type=float,default=1138.)
    p.add_argument('--boundary',type=float,default=1126.646)
    args=p.parse_args();protocol=json.loads(Path(args.protocol).read_text())
    config=protocol['voxel_evaluation']
    def mapping():
        return VoxelMap(config['resolution'],config['surface_sample_resolution'],config['hit_log_odds'],
            config['miss_log_odds'],config['min_log_odds'],config['max_log_odds'],config['occupied_log_odds'])
    serial,phase_oracle=mapping(),mapping()
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag,storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    topics={}
    for sensor in protocol['sensors']+protocol.get('free_ray_sources',[]):
        free=sensor in protocol.get('free_ray_sources',[])
        topics[sensor['cloud_topic']]=(sensor['name'],PointCloud2,free)
        topics[sensor['pose_topic']]=(sensor['name'],Odometry,free)
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    pending=defaultdict(dict);frames=[]
    while reader.has_next():
        topic,data,_=reader.read_next()
        name,kind,free=topics[topic];m=deserialize_message(data,kind)
        when=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if when<args.start:continue
        if when>args.end+1:break
        if when>args.end:continue
        slot=pending[(name,when,free)]
        slot['cloud' if kind==PointCloud2 else 'pose']=m
        if len(slot)==2:
            cloud,pose=slot['cloud'],slot['pose'].pose.pose.position
            values=point_cloud2.read_points(cloud,field_names=('x','y','z'),skip_nans=False)
            xyz=np.column_stack([values[k] for k in ('x','y','z')]).astype(float)
            frames.append((when,name,xyz,np.array([pose.x,pose.y,pose.z]),free))
            del pending[(name,when,free)]
    frames.sort(key=lambda frame:(frame[0],frame[4]))
    if not frames:raise ValueError('no paired real frames in requested window')
    evaluator=VoxelEvaluation(protocol,args.reference);evaluator.start(args.start)
    start=time.monotonic();marked=False
    for when,name,xyz,origin,free in frames:
        target=start+(when-frames[0][0])
        if time.monotonic()<target:time.sleep(target-time.monotonic())
        if not marked and when>args.boundary:
            evaluator.mark_exploration_end(args.boundary);marked=True
        evaluator.observe(name,when,xyz,origin,free)
        serial.observe(xyz,origin,when,name,protocol['sensor_min_range'],protocol['sensor_max_range'],free)
        if when<=args.boundary:
            phase_oracle.observe(xyz,origin,when,name,protocol['sensor_min_range'],protocol['sensor_max_range'],free)
        evaluator.sample(when)
    evaluator.finish(frames[-1][0]);result=evaluator.summary()
    oracle_phase_hits=sum(tuple(k) in evaluator.reference_set for k in phase_oracle.occupied())
    report=dict(scope='recorded_sensor_window_only_not_full_exploration',bag=args.bag,
        window=[args.start,args.end],boundary=args.boundary,paired_frames=len(frames),
        unmatched_messages=len(pending),evaluator_dropped=result['evaluator_dropped_frames'],
        serial_map_exact_match=bool(np.array_equal(evaluator.map.occupied(),serial.occupied())),
        phase_reference_hits_exact_match=bool(result['exploration_phase']['reference_matched_voxels']==oracle_phase_hits),
        evaluator=result)
    Path(args.output).write_text(json.dumps(report,indent=2))
    assert report['serial_map_exact_match'] and report['phase_reference_hits_exact_match']
    assert result['measurement_valid'] and result['evaluator_dropped_frames']==0
    print(json.dumps({k:v for k,v in report.items() if k!='evaluator'},indent=2))


if __name__=='__main__':main()
