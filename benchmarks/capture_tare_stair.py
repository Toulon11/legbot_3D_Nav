#!/usr/bin/env python3
"""Wall-time-bounded, read-only TARE stair diagnostic in the Noetic runtime."""
import argparse
import json
from pathlib import Path as FilePath
import time
import numpy as np
import rospy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2
from sensor_msgs.point_cloud2 import read_points


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--output',required=True)
    parser.add_argument('--seconds',type=float,default=25.)
    args=parser.parse_args()
    if not 0<args.seconds<=45:parser.error('seconds must be in (0,45]')
    rospy.init_node('tare_stair_read_only_capture',anonymous=True)
    messages={};counts={};history=[]
    def receive(topic,msg):
        messages[topic]=msg;counts[topic]=counts.get(topic,0)+1
        if isinstance(msg,PointStamped):
            history.append(dict(stamp=msg.header.stamp.to_sec(),point=[msg.point.x,msg.point.y,msg.point.z]))
    topics={name:PointCloud2 for name in ('/benchmark/terrain_scan','/terrain_map','/terrain_map_ext')}
    topics.update({'/way_point':PointStamped,'/state_estimation':Odometry})
    topics.update({name:Path for name in ('/sensor_coverage_planner/local_path',
        '/sensor_coverage_planner/exploration_path','/sensor_coverage_planner/global_path')})
    subs=[rospy.Subscriber(name,typ,lambda m,k=name:receive(k,m),queue_size=1)
          for name,typ in topics.items()]
    deadline=time.monotonic()+args.seconds
    while time.monotonic()<deadline and not rospy.is_shutdown():time.sleep(.05)
    report=dict(read_only=True,sim=rospy.Time.now().to_sec(),counts=counts,
                waypoint_history=history,clouds={},paths={})
    arrays={}
    for name,m in list(messages.items()):
        if isinstance(m,PointCloud2):
            fields=('x','y','z','intensity')
            a=np.asarray(list(read_points(m,field_names=fields,skip_nans=True)),dtype=np.float32).reshape(-1,4)
            arrays[name.replace('/','_')]=a
            # Original offending native waypoint; fixed diagnostic region.
            roi=a[(abs(a[:,0]+6.4500736)<.3)&(abs(a[:,1]-4.4409002)<.3)]
            report['clouds'][name]=dict(stamp=m.header.stamp.to_sec(),frame=m.header.frame_id,
                points=len(a),stair_roi_xy=[-6.4500736,4.4409002],roi_halfwidth=.3,
                roi_points=roi.tolist())
        elif isinstance(m,Path):
            report['paths'][name]=[[p.pose.position.x,p.pose.position.y,p.pose.position.z] for p in m.poses]
        elif isinstance(m,Odometry):
            p=m.pose.pose.position;report['body_position']=[p.x,p.y,p.z]
    report['parameters']={name:rospy.get_param(name,{}) for name in
        ('/sensor_coverage_planner/tare_planner_node','/terrainAnalysis','/terrainAnalysisExt')}
    path=FilePath(args.output)
    np.savez_compressed(str(path.with_suffix('.npz')),**arrays)
    path.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps(dict(sim=report['sim'],counts=counts,
        body_position=report.get('body_position'),roi_counts={k:len(v['roi_points'])for k,v in report['clouds'].items()})))
    for sub in subs:sub.unregister()


if __name__=='__main__':main()
