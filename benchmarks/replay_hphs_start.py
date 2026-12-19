#!/usr/bin/env python3
"""Read-only replay of captured input through locked original HPHS methods."""
import importlib.util
import json
from pathlib import Path
import sys
from collections import deque
import numpy as np
from sensor_msgs.point_cloud2 import create_cloud
from sensor_msgs.msg import PointField
from std_msgs.msg import Header

snapshot=Path(sys.argv[1]);data=json.loads(snapshot.read_text())
sys.path.insert(0,'/upstream/HPHS/scripts')
spec=importlib.util.spec_from_file_location('locked_hphs','/upstream/HPHS/scripts/explorer.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
e=module.Explorer.__new__(module.Explorer)
m=data['map'];e.map_data=m['data'];e.map_resolution=m['resolution']
e.map_width=m['width'];e.map_height=m['height'];e.map_origin_x,e.map_origin_y=m['origin']
e.odom_x,e.odom_y=data['body_position'][:2]
e.range_min=.7;e.range_max=4.;e.angle_min=-np.pi;e.angle_increment=np.pi/180
e.r_gap=1.2;e.theta_inf=15
e.gap_frontier_vicinity=.3;e.inf_frontier_vicinity=2.;e.img_frontier_vicinity=.5;e.total_frontier_vicinity=1.5
for name in ('total_frontiers','gap_frontiers','inf_frontiers','img_frontiers'):setattr(e,name,deque())
yaw=data['leveled_sensor_yaw'];origin=np.asarray(data['sensor_pose'][:2])
rotation=np.array([[np.cos(yaw),-np.sin(yaw)],[np.sin(yaw),np.cos(yaw)]])
e.transform=lambda source,target,point:(rotation@point+origin).tolist()
xyz=np.load(snapshot.with_suffix('.npz'))['projected'];points=np.column_stack((xyz,np.zeros(len(xyz))))
fields=[PointField(name=k,offset=i*4,datatype=7,count=1)for i,k in enumerate(('x','y','z','intensity'))]
e.cloud_callback(create_cloud(Header(frame_id='sensor'),fields,points))
result=dict(scope='locked_original_methods_read_only_replay',physical_input=data['input'])
for name in ('addGapFrontiers','addInfFrontiers'):
    try:getattr(e,name)();result[name]=len(e.total_frontiers)
    except Exception as error:result[name]=dict(error=type(error).__name__,detail=str(error))
for distance in (4,50):
    try:
        candidates=e.getImagFrontiers([e.odom_x,e.odom_y],distance)
        result['image_frontiers_'+str(distance)]=len(candidates)
    except Exception as error:result['image_frontiers_'+str(distance)]=dict(error=type(error).__name__,detail=str(error))
result['map_counts']=dict(known=sum(v>=0 for v in e.map_data),free=sum(v==0 for v in e.map_data),occupied=sum(v==100 for v in e.map_data))
e.local_goal=[0,0]
e.addImagFrontiers(4)
result['image_candidates_before_native_check']=[dict(x=float(p[0]),y=float(p[1]),
    distance_to_body=float(np.linalg.norm(np.asarray(p)-[e.odom_x,e.odom_y])))for p in e.total_frontiers]
e.checkFrontiers()
result['remaining_after_native_check']=len(e.total_frontiers)
result['fallback_new_image_candidates']=e.addImagFrontiers(50)
for name in ('total_frontiers','gap_frontiers','inf_frontiers','img_frontiers'):setattr(e,name,deque())
result['native_generation_check_fallback_rounds']=[]
for iteration in range(5):
    e.addGapFrontiers();e.addInfFrontiers();e.addImagFrontiers(4)
    before=[float(np.linalg.norm(np.asarray(p)-[e.odom_x,e.odom_y]))for p in e.total_frontiers]
    e.checkFrontiers();remaining=len(e.total_frontiers)
    new=e.addImagFrontiers(50) if remaining==0 else None
    result['native_generation_check_fallback_rounds'].append(dict(iteration=iteration,
        candidate_distances=before,remaining_after_check=remaining,fallback_new=new))
    if remaining or new==0:break
output=snapshot.with_name('hphs_original_replay.json');output.write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result))
