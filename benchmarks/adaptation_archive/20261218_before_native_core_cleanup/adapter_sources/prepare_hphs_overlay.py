#!/usr/bin/env python3
"""HPHS sensor/transport overlay without editing the locked original source."""
import difflib
import hashlib
import json
from pathlib import Path
import shutil
import subprocess


def main():
    base=Path(__file__).resolve().parent;up=base/'upstream/HPHS'
    lock=next(s for s in json.loads((base/'upstream_lock.json').read_text())['sources'] if s['method']=='HPHS')
    if subprocess.check_output(['git','-C',str(up),'rev-parse','HEAD'],text=True).strip()!=lock['commit']:
        raise RuntimeError('HPHS commit differs from lock')
    if subprocess.check_output(['git','-C',str(up),'status','--porcelain'],text=True).strip():
        raise RuntimeError('HPHS original source changed')
    target=base/'runtime/workspace/hphs_overlay/HPHS'
    if target.exists():shutil.rmtree(target)
    shutil.copytree(up,target,ignore=shutil.ignore_patterns('.git','world','figure','__pycache__'))
    p=target/'scripts/explorer.py';before=p.read_text();s=before
    s=s.replace('from std_msgs.msg import Float32','from std_msgs.msg import Float32, Bool')
    s=s.replace('self.range_min = 0.2','self.range_min = 0.7').replace('self.range_max = 10','self.range_max = 4.0')
    s=s.replace('        self.runtime_pub = rospy.Publisher',
        '        self.finished_pub = rospy.Publisher("/benchmark/hphs_finished", Bool, queue_size=1, latch=True)\n'
        '        self.reference_prefix_pub = rospy.Publisher("/benchmark/hphs_reference_prefix", Path, queue_size=1)\n'
        '        self.waypoint_only_pub = rospy.Publisher("/benchmark/hphs_waypoint_only", PointStamped, queue_size=1)\n'
        '        self.runtime_pub = rospy.Publisher')
    s=s.replace('        self.waypoint_pub.publish(waypoint)',
        '''        # Preserve the ORIGINAL Navfn geometry to the SAME native
        # waypoint. No new goal, shortcut, scoring or global planner is added.
        prefix=Path();prefix.header=waypoint.header
        prefix.poses=list(path_poses[:16] if len(path_poses)>15 else path_poses)
        if prefix.poses:
            from geometry_msgs.msg import PoseStamped
            endpoint=PoseStamped();endpoint.header=prefix.header
            endpoint.pose.position.x=waypoint.point.x;endpoint.pose.position.y=waypoint.point.y
            endpoint.pose.position.z=waypoint.point.z;endpoint.pose.orientation.w=1.
            if distance([prefix.poses[-1].pose.position.x,prefix.poses[-1].pose.position.y],
                        [waypoint.point.x,waypoint.point.y])>1e-6:
                prefix.poses.append(endpoint)
            self.reference_prefix_pub.publish(prefix)
        else:
            # Preserve the upstream fallback without fabricating a successful
            # global route: native HPHS still sends local_goal on empty Navfn.
            self.waypoint_only_pub.publish(waypoint)
        self.waypoint_pub.publish(waypoint)''')
    start=s.index('    def cloud_callback(');end=s.index('    def odom_callback(',start)
    s=s[:start]+'''    def cloud_callback(self, cloud_msgs):
        # Measured rays only, in the leveled sensor frame. Missing angular
        # bins remain NaN. Negative intensity tags finite far-return prefixes;
        # these can establish free range, never an occupied endpoint.
        cloud_dict = defaultdict(lambda: float('inf'))
        measured_free = {}
        for x,y,z,tag in pc2.read_points(cloud_msgs,field_names=("x","y","z","intensity"),skip_nans=True):
            if abs(z)>.2:continue
            radius=np.hypot(x,y)
            angle=round(np.degrees(np.arctan2(y,x)))
            if tag<0:
                if radius>=self.range_max:
                    # The physical range is spherical; projecting a tilted
                    # measured ray must not invent an extra horizontal tail.
                    prefix=radius*self.range_max/np.sqrt(x*x+y*y+z*z)
                    measured_free[angle]=max(measured_free.get(angle,0.),prefix)
            elif self.range_min<=radius<=self.range_max:
                cloud_dict[angle]=min(cloud_dict[angle],radius)
        self.laser_data=[cloud_dict[a] if np.isfinite(cloud_dict[a]) else
            measured_free[a] if a in measured_free else float('nan') for a in range(-180,181)]
        self.measured_free=[a in measured_free and not np.isfinite(cloud_dict[a]) for a in range(-180,181)]

'''+s[end:]
    s=s.replace('            if  self.laser_data[i] == self.range_max:',
        '''            if not np.isfinite(self.laser_data[i]):
                count=0
                continue
            if self.measured_free[i]:''')
    s=s.replace('                radius = 10','                radius = min(self.laser_data[i-count:i])')
    # Physical platform admission, not a new score or replacement planner.
    # Original isObstacle checks only 0.1m although the common robot footprint
    # is 0.4m (+ native costmap padding). Also recheck retained/image frontiers.
    start=s.index('    def isObstacle(');end=s.index('    def addGapFrontiers(',start)
    s=s[:start]+'''    def isObstacle(self, frontier):
        radius=float(rospy.get_param("/move_base/global_costmap/robot_radius"))
        padding=float(rospy.get_param("/move_base/global_costmap/footprint_padding",.01))
        if not np.isfinite(radius+padding) or radius<.4 or padding<0:
            raise ValueError("invalid common physical footprint")
        reach=radius+padding
        x,y=frontier
        res=self.map_resolution
        x0=int(np.floor((x-reach-self.map_origin_x)/res))
        x1=int(np.floor((x+reach-self.map_origin_x)/res))
        y0=int(np.floor((y-reach-self.map_origin_y)/res))
        y1=int(np.floor((y+reach-self.map_origin_y)/res))
        if x0<0 or y0<0 or x1>=self.map_width or y1>=self.map_height:
            return True
        for j in range(y0,y1+1):
            for i in range(x0,x1+1):
                if self.map_data[j*self.map_width+i]<10:continue
                dx=max(abs(self.map_origin_x+(i+.5)*res-x)-res/2,0.)
                dy=max(abs(self.map_origin_y+(j+.5)*res-y)-res/2,0.)
                if dx*dx+dy*dy<=reach*reach:return True
        return False

'''+s[end:]
    anchor='                if remove_bool:\n                    del self.total_frontiers[i]'
    if s.count(anchor)!=1:raise RuntimeError('HPHS retained frontier context drift')
    s=s.replace(anchor,'''                if self.isObstacle(self.total_frontiers[i]):
                    remove_bool=True
'''+anchor)
    s=s.replace('                self.end_exploration = True',
        '                self.end_exploration = True\n                self.finished_pub.publish(Bool(data=True))\n                rospy.sleep(.2)')
    if s==before:raise RuntimeError('Missing HPHS patch contexts')
    p.write_text(s)
    diff=''.join(difflib.unified_diff(before.splitlines(True),s.splitlines(True),fromfile='a/scripts/explorer.py',tofile='b/scripts/explorer.py'))
    (base/'hphs_interface.patch').write_text(diff)
    (target.parent/'manifest.json').write_text(json.dumps(dict(upstream_commit=lock['commit'],
        patch_sha256=hashlib.sha256(diff.encode()).hexdigest(),stage='interface_validation',
        scope='measured_lidar_native_Navfn_and_common_footprint_admission',
        pending=['closed_loop_sensor_map_execution_validation','multi_floor_height_projection_audit'],
        files={'scripts/explorer.py':hashlib.sha256(p.read_bytes()).hexdigest()}),indent=2)+'\n')


if __name__=='__main__':main()
