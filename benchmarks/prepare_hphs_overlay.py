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
    s=s.replace('                self.end_exploration = True',
        '                self.end_exploration = True\n                self.finished_pub.publish(Bool(data=True))\n                rospy.sleep(.2)')
    if s==before:raise RuntimeError('Missing HPHS patch contexts')
    p.write_text(s)
    diff=''.join(difflib.unified_diff(before.splitlines(True),s.splitlines(True),fromfile='a/scripts/explorer.py',tofile='b/scripts/explorer.py'))
    (base/'hphs_interface.patch').write_text(diff)
    (target.parent/'manifest.json').write_text(json.dumps(dict(upstream_commit=lock['commit'],
        patch_sha256=hashlib.sha256(diff.encode()).hexdigest(),stage='interface_validation',
        scope='native_core_v1_range_defaults_and_output_transport_only',
        pending=['closed_loop_sensor_map_execution_validation','multi_floor_height_projection_audit'],
        files={'scripts/explorer.py':hashlib.sha256(p.read_bytes()).hexdigest()}),indent=2)+'\n')


if __name__=='__main__':main()
