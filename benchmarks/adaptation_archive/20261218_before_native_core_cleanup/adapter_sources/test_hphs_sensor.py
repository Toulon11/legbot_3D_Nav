#!/usr/bin/env python3
"""Real ROS message fixture for projected hit/free/unknown semantics."""
import importlib.util
from pathlib import Path as FilePath
import sys
import unittest
from unittest.mock import patch
import numpy as np
from sensor_msgs.msg import PointField
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from sensor_msgs.point_cloud2 import create_cloud
from std_msgs.msg import Header

root=FilePath('/workspace/hphs_overlay/HPHS/scripts')
sys.path.insert(0,str(root))
spec=importlib.util.spec_from_file_location('native_hphs',root/'explorer.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


class SensorTests(unittest.TestCase):
    def test_common_footprint_rejects_near_wall_and_keeps_clear_goal(self):
        e=module.Explorer.__new__(module.Explorer)
        e.map_resolution=.1;e.map_origin_x=-2.;e.map_origin_y=-2.
        e.map_width=40;e.map_height=40;e.map_data=[0]*1600
        # Wall cell spans x=[0,.1], y=[0,.1]. Original 0.1m point
        # check missed a frontier .361m away; physical footprint rejects it.
        e.map_data[20*40+20]=100
        with patch.object(module.rospy,'get_param',side_effect=lambda key,*args:.4 if key.endswith('robot_radius') else .01):
            self.assertTrue(e.isObstacle([-.361,.05]))
            self.assertFalse(e.isObstacle([-.45,.05]))
            self.assertFalse(e.isObstacle([-.32,-.32])) # circle, not a square
            self.assertTrue(e.isObstacle([-1.9,0.])) # outside supported map

    def feed(self,points):
        e=module.Explorer.__new__(module.Explorer);e.range_min=.7;e.range_max=4.
        fields=[PointField(name=k,offset=i*4,datatype=7,count=1) for i,k in enumerate(('x','y','z','intensity'))]
        e.cloud_callback(create_cloud(Header(frame_id='sensor'),fields,points));return e.laser_data

    def test_no_returns_stay_unknown(self):
        self.assertTrue(np.isnan(self.feed([])).all())

    def test_measured_far_prefix_only_and_hit_priority(self):
        scan=self.feed([(4.4,0,0,-1.),(2.,0,0,0.),(0,4.4,0,-1.)])
        self.assertEqual(scan[180],2.)
        self.assertEqual(scan[270],4.)
        self.assertTrue(np.isnan(scan[90]))

    def test_height_range_and_missing_directions(self):
        scan=self.feed([(2.,0,.3,0.),(0,.5,0,0.),(-4.4,0,0,0.)])
        self.assertTrue(np.isnan(scan).all())

    def test_free_prefix_respects_spherical_range_when_projected(self):
        scan=self.feed([(4.4,0,.19,-1.)])
        self.assertAlmostEqual(scan[180],4.*4.4/np.hypot(4.4,.19),places=7)
        self.assertLess(scan[180],4.)

    def test_navfn_prefix_preserves_corner_and_native_waypoint(self):
        e=module.Explorer.__new__(module.Explorer);e.local_goal=[8.,3.]
        class Publisher:
            def publish(self,m):self.message=m
        e.waypoint_pub=Publisher();e.reference_prefix_pub=Publisher()
        m=Path();m.header.frame_id='map'
        for i in range(25):
            p=PoseStamped();p.pose.position.x=float(min(i,8))*.2
            p.pose.position.y=float(max(0,i-8))*.2;m.poses.append(p)
        with patch.object(module.rospy.Time,'now',return_value=module.rospy.Time(42)):
            e.path_callback(m)
        prefix=e.reference_prefix_pub.message;waypoint=e.waypoint_pub.message
        self.assertEqual(len(prefix.poses),16)
        self.assertEqual([(p.pose.position.x,p.pose.position.y) for p in prefix.poses],
            [(p.pose.position.x,p.pose.position.y) for p in m.poses[:16]])
        self.assertEqual([prefix.poses[-1].pose.position.x,prefix.poses[-1].pose.position.y],
            [waypoint.point.x,waypoint.point.y])
        self.assertEqual(prefix.header.stamp,waypoint.header.stamp)

    def test_short_navfn_prefix_keeps_native_goal(self):
        e=module.Explorer.__new__(module.Explorer);e.local_goal=[2.,1.]
        class Publisher:
            def publish(self,m):self.message=m
        e.waypoint_pub=Publisher();e.reference_prefix_pub=Publisher()
        m=Path();m.header.frame_id='map';p=PoseStamped();p.pose.position.x=1.;m.poses=[p]
        with patch.object(module.rospy.Time,'now',return_value=module.rospy.Time(42)):
            e.path_callback(m)
        prefix=e.reference_prefix_pub.message
        self.assertEqual(len(prefix.poses),2)
        self.assertEqual([prefix.poses[-1].pose.position.x,prefix.poses[-1].pose.position.y],e.local_goal)

    def test_empty_navfn_preserves_upstream_waypoint_without_faking_path(self):
        e=module.Explorer.__new__(module.Explorer);e.local_goal=[2.,1.]
        class Publisher:
            message=None
            def publish(self,m):self.message=m
        e.waypoint_pub=Publisher();e.reference_prefix_pub=Publisher();e.waypoint_only_pub=Publisher()
        m=Path();m.header.frame_id='map'
        with patch.object(module.rospy.Time,'now',return_value=module.rospy.Time(42)):
            e.path_callback(m)
        self.assertIsNone(e.reference_prefix_pub.message)
        target=e.waypoint_only_pub.message
        self.assertEqual([target.point.x,target.point.y],e.local_goal)
        self.assertEqual(target,e.waypoint_pub.message)


if __name__=='__main__':unittest.main(verbosity=2)
