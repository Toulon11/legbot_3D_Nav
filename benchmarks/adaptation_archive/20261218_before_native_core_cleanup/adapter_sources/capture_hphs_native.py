#!/usr/bin/env python3
"""Read-only, wall-time-bounded snapshot of native HPHS planning inputs.

Run inside run_noetic.py while the owned trial is running. No goals, services,
parameters or planner state are changed. Unknown map cells remain unknown.
"""
import argparse
import json
import math
from pathlib import Path as FilePath
import time

import numpy as np
import rospy
from actionlib_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--seconds', type=float, default=8.)
    args = parser.parse_args()
    if not 0 < args.seconds <= 30:
        parser.error('seconds must be in (0, 30]')
    rospy.init_node('hphs_read_only_snapshot', anonymous=True)
    messages = {}
    topics = {
        '/map': OccupancyGrid,
        '/move_base/global_costmap/costmap': OccupancyGrid,
        '/move_base/NavfnROS/plan': Path,
        '/benchmark/hphs_reference_prefix': Path,
        '/way_point': PointStamped,
        '/state_estimation': Odometry,
        '/move_base/status': GoalStatusArray,
    }
    subscribers = [rospy.Subscriber(topic, typ,
        lambda m, key=topic: messages.__setitem__(key, m), queue_size=1)
        for topic, typ in topics.items()]
    deadline = time.monotonic() + args.seconds
    while time.monotonic() < deadline and not rospy.is_shutdown():
        time.sleep(.05)  # Wall time: still exits if simulation pauses.
    result = {'read_only': True, 'sim': rospy.Time.now().to_sec(),
              'received_topics': sorted(messages), 'maps': {}, 'paths': {}}
    waypoint = messages.get('/way_point')
    goal = None if waypoint is None else [waypoint.point.x, waypoint.point.y]
    result['native_waypoint'] = goal
    odom = messages.get('/state_estimation')
    if odom is not None:
        p = odom.pose.pose.position
        result['body_position'] = [p.x, p.y, p.z]
        if goal is not None:
            result['goal_distance_xy_m'] = math.hypot(p.x-goal[0], p.y-goal[1])
    for topic, message in list(messages.items()):
        if isinstance(message, Path):
            result['paths'][topic] = [[p.pose.position.x, p.pose.position.y,
                p.pose.position.z] for p in message.poses]
        if not isinstance(message, OccupancyGrid):
            continue
        info = message.info
        data = np.asarray(message.data, dtype=np.int16).reshape(info.height, info.width)
        item = dict(resolution=info.resolution, width=info.width, height=info.height,
                    origin=[info.origin.position.x, info.origin.position.y],
                    occupied_cells=int((data == 100).sum()),
                    unknown_cells=int((data < 0).sum()))
        if goal is not None:
            ix, iy = [math.floor((goal[i]-item['origin'][i])/info.resolution) for i in (0, 1)]
            item['goal_cell'] = [ix, iy]
            item['goal_value'] = int(data[iy, ix]) if 0 <= ix < info.width and 0 <= iy < info.height else None
            yy, xx = np.where(data == 100)
            if len(xx):
                dx = np.maximum(np.abs(item['origin'][0]+(xx+.5)*info.resolution-goal[0])-info.resolution/2, 0.)
                dy = np.maximum(np.abs(item['origin'][1]+(yy+.5)*info.resolution-goal[1])-info.resolution/2, 0.)
                item['goal_nearest_occupied_cell_box_xy_m'] = float(np.hypot(dx, dy).min())
        result['maps'][topic] = item
    status = messages.get('/move_base/status')
    if status is not None:
        result['native_action_status'] = [dict(status=s.status, text=s.text) for s in status.status_list]
    result['parameters'] = {key: rospy.get_param(key, {}) for key in ('/move_base', '/octomap_server')}
    output = FilePath(args.output)
    output.write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    print(json.dumps({k: v for k, v in result.items() if k != 'parameters'}, allow_nan=False))
    for subscriber in subscribers:
        subscriber.unregister()


if __name__ == '__main__':
    main()
