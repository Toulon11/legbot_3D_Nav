"""Read-only ROS sampling for the stalled floor-selection investigation."""
import json
import time
from pathlib import Path
import rclpy
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from rclpy.qos import qos_profile_sensor_data

rclpy.init()
node = rclpy.create_node('floor_stall_readonly_capture')
messages = {}
subscriptions = []
topics = ['/exploration/status', '/exploration/layers/status',
          '/exploration/planning_goal', '/exploration/planning_results',
          '/scan/execution_state', '/ego/standalone_state']
def text_message(topic, message):
    try: value = json.loads(message.data)
    except ValueError: value = message.data
    messages.setdefault(topic, []).append(value)
    messages[topic] = messages[topic][-3:]
for topic in topics:
    subscriptions.append(node.create_subscription(String, topic,
        lambda m, t=topic: text_message(t, m), 10))
odometry, commands = [], []
def odom(m):
    p = m.pose.pose.position
    odometry.append([p.x,p.y,p.z])
def command(m):
    commands.append([m.linear.x,m.linear.y,m.angular.z])
subscriptions.append(node.create_subscription(Odometry, '/Odometry_gazebo', odom, qos_profile_sensor_data))
subscriptions.append(node.create_subscription(Twist, '/cmd_vel', command, 10))
def surfaces(m):
    if 'local_surfaces' in messages:return
    names=[f.name for f in m.fields]
    rows=[]
    for row in point_cloud2.read_points(m, skip_nans=False):
        values={name:float(row[name]) for name in names}
        if abs(values.get('x',999)-4.3)<1.2 and abs(values.get('y',999)-5.1)<1.2:
            rows.append(values)
    messages['local_surfaces']={'fields':names,'rows':rows}
subscriptions.append(node.create_subscription(PointCloud2,
    '/exploration/layers/planning_surfaces', surfaces, qos_profile_sensor_data))
end = time.monotonic()+8
while time.monotonic()<end:
    rclpy.spin_once(node, timeout_sec=.1)
messages['odometry'] = {'samples':len(odometry),'first':odometry[0] if odometry else None,
                        'last':odometry[-1] if odometry else None}
messages['commands'] = {'samples':len(commands),'last':commands[-1] if commands else None,
                        'max_abs':max((abs(x) for row in commands for x in row),default=None)}
output=Path('/home/likai/legbot_3D_Nav/output/diagnostics/20261220_second_floor_stall/live_before.json')
output.write_text(json.dumps(messages,ensure_ascii=False,indent=2,allow_nan=True)+'\n')
print('Saved',output)
for key in topics+['odometry','commands']:
    value=messages.get(key)
    print(key,json.dumps(value,ensure_ascii=False)[:2200])
node.destroy_node();rclpy.shutdown()
