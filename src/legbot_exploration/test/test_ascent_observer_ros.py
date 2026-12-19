"""Real map/A*/controller: adjacent measured band remains observable at handoff."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time


def main():
    import rclpy
    from rclpy.qos import QoSProfile,DurabilityPolicy
    from nav_msgs.msg import Odometry,Path as NavPath
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import String,Bool,Header
    from scan_planner.msg import GoalRequest
    os.environ['ROS_DOMAIN_ID']=str(150+os.getpid()%70)
    root=Path(__file__).resolve().parents[1]
    binary=sys.argv[1];blocked='--expect-blocked' in sys.argv
    exhausted='--exhausted' in sys.argv
    warped='--warped' in sys.argv
    settle='--settle' in sys.argv or warped
    rejected='--reject-route' in sys.argv
    log=Path(tempfile.mkdtemp(prefix='ascent_observer_ros_'))
    env=os.environ.copy();env['ROS_LOG_DIR']=str(log/'ros')
    if rejected:
        # Preserve real mapping, stance admission and the native route call.
        # Inject only the complete-route failure that must not acquire an
        # ascent recovery owner or a partial motion task.
        (log/'sitecustomize.py').write_text('''
from legbot_exploration.online_pct import OnlinePct
native=OnlinePct.plan_navigation
def plan(self,buffer,version,start,target,options=None):
    reason,route,metadata=native(self,buffer,version,start,target,options)
    if (options or {}).get('floor') is not None:
        metadata['unknown_blockers']=[[target[0],target[1],target[2]-self.reference_height,version]]
        print('TEST complete observer route rejected',flush=True)
        return 'pct_route_disconnected',[],metadata
    return reason,route,metadata
OnlinePct.plan_navigation=plan
''')
        env['PYTHONPATH']=os.pathsep.join((str(log),str(root/'python'),env.get('PYTHONPATH','')))
    command=[binary,'--exploration-mode=combined','--ros-args']
    for name in ['exploration.yaml','multi_layer_map.yaml']:
        command+=['--params-file',str(root/'config'/name)]
    parameters={
        'use_sim_time':'false','robot_reference_height':'0.32','robot_radius':'0.1',
        'waypoint_safety_margin':'0.0','xy_resolution':'0.1','publish_period':'0.15',
        'online_layer_map:pct_reliable_observation_range':'0.0',
        'online_layer_map:pct_traversability_kernel_size':'3',
        'online_layer_map:pct_inflation_kernel_size':'1',
        'legbot_explorer:frontier_source':'pct','legbot_explorer:planner_mode':'layer',
        'legbot_explorer:pct_floor_exploration':'true',
        'legbot_explorer:observation_only':'false',
        'legbot_explorer:mission_return_home':'false',
        'legbot_explorer:observation_min_distance':'0.25',
        'legbot_explorer:no_frontier_hold':'0.1',
        'legbot_explorer:pct_distance_band_selection':'false',
    }
    for key,value in parameters.items():command+=['-p',key+':='+value]
    output=(log/'controller.log').open('w')
    child=subprocess.Popen(command,env=env,stdout=output,stderr=subprocess.STDOUT)
    rclpy.init();node=rclpy.create_node('ascent_observer_fixture')
    retained=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    requests=[];states=[];routes=[];goals=[]
    node.create_subscription(GoalRequest,'/scan/waypoint_request',requests.append,10)
    node.create_subscription(String,'/exploration/status',lambda m:states.append(json.loads(m.data)),retained)
    node.create_subscription(NavPath,'/exploration/planned_path',routes.append,retained)
    node.create_subscription(String,'/exploration/planning_goal',lambda m:goals.append(json.loads(m.data)),retained)
    cloud=node.create_publisher(PointCloud2,'/slam/global_cloud_registered',10)
    odom=node.create_publisher(Odometry,'/slam/global_odometry_base',10)
    sensor=node.create_publisher(Odometry,'/slam/odometry_lidar',10)
    ready=node.create_publisher(Bool,'/go2/demo_ready',retained)
    forwarded=node.create_publisher(GoalRequest,'/scan/goal_request',10)
    completed=node.create_publisher(PoseStamped,'/scan/goal_completed',10)
    base_position=[-2.,0.,.74] if warped else [-1.,0.,.45]
    arrived=None;initial_floor=None
    gap_x=15
    platform_edge=-5 if settle else 0
    def ground_at(x):
        # A gradual estimated floor slope isolates scheduling from an actual
        # abrupt stair/terrain rejection in the native map.
        if warped:return min(.42,max(0.,-x*.21))
        if settle:return min(.13,max(0.,(-.4-x)*.325))
        return .13 if x<=0. else 0.
    points=[(x*.1,y*.1,z) for x in range(-30,31) for y in range(-30,31)
            for z in (ground_at(x*.1),3.) if exhausted or not(x==gap_x and y==0 and z==0.)]
    points += [(x*.1,y*.1,z*.1) for x in range(-30,31) for y in range(-30,31)
               if abs(x)==30 or abs(y)==30 for z in range(31)]
    started=time.monotonic();last_cloud=0.
    try:
        while time.monotonic()-started<(15. if blocked or exhausted or rejected else 30.):
            rclpy.spin_once(node,timeout_sec=.02)
            now=time.monotonic();stamp=node.get_clock().now().to_msg()
            pose=Odometry();pose.header.frame_id='map';pose.header.stamp=stamp
            pose.pose.pose.position.x,pose.pose.pose.position.y,pose.pose.pose.position.z=base_position
            pose.pose.pose.orientation.w=1.;odom.publish(pose);ready.publish(Bool(data=True))
            lidar=Odometry();lidar.header=pose.header
            lidar.pose.pose.position.x,lidar.pose.pose.position.y=base_position[:2]
            lidar.pose.pose.position.z=base_position[2]+.39;lidar.pose.pose.orientation.w=1.;sensor.publish(lidar)
            if now-last_cloud>.2:
                last_cloud=now;cloud.publish(point_cloud2.create_cloud_xyz32(Header(frame_id='map',stamp=stamp),points))
            if requests and routes:
                if not settle:break
                if arrived is None:
                    initial_floor=states[-1]['pct_floor']['number']
                    p=requests[0].target.pose.position
                    assert p.x>platform_edge*.1,'fixture needs the lower measured part of the same platform'
                    base_position[:]=[p.x,p.y,p.z]
                    points.append((gap_x*.1,0.,0.)) # Fresh returns resolve the owned frontier on arrival.
                    forwarded.publish(requests[0]);arrived=now
                if now-arrived>.5:completed.publish(requests[0].target)
                if now-arrived>6.:break
            if child.poll() is not None:raise AssertionError('controller exited: '+str(log))
        if blocked:
            assert not requests,'old binary unexpectedly found a route'
            assert any(s.get('state')=='pct_waiting_for_ascent' for s in states),str(log)
            print('PASS negative control: unchanged old controller stays waiting without a route',flush=True)
            return
        if exhausted:
            assert not requests,'empty room must not create an arbitrary motion task'
            text=(log/'controller.log').read_text()
            count=text.count('Ascent observer fallback exhausted')
            assert 1<=count<=2,(count,text[-5000:])
            print('PASS exhausted observer search stays exhausted across fresh duplicate map versions',flush=True)
            return
        if rejected:
            text=(log/'controller.log').read_text()
            assert 'TEST complete observer route rejected' in text,str(log)
            assert not requests,'rejected observer route acquired a motion task'
            assert not any('blocker' in s.get('state','') or s.get('state')=='cross_layer_recovery'
                           for s in states),str(log)
            assert 'Ascent observer fallback selected' not in text,str(log)
            assert 'Ascent observer fallback exhausted' in text,str(log)
            print('PASS rejected complete observation route exhausts finitely, without partial motion or ascent recovery',flush=True)
            return
        assert requests,'no bounded fallback route: '+str(log)
        text=(log/'controller.log').read_text()
        assert 'Ascent observer fallback selected' in text,text[-7000:]
        p=requests[0].target.pose.position
        expected_G=ground_at(p.x)
        assert abs(p.z-expected_G-.32)<.01,(p.x,p.y,p.z)
        assert requests[0].xy_tolerance==.15,requests[0].xy_tolerance
        selected=next(g for g in goals if g['goal_id']==requests[0].goal_id)
        assert selected['selection_policy']=='pct_platform_observation',selected
        assert not selected['allow_partial'],selected
        if settle:
            assert arrived is not None and time.monotonic()-arrived>6.,str(log)
            assert all(s['pct_floor']['number']==initial_floor for s in states
                       if s.get('pct_floor') and s['pct_floor']['number']>=initial_floor),str(log)
            assert abs(states[-1]['pct_floor']['height']-(.42 if warped else .13))<.01,states[-1]['pct_floor']
            assert len(requests)==1,[(r.target.pose.position.x,r.target.pose.position.y) for r in requests]
            assert not any(s.get('state')=='cross_layer_recovery' for s in states),str(log)
            print('PASS lower measured platform arrival retains floor identity; no duplicate route or ascent recovery',flush=True)
        assert routes,'route geometry was not published'
        for pose in routes[-1].poses:
            assert -.03-1e-6<=pose.pose.position.z-.32<=(.58 if warped else .29)+1e-6
        print('PASS native A* selected adjacent-band observer with unchanged 15cm arrival tolerance; complete route stays inside one-step height envelope',flush=True)
    finally:
        (log/'states.json').write_text(json.dumps(states[-20:],indent=2))
        (log/'goals.json').write_text(json.dumps(goals,indent=2))
        if states:print('Last state:',states[-1].get('state'),states[-1].get('detail'),flush=True)
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
            try:child.wait(timeout=8)
            except subprocess.TimeoutExpired:child.kill();child.wait()
        output.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        print('Evidence:',log,flush=True)


if __name__=='__main__':main()
