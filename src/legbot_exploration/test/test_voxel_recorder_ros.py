"""Actual recorder: registered rays, independent stop gate, saved 3D metrics."""
import csv,json,os,signal,subprocess,sys,tempfile,time
from pathlib import Path
import numpy as np
os.environ['ROS_DOMAIN_ID']=str(160+os.getpid()%50)
os.environ['ROS_LOG_DIR']=tempfile.mkdtemp(prefix='voxel_recorder_ros_')
import rclpy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from scan_planner.msg import ExecutionState
from ego_planner.msg import StandaloneState
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool,String,Header
from std_srvs.srv import Trigger
from rclpy.qos import QoSProfile,DurabilityPolicy


def main():
    baseline_service=os.environ.get('LEGBOT_TEST_BASELINE_FINISH')=='1'
    baseline_return=os.environ.get('LEGBOT_TEST_BASELINE_RETURN')=='1'
    rclpy.init();n=rclpy.create_node('voxel_recorder_fixture');retained=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publishers={t:n.create_publisher(ty,t,retained if ty in (Bool,String) else 10) for t,ty in (
        ('/Odometry_gazebo',Odometry),('/slam/global_odometry_base',Odometry),('/fixture/lidar_pose',Odometry),
        ('/fixture/cloud',PointCloud2),('/go2/demo_ready',Bool),('/exploration/status',String),
        ('/cmd_vel',Twist),('/scan/execution_state',ExecutionState),('/ego/standalone_state',StandaloneState))}
    source=Path(__file__).resolve().parents[1]
    with tempfile.TemporaryDirectory(prefix='voxel_recorder_') as tmp:
        root=Path(tmp);out=root/'results';protocol=json.loads((source.parent/'legbot_ego_bringup/config/paper_benchmark.json').read_text())
        # This fixture deliberately exercises fixed initial estimate alignment;
        # do not inherit the paper's current Gazebo navigation default.
        protocol.update(world='fixture.sdf',localization_source='fastlio',fastlio_alignment_mode='spawn_pose',
            floors=[dict(name='floor_1',height=0.)],target_floor='floor_1',
            spawn_ground=[0.,0.,0.],return_dwell_seconds=.2,independent_return_wait_seconds=3.,
            free_ray_sources=[],
            sensors=[dict(name='main',cloud_topic='/fixture/cloud',pose_topic='/fixture/lidar_pose')])
        protocol['sensor_profile'].pop('auxiliary',None);protocol['enable_ground_lidar']=False
        if baseline_return:protocol['return_dwell_seconds']=.8
        config=root/'p.json';config.write_text(json.dumps(protocol));world=root/'fixture.sdf';world.write_text('<sdf/>')
        ground=root/'ground.npz';np.savez(ground,xyz=np.array([[0.,0.,0.]]),resolution=.2,
            metadata=json.dumps(dict(step_max=.16,minimum_clearance=.5,max_slope_radians=.4)))
        reference=root/'voxel.npz';triangles=np.array([[[1,-2,-2],[1,2,-2],[1,2,2]],[[1,-2,-2],[1,2,2],[1,-2,2]]])
        np.savez(reference,keys=np.array([[5,0,0]]),points=np.array([[1.,.1,.1]]),triangles=triangles,
            metadata=json.dumps(dict(evaluation=protocol['voxel_evaluation'],sensor=protocol['sensor_profile'],
                signature='synthetic_static_wall',spawn=protocol['spawn_ground'],floors=protocol['floors'],
                robot_radius=.35,reference_step_max=.16,reference_clearance=.5)))
        args=[sys.executable,str(source/'python/scripts/record_exploration_metrics'),'--ros-args']
        parameters=dict(comparison_protocol_file=str(config),world=str(world),auto_reference=False,
            reference_file=str(ground),voxel_reference_file=str(reference),result_directory=str(out),
            coverage_source='occupancy_grid',metric_resolution=.2,surface_height_tolerance=.05,
            localization_source='fastlio',robot_reference_height=.32,max_sim_seconds=7200.,
            spawn_ground=[0.,0.,0.],target_floor='floor_1',start_floor_skip_option='false',
            floor_definitions_json=json.dumps(protocol['floors']))
        for key,value in parameters.items():
            if key=='start_floor_skip_option' or key=='floor_definitions_json':value="'"+value+"'"
            elif type(value)==bool:value=str(value).lower()
            else:value=str(value)
            args+=['-p',key+':='+value]
        with (root/'node.log').open('w+') as log:
            process=subprocess.Popen(args,stdout=log,stderr=log)
            def emit(seconds,terminal=False,stopped=False,baseline_phase_end=False,returning=False,owner='valid'):
                end=time.monotonic()+seconds
                while time.monotonic()<end:
                    message=Odometry();message.header.frame_id='map';message.header.stamp=n.get_clock().now().to_msg()
                    message.pose.pose.orientation.w=1.;message.pose.pose.position.z=.32
                    publishers['/Odometry_gazebo'].publish(message);publishers['/slam/global_odometry_base'].publish(message)
                    lidar=Odometry();lidar.header=message.header;lidar.pose.pose.orientation.w=1.;lidar.pose.pose.position.z=.6
                    publishers['/fixture/lidar_pose'].publish(lidar)
                    publishers['/fixture/cloud'].publish(point_cloud2.create_cloud_xyz32(message.header,[(1.,.1,.1)]))
                    publishers['/go2/demo_ready'].publish(Bool(data=True))
                    cmd=Twist();cmd.linear.x=0. if stopped else .1;publishers['/cmd_vel'].publish(cmd)
                    state=ExecutionState();state.header=message.header;state.stopped=stopped;state.goal_stamp_ns=0 if stopped else 123
                    if baseline_return:
                        ack=StandaloneState();ack.header=message.header;ack.pose_stamp=message.header.stamp
                        ack.stop_accepted=stopped;ack.active_reference=not stopped or owner=='active';ack.command=cmd
                        if owner=='stale_pose':ack.pose_stamp=n.get_clock().now().to_msg();ack.pose_stamp.sec-=1
                        publishers['/ego/standalone_state'].publish(ack)
                    else:publishers['/scan/execution_state'].publish(state)
                    publishers['/exploration/status'].publish(String(data=json.dumps(dict(
                        state='mission_complete' if terminal else 'executing',task_active=not terminal,
                        native_exploration_finished=baseline_phase_end,stopped=stopped,
                        mission=dict(returning=terminal or returning,return_enabled=True,exploration_finished=terminal,returned_home=terminal)))))
                    rclpy.spin_once(n,timeout_sec=.04)
            try:
                client=n.create_client(Trigger,'/exploration/benchmark/finish')
                assert client.wait_for_service(timeout_sec=12)
                emit(.8);emit(.2,baseline_phase_end=True)
                if baseline_service:
                    emit(.15 if baseline_return else .5,stopped=True,baseline_phase_end=True,returning=baseline_return)
                    future=client.call_async(Trigger.Request())
                    until=time.monotonic()+12.
                    while not future.done() and time.monotonic()<until:rclpy.spin_once(n,timeout_sec=.05)
                    assert future.done() and future.result().success,'baseline finish service failed'
                    if baseline_return:
                        emit(.4,stopped=True,baseline_phase_end=True,returning=True,owner='active')
                        assert process.poll() is None,'active executor was accepted as independently stopped'
                        emit(.3,stopped=True,baseline_phase_end=True,returning=True,owner='stale_pose')
                        assert process.poll() is None,'fresh ack refreshed stale executor pose'
                        emit(1.5,stopped=True,baseline_phase_end=True,returning=True)
                else:
                    emit(.3,terminal=True);assert process.poll() is None,'closed before zero command'
                    emit(1.,terminal=True,stopped=True)
                process.wait(timeout=12)
                result=json.loads(next(out.glob('*.json')).read_text())
                trajectory=result['trajectory_record'];assert trajectory['finalized'] and trajectory['rows']>0
                with Path(trajectory['file']).open() as handle:poses=list(csv.DictReader(handle))
                assert len(poses)==trajectory['rows'] and all(p['frame_id']=='map' for p in poses)
                assert all(abs(float(p['z'])-.32)<1e-9 for p in poses)
                assert len(trajectory['sha256'])==64
                assert result['finalized'] and result['termination']==('baseline_native_finish' if baseline_service else 'controller_complete')
                if not baseline_service or baseline_return:assert result['comparison_metrics']['returned_home']
                v=result['voxel_metrics'];assert v['measurement_valid'] and v['coverage_ratio']==1.
                assert result['settlement_state']=='complete' and v['settlement_state']=='complete'
                assert v['surface_geometry']['0.05']['f1']==1.
                if not baseline_service:
                    assert v['exploration_3d_success']
                    # This fixture measures a wall only, not the ground
                    # reference. 3D coverage + return alone is not the strict
                    # per-floor ground-and-3D mission success.
                    assert not v['task_success']
                    assert v['per_floor_exploration_success']=={'floor_1':False}
                assert v['exploration_phase']['reference_signature']=='synthetic_static_wall'
                expected_final='return_end' if result['comparison_metrics']['returned_home'] else 'final_end'
                for snapshot,label in ((v['exploration_phase'],'exploration_end'),(v,expected_final)):
                    artifact=snapshot['point_cloud_export']
                    assert artifact['status']=='complete',artifact
                    assert Path(artifact['npz']).name==label+'.npz'
                    assert Path(artifact['png']).read_bytes().startswith(b'\x89PNG')
                    assert Path(artifact['ply']).is_file()
                    assert Path(artifact['pcd']).is_file()
                    with np.load(artifact['npz'],allow_pickle=False) as data:
                        metadata=json.loads(str(data['metadata']))
                        assert metadata['metrics']['sensor_stamp']==snapshot['sensor_stamp']
                        assert len(data['occupied_keys'])==snapshot['occupied_voxels']
                        assert len(data['points'])==artifact['surface_points']>0
                assert result['evaluation_alignment']['ready']
                assert result['comparison_metrics']['exploration_phase']['boundary']=='baseline_native_finish'
                print('voxel-recorder ROS: frozen coverage, geometry F1, phase, exact zero/stopped return gate and persisted result passed')
            except Exception:
                log.flush();print((root/'node.log').read_text());raise
            finally:
                if process.poll() is None:process.send_signal(signal.SIGINT);process.wait(timeout=12)
    n.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
