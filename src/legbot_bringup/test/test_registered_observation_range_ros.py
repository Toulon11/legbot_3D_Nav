"""8m localization must not leak 8m hits into the 4m planning/evaluation feed."""
import copy,os,signal,struct,subprocess,tempfile,time
from pathlib import Path
from test_lidar_near_filter_ros import cloud,POINT_STEP
import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2


def main():
    rclpy.init();node=rclpy.create_node('registered_range_fixture');received=[]
    node.create_subscription(PointCloud2,'/slam/global_cloud_registered',received.append,10)
    points=node.create_publisher(PointCloud2,'/range_fixture/registered',10)
    origins=node.create_publisher(Odometry,'/range_fixture/origin',qos_profile_sensor_data)
    executable=Path(__file__).resolve().parents[3]/'install/legbot_bringup/lib/legbot_bringup/global_navigation_adapter'
    with tempfile.TemporaryFile(mode='w+') as log:
        process=subprocess.Popen([str(executable),'--ros-args','-p','source:=gazebo',
            '-p','cloud_topic:=/range_fixture/registered','-p','lidar_odom_topic:=/range_fixture/origin',
            '-p','observation_min_range:=0.7','-p','observation_max_range:=4.0'],stdout=log,stderr=log)
        def spin(seconds):
            end=time.monotonic()+seconds
            while time.monotonic()<end:
                rclpy.spin_once(node,timeout_sec=.02)
                assert process.poll() is None
        try:
            deadline=time.monotonic()+6
            while not points.get_subscription_count() or not origins.get_subscription_count():
                spin(.05);assert time.monotonic()<deadline
            msg=cloud([(100.1,0.,0.),(101.,0.,0.),(104.,0.,0.),(104.1,0.,0.),
                       (float('nan'),0.,0.),(103.,0.,0.),(108.,0.,0.),(102.,0.,0.)])
            msg.header.frame_id='odom';msg.header.stamp=node.get_clock().now().to_msg()
            old=Odometry();old.header=copy.deepcopy(msg.header);old.header.stamp.nanosec=max(0,old.header.stamp.nanosec-1000)
            old.pose.pose.orientation.w=1.;old.pose.pose.position.x=104.
            origins.publish(old);points.publish(msg);spin(.25)
            assert not received,'must wait for exact sensor origin, never use latest'
            origin=Odometry();origin.header=msg.header;origin.pose.pose.orientation.w=1.;origin.pose.pose.position.x=100.
            deadline=time.monotonic()+5
            while not received:
                origins.publish(origin);points.publish(msg);spin(.05);assert time.monotonic()<deadline
            result=received[-1];retained=[1,2,5,7]
            assert result.header.frame_id=='map' and result.header.stamp==msg.header.stamp
            assert result.width==4 and result.height==1 and result.fields==msg.fields
            for i,index in enumerate(retained):
                src=index//msg.width*msg.row_step+index%msg.width*POINT_STEP
                assert bytes(result.data[i*POINT_STEP+12:(i+1)*POINT_STEP])==bytes(msg.data[src+12:src+POINT_STEP])
                assert struct.unpack_from('<f',result.data,i*POINT_STEP)[0]==[101.,104.,103.,102.][i]
            print('registered-range ROS: exact stamped origin, .7-4m crop, padded fields and global stamp preserved')
        except Exception:
            log.seek(0);print(log.read());raise
        finally:
            if process.poll() is None:process.send_signal(signal.SIGINT)
            process.wait(timeout=6);node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
