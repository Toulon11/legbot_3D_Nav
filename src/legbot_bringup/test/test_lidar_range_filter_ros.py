"""Range clipping before LIO preserves timestamps/extra fields without TF."""
import os,signal,struct,subprocess,tempfile,time,sys
from pathlib import Path
from test_lidar_near_filter_ros import cloud,POINT_STEP
import rclpy
from sensor_msgs.msg import PointCloud2
from rclpy.qos import qos_profile_sensor_data


def main():
    rclpy.init();node=rclpy.create_node('range_filter_fixture');received=[]
    node.create_subscription(PointCloud2,'/range_fixture/out',received.append,qos_profile_sensor_data)
    pub=node.create_publisher(PointCloud2,'/range_fixture/in',10)
    executable=Path(__file__).resolve().parents[3]/'install/legbot_bringup/lib/legbot_bringup/cloud_transform'
    free_only='--free-only' in sys.argv
    process=subprocess.Popen([str(executable),'--ros-args','-r','__node:=range_filter_fixture_node',
        '-p','input_topic:=/range_fixture/in','-p','output_topic:=/range_fixture/out',
        '-p','robot_radius:=0.35','-p','filter_only:=true','-p','lidar_min_range:=0.7','-p','lidar_max_range:=4.0',
        '-p','lidar_edge_columns:=0','-p','publish_free_only:='+str(free_only).lower()],stdout=subprocess.DEVNULL,stderr=subprocess.PIPE)
    try:
        points=[(.1,0.,0.),(1.,0.,0.),(4.,0.,0.),(4.01,0.,0.),
                (float('nan'),0.,0.),(2.,0.,0.),(0.,3.,0.),(0.,0.,6.)]
        message=cloud(points);message.header.stamp=node.get_clock().now().to_msg()
        end=time.monotonic()+6
        while time.monotonic()<end and not received:
            pub.publish(message);rclpy.spin_once(node,timeout_sec=.05)
            assert process.poll() is None,process.stderr.read().decode()
        assert received,'filter failed to publish without a TF'
        result=received[-1]
        assert result.header==message.header and result.width==(2 if free_only else 4)
        assert result.point_step==POINT_STEP and result.fields==message.fields
        for n,index in enumerate((3,7) if free_only else (1,2,5,6)):
            source=(index//message.width)*message.row_step+(index%message.width)*POINT_STEP
            assert bytes(result.data[n*POINT_STEP:(n+1)*POINT_STEP])==bytes(message.data[source:source+POINT_STEP])
        print('range-filter ROS: timestamp, frame, ring/time bytes passed; free-only='+str(free_only))
    finally:
        process.send_signal(signal.SIGINT);process.wait(timeout=6)
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
