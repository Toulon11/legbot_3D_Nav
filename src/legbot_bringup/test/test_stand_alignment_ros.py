"""No truth: keep planner inputs withheld until measured initial stand."""
import os,signal,subprocess,tempfile,time,json,sys,math
from pathlib import Path
os.environ['ROS_DOMAIN_ID']=str(170+os.getpid()%40)
os.environ['ROS_LOG_DIR']=tempfile.mkdtemp(prefix='stand_alignment_')
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2,Imu
from std_msgs.msg import String
from rclpy.qos import QoSProfile,DurabilityPolicy


def main():
    rclpy.init();n=rclpy.create_node('alignment_fixture');initial=[];final=[]
    n.create_subscription(Odometry,'/slam/startup_odometry_base',initial.append,10)
    n.create_subscription(Odometry,'/slam/global_odometry_base',final.append,10)
    gravity='--gravity' in sys.argv
    imu_pub=n.create_publisher(Imu,'/livox/imu',10)
    sensor_pub=n.create_publisher(Odometry,'/fast_lio/odometry_sensor',10)
    pub=n.create_publisher(Odometry,'/fixture/local_base',10)
    ready=n.create_publisher(String,'/go2/execution_state',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    exe=Path(__file__).resolve().parents[3]/'install/legbot_bringup/lib/legbot_bringup/global_navigation_adapter'
    with tempfile.TemporaryFile(mode='w+') as log:
        p=subprocess.Popen([str(exe),'--ros-args','-p','alignment_mode:=spawn_pose',
            '-p','alignment_wait_for_stand:=true','-p','alignment_use_imu_gravity:='+str(gravity).lower(),
            '-p','alignment_settle_time:=0.0',
            '-p','base_odom_topic:=/fixture/local_base','-p','spawn_z:=0.32'],stdout=log,stderr=log)
        def emit(z,seconds,event=None):
            end=time.monotonic()+seconds
            while time.monotonic()<end:
                m=Odometry();m.header.frame_id='odom';m.header.stamp=n.get_clock().now().to_msg()
                m.pose.pose.position.z=z
                # Initial LIO world is tilted by the physical sensor mount.
                pitch=-.3 if gravity else -math.pi/4
                m.pose.pose.orientation.y=math.sin(pitch/2);m.pose.pose.orientation.w=math.cos(pitch/2)
                if gravity:
                    sensor=Odometry();sensor.header=m.header;sensor.pose.pose.orientation.w=1.;sensor_pub.publish(sensor)
                    imu=Imu();imu.header=m.header
                    imu.linear_acceleration.x=-9.81*math.sin(.4);imu.linear_acceleration.z=9.81*math.cos(.4)
                    imu_pub.publish(imu)
                pub.publish(m)
                if event:ready.publish(String(data=json.dumps(event)))
                rclpy.spin_once(n,timeout_sec=.002)
                time.sleep(.008)
        try:
            emit(0.,1.5);assert initial and not final
            assert abs(initial[-1].pose.pose.position.z-.32)<1e-6
            assert abs(initial[-1].pose.pose.orientation.y-(math.sin(.05) if gravity else 0.))<1e-6
            emit(.25,.2);assert not final
            emit(.25,.8,dict(state='waiting_for_navigation_inputs',startup_gate='ready'))
            assert final and abs(final[-1].pose.pose.position.z-.32)<1e-6,[(m.pose.pose.position.z,m.pose.pose.orientation.y) for m in final[-4:]]
            emit(.35,.2)
            assert abs(final[-1].pose.pose.position.z-.32)>.05,'must preserve motion after initial alignment'
            print('stand alignment ROS: no truth, gravity='+str(gravity)+', preserved measured tilt, final stand anchor and subsequent motion passed')
        except Exception:
            log.flush();log.seek(0);print(log.read());raise
        finally:
            p.send_signal(signal.SIGINT);p.wait(timeout=6)
            log.seek(0)
            if p.returncode not in (0,-2):print(log.read())
    n.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
