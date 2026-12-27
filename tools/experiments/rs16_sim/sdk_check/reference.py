"""Passive reference for pairing. Only store stamps, field layout and XYZ digests."""
from xyzi_digest import xyzi_digest
import json
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage

rclpy.init()
n = rclpy.create_node('rs16_staging_reference',enable_rosout=False,start_parameter_services=False)
def save(k, m, data):
    s=m.header.stamp
    print(json.dumps([k,s.sec*10**9+s.nanosec,n.get_clock().now().nanoseconds,data]))
def cloud(m):
    save('cloud',m,[m.width*m.height,xyzi_digest(m)])
def tf(m):
    for t in m.transforms:
        if (t.header.frame_id,t.child_frame_id)==('odom','base_footprint'):
            save('tf',t,None)
def odom(m):
    v=m.twist.twist
    save('motion',m,[v.linear.x,v.angular.z])
for topic,cls,cb in [('/scan_3d',PointCloud2,cloud),('/tf',TFMessage,tf),('/odometry/local',Odometry,odom)]:
    n.create_subscription(cls,topic,cb,qos_profile_sensor_data)
end=time.monotonic()+29
while time.monotonic()<end:
    rclpy.spin_once(n,timeout_sec=.05)
n.destroy_node()
rclpy.shutdown()
