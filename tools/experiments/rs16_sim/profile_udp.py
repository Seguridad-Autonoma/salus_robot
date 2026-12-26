"""Exercise the installed driver and perception profiles with loopback-only RS16 traffic."""
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.qos import qos_profile_sensor_data as qos
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2, LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from salus_perception.scan_ground_filter import cloud_xyz_points
from sdk_check.xyzi_digest import xyzi_digest


def ns(msg):
    t = msg.header.stamp
    return t.sec*10**9+t.nanosec


def offsets(msg):
    t = np.ndarray((msg.width*msg.height,), '<f8', msg.data, 18, (26,))
    return t - ns(msg)*1e-9


def reference():
    result = {}
    with open('/ref.cdr', 'rb') as f:
        while size := f.read(4):
            m = deserialize_message(f.read(int.from_bytes(size, 'little')), PointCloud2)
            result[xyzi_digest(m)] = offsets(m)
    return result


def replay():
    with open('/capture/rs16.bin','rb') as f, socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        first = None
        while record := f.read(1256):
            stamp = int.from_bytes(record[:8],'little')
            if first is None:
                first, start = stamp, time.monotonic()
            if stamp-first > 8000000:
                break
            time.sleep(max(0, start+(stamp-first)*1e-6-time.monotonic()))
            port = 7788 if record[8]==0xa5 else 6699
            sock.sendto(record[8:], ('127.0.0.1',port))


def run(profile):
    refs = reference()
    enhanced = profile=='enhanced'
    rclpy.init()
    node = rclpy.create_node('rs16_profile_test')
    static = StaticTransformBroadcaster(node)
    tr = TransformStamped()
    tr.header.frame_id, tr.child_frame_id = 'base_footprint', 'lidar_link'
    tr.transform.translation.x, tr.transform.translation.z = .92,.65
    tr.transform.rotation.y = math.sin(.1745/2)
    tr.transform.rotation.w = math.cos(.1745/2)
    static.sendTransform(tr)
    dynamic = TransformBroadcaster(node)
    def tick():
        pose = TransformStamped()
        t = node.get_clock().now()
        pose.header.stamp = t.to_msg()
        pose.header.frame_id, pose.child_frame_id = 'odom', 'base_footprint'
        a = .2*math.sin(t.nanoseconds*1e-9)
        pose.transform.rotation.z, pose.transform.rotation.w = math.sin(a), math.cos(a)
        dynamic.sendTransform(pose)
    node.create_timer(.02,tick)
    raw, clean = [], []
    node.create_subscription(PointCloud2,'/scan_3d',raw.append,qos)
    node.create_subscription(LaserScan,'/scan_clean',clean.append,qos)
    jobs = []
    def spin(duration):
        until = time.monotonic()+duration
        while time.monotonic()<until:
            rclpy.spin_once(node,timeout_sec=.01)
    try:
        for package,launch in [('hardware','rs16_real'),('perception','perception_real')]:
            args = ['lidar_profile:=enhanced'] if enhanced else []
            jobs.append(subprocess.Popen(['ros2','launch','salus_'+package,launch+'.launch.py',*args],
                                         start_new_session=True))
        spin(5.)
        assert all(j.poll() is None for j in jobs)
        assert node.count_publishers('/scan_3d')==1
        sender = threading.Thread(target=replay)
        sender.start()
        while sender.is_alive():
            spin(.1)
        sender.join()
        spin(.6)
        assert all(j.poll() is None for j in jobs)
        matched = 0
        unmatched = []
        for i,msg in enumerate(raw):
            assert msg.point_step == (26 if enhanced else 16)
            assert msg.header.frame_id=='lidar_link'
            assert cloud_xyz_points(msg).shape == (msg.height*msg.width,3)
            key = xyzi_digest(msg)
            if key in refs:
                matched += 1
                if enhanced:
                    assert np.max(abs(offsets(msg)-refs[key]))<2e-6
            else:
                unmatched.append(i)
        stamps={ns(m) for m in raw}
        assert all(ns(m) in stamps and len(m.ranges)==360 and
                   m.header.frame_id=='base_footprint' for m in clean)
        print('PROFILE',profile,'raw',len(raw),'matching XYZI',matched,'clean',len(clean),
              'unmatched',unmatched,'step',sorted({m.point_step for m in raw}),flush=True)
        assert matched>=50 and len(clean)==len(raw)==len(stamps)
        assert unmatched in ([],[0])
    finally:
        for job in jobs:
            if job.poll() is None:
                job.send_signal(signal.SIGINT)
        for job in jobs:
            job.wait(timeout=15)
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    if os.listdir('/sys/class/net')!=['lo'] or sys.argv[1:] not in (['legacy'],['enhanced']):
        raise SystemExit('Requires Docker --network none and a single profile')
    run(sys.argv[1])
