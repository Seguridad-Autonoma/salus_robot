"""Exercise XYZI and packed XYZIRT readers with the same organized cloud."""
from hashlib import sha256
from pathlib import Path
import struct
import sys
from types import SimpleNamespace

import numpy as np
import pytest
from geometry_msgs.msg import TransformStamped
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import PointCloud2, PointField
from salus_perception.scan_ground_filter import cloud_xyz_points
from sdk_check.xyzi_digest import xyzi_digest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from smoke_lidar_sim import _has_point_in_front
from smoke_obstacle_drag_sim import _cloud_points_in_base


@pytest.mark.parametrize('enhanced', [False, True])
def test_readers(enhanced):
    fields = [PointField(name=k,offset=i*4,datatype=7,count=1)
              for i,k in enumerate(('x','y','z','intensity'))]
    if enhanced:
        fields += [PointField(name='ring',offset=16,datatype=4,count=1),
                   PointField(name='timestamp',offset=18,datatype=8,count=1)]
    rows = [struct.pack('<ffff',4.,2.,.5,15.),struct.pack('<ffff',1.,0.,.25,3.)]
    step = 26 if enhanced else 16
    payload = b''.join(b+(struct.pack('<Hd',i,10.+i*.01) if enhanced else b'')
                       for i,b in enumerate(rows))
    cloud=PointCloud2(width=1,height=2,point_step=step,row_step=step,fields=fields,
                      data=payload,is_dense=True)
    cloud.header.frame_id='lidar_link'
    msg=deserialize_message(serialize_message(cloud),PointCloud2)
    assert xyzi_digest(msg)==sha256(b''.join(rows)).hexdigest()
    expected = [[4.,2.,.5],[1.,0.,.25]]
    assert np.array_equal(cloud_xyz_points(msg),expected)
    assert _has_point_in_front(msg)
    tr=TransformStamped()
    tr.transform.rotation.w=1.
    node=SimpleNamespace(tf_buffer=SimpleNamespace(lookup_transform=lambda *args:tr))
    assert np.array_equal(_cloud_points_in_base(node,msg),expected)
    msg.fields[0].offset=4
    with pytest.raises(ValueError):
        xyzi_digest(msg)
