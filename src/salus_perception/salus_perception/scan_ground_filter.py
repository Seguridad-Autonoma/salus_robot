"""Conservative 3D ground removal before the cloud is projected to a LaserScan."""
from __future__ import annotations
import rclpy
import numpy as np
from rclpy.duration import Duration
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy, qos_profile_sensor_data)
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener
from .scan_filters import rotate_translate_point, rotate_translate_points
from .radial_ground import RadialGroundConfig, non_ground_points
from dataclasses import replace
from array import array
from functools import partial
from sensor_msgs.msg import LaserScan
from .ring_support import TOPIC, evidence, ring_rows, support_scan


def ground_filter_input_qos() -> QoSProfile:
    """Keep only the newest best-effort input cloud for the filter."""
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                      reliability=ReliabilityPolicy.BEST_EFFORT,
                      durability=DurabilityPolicy.VOLATILE)


def cloud_xyz_points(msg: PointCloud2) -> np.ndarray:
    """Keep read_points' field/NaN policy without Python work per point.

    Float64 matches the former float(row) conversion before transformation.
    Field names, rather than memory reinterpretation, preserve padded layouts.
    """
    rows = point_cloud2.read_points(
        msg, field_names=("x", "y", "z"), skip_nans=True
    )
    return np.column_stack((rows["x"], rows["y"], rows["z"])).astype(
        np.float64, copy=False
    )


def rotate_translate(point: tuple[float, float, float], transform) -> tuple[float, float, float]:
    """Compatibility wrapper for the historical scalar transform helper."""
    return rotate_translate_point(
        point,
        quaternion_xyzw=(transform.rotation.x, transform.rotation.y,
                         transform.rotation.z, transform.rotation.w),
        translation_xyz=(transform.translation.x, transform.translation.y,
                         transform.translation.z),
    )

class ScanGroundFilter(Node):
    def __init__(self)->None:
        super().__init__("scan_ground_filter")
        for name,value in {"input_topic":"/scan_3d", "output_topic":"/obstacles_cloud", "target_frame":"base_footprint", "profile":"urban", "global_slope_max_angle_deg":10.0, "local_slope_max_angle_deg":13.0, "radial_divider_angle_deg":1.0, "split_points_distance_tolerance":0.20, "use_virtual_ground_point":True, "split_height_distance":0.20, "vehicle_wheel_base_m":0.90, "range_max":20.0}.items():self.declare_parameter(name,value)
        self.target=str(self.get_parameter("target_frame").value); profile=str(self.get_parameter("profile").value)
        self.config = RadialGroundConfig(**{name: self.get_parameter(name).value for name in RadialGroundConfig.__dataclass_fields__})
        if profile == "rural":
            self.config = replace(self.config, global_slope_max_angle_deg=15.0, local_slope_max_angle_deg=18.0, split_height_distance=0.25)
        if self.declare_parameter("native_classifier", False).value:
            from .native_ground import classify
            self.classifier = classify
            self.get_logger().info("Using native C++ radial ground classifier")
        else:
            self.classifier = None
        if self.declare_parameter("point_deskew", False).value:
            from tf2_msgs.msg import TFMessage
            from .deskew import PointMotion
            self.motion = PointMotion()
            self.create_subscription(TFMessage, "/tf", self.motion.observe, qos_profile_sensor_data)
        if self.declare_parameter("ring_support", False).value:
            self.support_pub = self.create_publisher(LaserScan, TOPIC, qos_profile_sensor_data)
        input_qos=ground_filter_input_qos()
        self.buffer=Buffer(); self.listener=TransformListener(self.buffer,self);self.pub=self.create_publisher(PointCloud2,str(self.get_parameter("output_topic").value),qos_profile_sensor_data);self.create_subscription(PointCloud2,str(self.get_parameter("input_topic").value),self.on_cloud,input_qos)
        self.add_on_set_parameters_callback(self.on_parameters)
    def on_parameters(self, parameters):
        changes = {p.name: p.value for p in parameters if p.name in RadialGroundConfig.__dataclass_fields__}
        if not changes:
            return SetParametersResult(successful=True)
        try:
            candidate = replace(self.config, **changes)
            if not (0 < candidate.global_slope_max_angle_deg <= 35 and
                    0 < candidate.local_slope_max_angle_deg <= 35 and
                    0 < candidate.radial_divider_angle_deg <= 10 and
                    0 < candidate.split_points_distance_tolerance <= 1 and
                    0 < candidate.split_height_distance <= 0.5 and
                    0 < candidate.vehicle_wheel_base_m <= 5 and
                    0 < candidate.range_max <= 100):
                raise ValueError("radial ground parameter out of range")
        except (TypeError, ValueError) as error:
            return SetParametersResult(successful=False, reason=str(error))
        self.config = candidate
        return SetParametersResult(successful=True)
    def on_cloud(self,msg:PointCloud2)->None:
        try: transform=self.buffer.lookup_transform(self.target,msg.header.frame_id,rclpy.time.Time(),timeout=Duration(seconds=0.05))
        except TransformException as error:
            self.get_logger().warn("LiDAR cloud rejected: missing transform to %s (%s)"%(self.target,error),throttle_duration_sec=2.0);return
        points = cloud_xyz_points(msg)
        rotation = transform.transform.rotation
        translation = transform.transform.translation
        transformed = rotate_translate_points(
            points,
            quaternion_xyzw=(rotation.x, rotation.y, rotation.z, rotation.w),
            translation_xyz=(translation.x, translation.y, translation.z),
        )
        status = None
        if hasattr(self, "motion") and self.target == "base_footprint":
            transformed, status = self.motion.apply(msg, transformed)
            if status in ("full", "partial"):
                self.get_logger().info("Point deskew applied: " + status, throttle_duration_sec=2.)
        classifier = getattr(self, "classifier", None)
        rings = None
        selected = []
        if (status in ("full", "partial") and classifier is not None
                and hasattr(self, "support_pub")):
            rings = ring_rows(msg, len(transformed))
            if rings is not None:
                classifier = partial(classifier, selected=selected)
        obstacles = non_ground_points(transformed, self.config, classifier=classifier)
        header=Header();header.stamp=msg.header.stamp;header.frame_id=self.target
        if classifier is None:
            cloud = point_cloud2.create_cloud_xyz32(header, obstacles.tolist())
        else:
            from sensor_msgs.msg import PointField
            data = array("B")
            data.frombytes(obstacles.astype("<f4", copy=False).tobytes())
            cloud = PointCloud2(
                header=header, height=1, width=len(obstacles), point_step=12,
                row_step=12 * len(obstacles), data=data, is_dense=False,
                fields=[PointField(name=name, offset=4 * offset, datatype=PointField.FLOAT32, count=1)
                        for offset, name in enumerate(("x", "y", "z"), start=0)],
            )
        if selected:
            proof = evidence(obstacles, rings[selected[0]])
            if proof:
                self.support_pub.publish(support_scan(header, proof))
        self.pub.publish(cloud)
def main(args=None) -> None:
    from rclpy.executors import ExternalShutdownException
    rclpy.init(args=args)
    node = ScanGroundFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
