#!/usr/bin/env python3
"""Remove Unitree L1 padding and measured self-returns from corrected clouds."""

from copy import copy
import math
import time

import numpy as np

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformException, TransformListener


def point_transform(transform):
    """Return the rotation rows and translation of a timestamped TF lookup."""
    q = transform.transform.rotation
    norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
    if norm < 1.0e-12:
        raise ValueError("TF contains a zero-length quaternion")
    s = 2.0 / norm
    xx, yy, zz = q.x * q.x * s, q.y * q.y * s, q.z * q.z * s
    xy, xz, yz = q.x * q.y * s, q.x * q.z * s, q.y * q.z * s
    wx, wy, wz = q.w * q.x * s, q.w * q.y * s, q.w * q.z * s
    translation = transform.transform.translation
    return (
        (1.0 - yy - zz, xy - wz, xz + wy),
        (xy + wz, 1.0 - xx - zz, yz - wx),
        (xz - wy, yz + wx, 1.0 - xx - yy),
        (translation.x, translation.y, translation.z),
    )


def transform_points(matrix, xyz):
    """Apply a point_transform() result to an (N, 3) array."""
    rotation = np.asarray(matrix[:3], dtype=np.float64)
    return xyz @ rotation.T + np.asarray(matrix[3], dtype=np.float64)


class L1CloudFilter(Node):
    def __init__(self):
        super().__init__("l1_cloud_filter")
        self.input_topic = self.declare_parameter(
            "input_topic", "/rtabmap/cloud_deskewed_corrected"
        ).value
        self.output_topic = self.declare_parameter(
            "output_topic", "/rtabmap/cloud_l1_filtered"
        ).value
        self.zero_epsilon = float(self.declare_parameter("zero_epsilon", 1.0e-6).value)
        self.enable_skirt = self.declare_parameter("enable_skirt_filter", True).value
        # Filter by 3D distance from the LiDAR origin.
        # Measured self-returns form a spherical shell at about 0.23-0.31 m.
        self.skirt_radius = float(self.declare_parameter("skirt_radius", 0.33).value)
        self.lidar_frame = self.declare_parameter("lidar_frame", "utlidar_lidar").value
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.enable_body = self.declare_parameter("enable_body_filter", False).value
        self.body_bounds = tuple(
            float(self.declare_parameter("body_" + axis, 0.0).value)
            for axis in ("min_x", "max_x", "min_y", "max_y", "min_z", "max_z")
        )
        period = float(self.declare_parameter("diagnostics_period", 2.0).value)
        if not math.isfinite(self.zero_epsilon) or self.zero_epsilon <= 0:
            raise ValueError("zero_epsilon must be positive and finite")
        if not math.isfinite(self.skirt_radius) or self.skirt_radius <= 0:
            raise ValueError("skirt_radius must be positive and finite")
        if not math.isfinite(period) or period <= 0:
            raise ValueError("diagnostics_period must be positive and finite")
        if self.enable_body and (
            not all(map(math.isfinite, self.body_bounds))
            or any(self.body_bounds[i] >= self.body_bounds[i + 1] for i in (0, 2, 4))
        ):
            raise ValueError("Enabled body filter requires finite min < max on every axis")

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(
            PointCloud2, self.output_topic, qos_profile_sensor_data
        )
        self.subscription = self.create_subscription(
            PointCloud2, self.input_topic, self.on_cloud, qos_profile_sensor_data
        )
        self.counts = dict(input=0, zero=0, skirt=0, body=0, output=0,
                           tf_failures=0, invalid_clouds=0, clouds=0)
        self.processing_ms = 0.0
        self.create_timer(period, self.report)

    def lookup(self, target, source, stamp):
        if target == source:
            return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0),
                    (0.0, 0.0, 1.0), (0.0, 0.0, 0.0))
        try:
            return point_transform(self.tf_buffer.lookup_transform(
                target, source, Time.from_msg(stamp), timeout=Duration(seconds=0.05)
            ))
        except (TransformException, ValueError) as exc:
            self.counts["tf_failures"] += 1
            self.get_logger().warn(
                f"No timestamped TF {source} -> {target}: {exc}; "
                "skipping this geometric filter (never using latest TF)",
                throttle_duration_sec=5.0,
            )
            return None

    def filter_cloud(self, msg):
        if msg.point_step <= 0 or msg.row_step < msg.width * msg.point_step or (
            len(msg.data) != msg.row_step * msg.height
        ):
            raise ValueError("invalid PointCloud2 point_step, row_step or data length")
        order = ">" if msg.is_bigendian else "<"
        dtypes = []
        for name in ("x", "y", "z"):
            field = next((f for f in msg.fields if f.name == name), None)
            if field is None or field.count < 1 or field.datatype not in (
                PointField.FLOAT32, PointField.FLOAT64
            ):
                raise ValueError(f"{name} field missing or not FLOAT32/FLOAT64")
            dtype = np.dtype(order + ("f4" if field.datatype == PointField.FLOAT32 else "f8"))
            if field.offset + dtype.itemsize > msg.point_step:
                raise ValueError(f"{name} field extends past point_step")
            dtypes.append((field.offset, dtype))

        # One row per complete binary record; row_step padding is dropped.
        data = np.frombuffer(msg.data, dtype=np.uint8)
        records = data.reshape(msg.height, msg.row_step)[
            :, :msg.width * msg.point_step].reshape(-1, msg.point_step)
        xyz = np.column_stack([
            np.ascontiguousarray(records[:, offset:offset + dtype.itemsize])
            .view(dtype).ravel().astype(np.float64)
            for offset, dtype in dtypes
        ])

        zero = np.all(np.abs(xyz) < self.zero_epsilon, axis=1)
        keep = ~zero
        finite = np.all(np.isfinite(xyz), axis=1)
        geometric = keep & finite
        lidar_tf = (self.lookup(self.lidar_frame, msg.header.frame_id, msg.header.stamp)
                    if self.enable_skirt and geometric.any() else None)
        base_tf = (self.lookup(self.base_frame, msg.header.frame_id, msg.header.stamp)
                   if self.enable_body and geometric.any() else None)

        skirt = body = 0
        if lidar_tf is not None:
            local = transform_points(lidar_tf, xyz[geometric])
            inside = np.einsum("ij,ij->i", local, local) < self.skirt_radius ** 2
            index = np.flatnonzero(geometric)[inside]
            keep[index] = False
            skirt = index.size
        if base_tf is not None:
            candidates = keep & finite
            local = transform_points(base_tf, xyz[candidates])
            min_x, max_x, min_y, max_y, min_z, max_z = self.body_bounds
            inside = ((local[:, 0] >= min_x) & (local[:, 0] <= max_x)
                      & (local[:, 1] >= min_y) & (local[:, 1] <= max_y)
                      & (local[:, 2] >= min_z) & (local[:, 2] <= max_z))
            index = np.flatnonzero(candidates)[inside]
            keep[index] = False
            body = index.size

        output = copy(msg)
        output.height = 1
        output.width = int(keep.sum())
        output.row_step = output.width * msg.point_step
        output.data = records[keep].tobytes()
        output.is_dense = bool(finite[keep].all())
        return output, int(zero.sum()), skirt, body

    def on_cloud(self, msg):
        start = time.monotonic()
        try:
            output, zeros, skirt, body = self.filter_cloud(msg)
        except ValueError as exc:
            self.counts["invalid_clouds"] += 1
            self.get_logger().error(f"Skipping malformed L1 cloud: {exc}",
                                    throttle_duration_sec=5.0)
            return
        self.publisher.publish(output)
        self.counts["input"] += msg.width * msg.height
        self.counts["zero"] += zeros
        self.counts["skirt"] += skirt
        self.counts["body"] += body
        self.counts["output"] += output.width
        self.counts["clouds"] += 1
        self.processing_ms += (time.monotonic() - start) * 1000.0

    def report(self):
        c = self.counts
        if c["clouds"] or c["tf_failures"] or c["invalid_clouds"]:
            self.get_logger().info(
                f"L1 clouds={c['clouds']} input={c['input']} zero={c['zero']} "
                f"skirt={c['skirt']} body={c['body']} output={c['output']} "
                f"retained={100.0 * c['output'] / max(1, c['input']):.1f}% "
                f"avg_processing={self.processing_ms / max(1, c['clouds']):.2f}ms "
                f"tf_failures={c['tf_failures']} invalid_clouds={c['invalid_clouds']}"
            )
        self.counts = dict.fromkeys(self.counts, 0)
        self.processing_ms = 0.0


def main():
    rclpy.init()
    node = L1CloudFilter()
    try:
        # A second thread handles TF while cloud callbacks wait for transforms.
        # Cloud and diagnostics callbacks share a mutually exclusive group.
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
