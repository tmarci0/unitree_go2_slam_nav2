#!/usr/bin/env python3
"""Move Go2 odometry and LiDAR into the local ROS clock domain."""

from copy import copy
from copy import deepcopy
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import TransformBroadcaster

NS_PER_S = 1_000_000_000


class RobotOdomTf(Node):
    def __init__(self):
        super().__init__("robot_odom_tf")
        self.odom_frame = self.declare_parameter("odom_frame", "odom").value
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.lidar_frame = self.declare_parameter("lidar_frame", "odom").value
        self.publish_tf = self.declare_parameter("publish_tf", True).value
        output_rate = float(self.declare_parameter("output_rate", 30.0).value)
        if not math.isfinite(output_rate) or output_rate <= 0:
            raise ValueError("output_rate must be a positive finite number")
        self.min_period_ns = math.ceil(NS_PER_S / output_rate)
        self.last_stamp_ns = None
        self.clock_offset_ns = None
        self.broadcaster = TransformBroadcaster(self)
        self.odom_publisher = self.create_publisher(
            Odometry, "odom_corrected", qos_profile_sensor_data
        )
        self.cloud_publisher = self.create_publisher(
            PointCloud2, "cloud_corrected", qos_profile_sensor_data
        )
        self.create_subscription(
            Odometry, "odom", self.on_odom, qos_profile_sensor_data
        )
        self.create_subscription(
            PointCloud2, "cloud", self.on_cloud, qos_profile_sensor_data
        )

    def on_odom(self, msg):
        if msg.header.frame_id != self.odom_frame or msg.child_frame_id != self.base_frame:
            self.get_logger().warn(
                f"Ignoring odometry with frames {msg.header.frame_id} -> "
                f"{msg.child_frame_id}; expected {self.odom_frame} -> {self.base_frame}",
                throttle_duration_sec=5.0,
            )
            return

        stamp_ns = msg.header.stamp.sec * NS_PER_S + msg.header.stamp.nanosec
        if (
            self.last_stamp_ns is not None
            and stamp_ns - self.last_stamp_ns < self.min_period_ns
        ):
            return

        if self.clock_offset_ns is None:
            now_ns = self.get_clock().now().nanoseconds
            if now_ns == 0:
                # Wait for the first replay clock before fixing the offset.
                self.get_logger().warn(
                    "Waiting for /clock before fixing the Go2 odometry clock offset",
                    throttle_duration_sec=5.0,
                )
                return
            self.clock_offset_ns = now_ns - stamp_ns
            self.get_logger().info(
                f"Go2 odometry clock offset fixed at "
                f"{self.clock_offset_ns / NS_PER_S:+.6f} s"
            )

        corrected = deepcopy(msg)
        corrected.header.stamp = Time(
            nanoseconds=stamp_ns + self.clock_offset_ns
        ).to_msg()
        self.last_stamp_ns = stamp_ns
        self.odom_publisher.publish(corrected)

        transform = TransformStamped()
        transform.header = corrected.header
        transform.child_frame_id = corrected.child_frame_id
        transform.transform.translation.x = corrected.pose.pose.position.x
        transform.transform.translation.y = corrected.pose.pose.position.y
        transform.transform.translation.z = corrected.pose.pose.position.z
        transform.transform.rotation = corrected.pose.pose.orientation
        if self.publish_tf:
            self.broadcaster.sendTransform(transform)

    def on_cloud(self, msg):
        if msg.header.frame_id != self.lidar_frame:
            self.get_logger().warn(
                f"Ignoring LiDAR cloud in {msg.header.frame_id}; expected {self.lidar_frame}",
                throttle_duration_sec=5.0,
            )
            return
        if self.clock_offset_ns is None:
            self.get_logger().warn(
                "Waiting for Go2 odometry to establish the LiDAR clock offset",
                throttle_duration_sec=5.0,
            )
            return

        # Change only the timestamp; keep the coordinates and header frame.
        corrected = copy(msg)
        corrected.header = deepcopy(msg.header)
        corrected.header.stamp = Time(
            nanoseconds=msg.header.stamp.sec * NS_PER_S
            + msg.header.stamp.nanosec + self.clock_offset_ns
        ).to_msg()
        self.cloud_publisher.publish(corrected)


def main():
    rclpy.init()
    node = RobotOdomTf()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        # Ctrl+C can invalidate the context while a callback is publishing.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
