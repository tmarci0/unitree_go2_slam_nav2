"""Synthetic PointCloud2 regressions; no robot or bag is required."""

import importlib.util
from pathlib import Path
import struct
import unittest

import rclpy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointCloud2, PointField


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "l1_cloud_filter.py"
spec = importlib.util.spec_from_file_location("l1_cloud_filter", SCRIPT)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def make_cloud(points, endian="<", organized=False):
    fmt = struct.Struct(endian + "fffI")
    records = [fmt.pack(*point) for point in points]
    width = len(records) // 2 if organized else len(records)
    height = 2 if organized else 1
    row_padding = b"padding!" if organized else b""
    data = b"".join(
        b"".join(records[row * width:(row + 1) * width]) + row_padding
        for row in range(height)
    )
    msg = PointCloud2()
    msg.header.frame_id = "odom"
    msg.header.stamp.sec = 123
    msg.header.stamp.nanosec = 456789
    msg.height = height
    msg.width = width
    msg.fields = [
        PointField(name=name, offset=offset, datatype=datatype, count=1)
        for name, offset, datatype in (
            ("x", 0, PointField.FLOAT32), ("y", 4, PointField.FLOAT32),
            ("z", 8, PointField.FLOAT32), ("intensity", 12, PointField.UINT32)
        )
    ]
    msg.is_bigendian = endian == ">"
    msg.point_step = fmt.size
    msg.row_step = width * fmt.size + len(row_padding)
    msg.data = data
    msg.is_dense = False
    return msg


class FilterTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.try_shutdown()

    def setUp(self):
        self.node = module.L1CloudFilter()
        self.node.enable_skirt = False

    def tearDown(self):
        self.node.destroy_node()

    def test_padding_preserves_binary_records_and_corrected_header(self):
        points = [(0.0, 0.0, 0.0, 101)] * 10000 + [
            (1.0 + i / 1000.0, 0.0, 0.2, 200 + i) for i in range(394)
        ]
        msg = make_cloud(points)
        output, zeros, skirt, body = self.node.filter_cloud(msg)
        self.assertEqual((zeros, skirt, body, output.width), (10000, 0, 0, 394))
        self.assertEqual((output.height, output.row_step), (1, 394 * msg.point_step))
        self.assertEqual(output.data.tobytes(), msg.data[10000 * 16:].tobytes())
        self.assertEqual(output.fields, msg.fields)
        self.assertEqual(output.header, msg.header)
        self.assertEqual(output.header.frame_id, "odom")
        self.assertTrue(output.is_dense)

    def test_organized_big_endian_and_nonzero_other_fields(self):
        msg = make_cloud([(0, 0, 0, 999), (2, 0, 0, 11),
                          (0, 0, 0, 1001), (3, 0, 0, 12)], ">", True)
        output, zeros, _, _ = self.node.filter_cloud(msg)
        self.assertEqual((zeros, output.width, output.row_step), (2, 2, 32))
        self.assertEqual(struct.unpack_from(">fffI", output.data, 0), (2, 0, 0, 11))
        self.assertEqual(struct.unpack_from(">fffI", output.data, 16), (3, 0, 0, 12))
        self.assertTrue(output.is_bigendian)

    def test_skirt_uses_lidar_origin_but_keeps_original_odom_points(self):
        self.node.enable_skirt = True
        self.node.lookup = lambda target, source, stamp: (
            (1, 0, 0), (0, 1, 0), (0, 0, 1), (-10, 0, 0)
        )
        msg = make_cloud([(10.1, 0, 0.2, 1), (10.4, 0, 0.1, 2)])
        output, _, skirt, _ = self.node.filter_cloud(msg)
        self.assertEqual((skirt, output.width), (1, 1))
        self.assertEqual(struct.unpack_from("<fffI", output.data, 0),
                         (10.399999618530273, 0, 0.10000000149011612, 2))
        self.assertEqual(output.header, msg.header)

    def test_skirt_is_spherical_not_an_infinite_cylinder(self):
        self.node.enable_skirt = True
        self.node.lookup = lambda target, source, stamp: (
            (1, 0, 0), (0, 1, 0), (0, 0, 1), (0, 0, 0)
        )
        # On the LiDAR axis but far away (e.g. floor/ceiling): real, kept.
        # Off-axis but within the self-return shell: removed.
        msg = make_cloud([(0.0, 0.05, 1.0, 1), (0.0, 0.05, -2.0, 2),
                          (0.25, 0.1, 0.05, 3), (0.0, 0.0, 0.0, 4)])
        output, zeros, skirt, _ = self.node.filter_cloud(msg)
        self.assertEqual((zeros, skirt, output.width), (1, 1, 2))
        self.assertEqual([struct.unpack_from("<fffI", output.data, i * 16)[3]
                          for i in range(2)], [1, 2])

    def test_missing_tf_publishes_padding_only(self):
        self.node.enable_skirt = True
        self.node.lookup = lambda target, source, stamp: None
        msg = make_cloud([(0, 0, 0, 9), (0.1, 0, 0, 3)])
        output, zeros, skirt, _ = self.node.filter_cloud(msg)
        self.assertEqual((zeros, skirt, output.width), (1, 0, 1))

    def test_missing_or_unsupported_xyz_rejected(self):
        msg = make_cloud([(1, 2, 3, 4)])
        msg.fields[0].datatype = PointField.UINT32
        with self.assertRaisesRegex(ValueError, "x field"):
            self.node.filter_cloud(msg)

    def test_float64_offsets_and_nonfinite_density(self):
        msg = make_cloud([(1, 2, 3, 4)])
        msg.point_step = 32
        msg.row_step = 64
        msg.width = 2
        msg.fields = [
            PointField(name=name, offset=offset, datatype=PointField.FLOAT64, count=1)
            for name, offset in (("x", 4), ("y", 12), ("z", 20))
        ]
        msg.data = (
            struct.pack("<idddi", 77, 0.0, 0.0, 0.0, 99)
            + struct.pack("<idddi", 88, float("nan"), 1.0, 2.0, 100)
        )
        output, zeros, _, _ = self.node.filter_cloud(msg)
        self.assertEqual((zeros, output.width, output.point_step), (1, 1, 32))
        self.assertEqual(output.data.tobytes(), msg.data[32:].tobytes())
        self.assertFalse(output.is_dense)

    def test_optional_body_filter_is_in_base_frame(self):
        self.node.enable_body = True
        self.node.body_bounds = (-0.3, 0.3, -0.2, 0.2, -0.2, 0.2)
        self.node.lookup = lambda target, source, stamp: (
            (1, 0, 0), (0, 1, 0), (0, 0, 1), (-10, 0, 0)
        )
        msg = make_cloud([(10.1, 0, 0, 1), (10.5, 0, 0, 2)])
        output, _, _, body = self.node.filter_cloud(msg)
        self.assertEqual((body, output.width), (1, 1))

    def test_lookup_uses_exact_corrected_stamp(self):
        msg = make_cloud([(10.1, 0, 0, 1)])
        self.node.enable_skirt = True
        observed = []

        def fake_lookup(target, source, stamp, timeout):
            observed.append((target, source, stamp.nanoseconds))
            tf = TransformStamped()
            tf.transform.rotation.w = 1.0
            tf.transform.translation.x = -10.0
            return tf

        self.node.tf_buffer.lookup_transform = fake_lookup
        output, _, skirt, _ = self.node.filter_cloud(msg)
        self.assertEqual(observed, [("utlidar_lidar", "odom", 123000456789)])
        self.assertEqual((skirt, output.width), (1, 0))


if __name__ == "__main__":
    unittest.main()
