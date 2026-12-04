"""Synthetic layouts: no ROS graph and no hardware required."""
import math
import struct
from types import SimpleNamespace as N
import unittest
import numpy as np
from airbot_lidar.cloud_data import decode_cloud, decode_scan


def fixture(big=False):
    data = bytearray(80)
    points = [(1., 2., 3.), (4., 5., 6.), (7., 8., 9.), (math.nan, 11., 12.)]
    for index, (x, y, z) in enumerate(points):
        offset = (index // 2) * 40 + (index % 2) * 16
        struct.pack_into(('>' if big else '<') + 'fffI', data, offset, z, x, y, 0xAABBCC)
    return N(width=2, height=2, point_step=16, row_step=40, is_bigendian=big,
             fields=[N(name=name, offset=offset, datatype=7, count=1)
                     for name, offset in [('x', 4), ('y', 8), ('z', 0), ('rgb', 12)]],
             data=data, header=N(frame_id='base', stamp=N(sec=1, nanosec=25)))


class CloudDataTests(unittest.TestCase):
    def test_endian_padding_field_order_and_nan(self):
        for big in (False, True):
            with self.subTest(big=big):
                result = decode_cloud(fixture(big))
                np.testing.assert_array_equal(result.xyz, [[1, 2, 3], [4, 5, 6], [7, 8, 9]])
                self.assertEqual(result.stamp_ns, 1000000025)
                self.assertEqual(result.source_points, 4)
                self.assertFalse(result.sampled)

    def test_bounded_sampling_before_copy(self):
        result = decode_cloud(fixture(), max_points=2)
        np.testing.assert_array_equal(result.xyz, [[1, 2, 3], [7, 8, 9]])
        self.assertTrue(result.sampled)

    def test_float64_coordinates(self):
        msg = fixture()
        msg.width, msg.height, msg.point_step, msg.row_step = 1, 1, 24, 24
        msg.fields = [N(name=name, offset=i*8, datatype=8, count=1) for i, name in enumerate('xyz')]
        msg.data = struct.pack('<ddd', 1.123456789, -2.0, 3.0)
        np.testing.assert_array_equal(decode_cloud(msg).xyz, [[1.123456789, -2., 3.]])

    def test_bad_payload_rejected(self):
        for defect in ('truncated', 'row', 'offset', 'count', 'missing', 'duplicate', 'type'):
            msg = fixture()
            if defect == 'truncated': msg.data = msg.data[:55]
            if defect == 'row': msg.row_step = 20
            if defect == 'offset': msg.fields[0].offset = 15
            if defect == 'count': msg.fields[0].count = 2
            if defect == 'missing': msg.fields = msg.fields[1:]
            if defect == 'duplicate': msg.fields.append(msg.fields[0])
            if defect == 'type': msg.fields[0].datatype = 6
            with self.subTest(defect=defect), self.assertRaises(ValueError):
                decode_cloud(msg)

    def test_empty_reset_cloud(self):
        msg = fixture()
        msg.width, msg.height, msg.fields, msg.data = 0, 0, [], b''
        self.assertEqual(decode_cloud(msg).xyz.shape, (0, 3))

    def test_laser_range_and_angle(self):
        scan = N(angle_min=0., angle_increment=math.pi/2, range_min=.1, range_max=10.,
                 ranges=[1., 2., math.inf, math.nan, .01, 11.])
        np.testing.assert_allclose(decode_scan(scan), [[1., 0.], [0., 2.]], atol=1e-15)


if __name__ == '__main__':
    unittest.main()
