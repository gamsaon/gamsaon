"""Pure beam geometry checks: no ROS nodes or hardware commands."""
import copy
import math
import unittest

import numpy as np

from airbot_lidar.lidar_scan_filter import filter_ranges, normalize_scan_filter


def pose(pitch=0., xyz=(0., 0., 0.), sign=1.):
    a = math.radians(pitch) / 2.
    return (list(xyz), [0., sign * math.sin(a), 0., sign * math.cos(a)])


def apply(ranges, config=None, angle_min=0., increment=.01,
          start=None, end=None, low=.06, high=2.):
    return filter_ranges(ranges, angle_min, increment, low, high, config,
                         start_pose=start, end_pose=end)


class ScanFilterTests(unittest.TestCase):
    def test_old_config_is_range_only_without_poses(self):
        values = [math.nan, math.inf, -math.inf, .05, .06, 1., 2., 2.1]
        result, stats = apply(values)
        self.assertEqual(result[4:7], [.06, 1., 2.])
        self.assertEqual(stats['range_rejected'], 5)
        self.assertEqual(stats['kept_rays'], 3)
        self.assertFalse(normalize_scan_filter(None)['enabled'])
        result_disabled, _ = apply(values, {'enabled': False, 'floor_z_m': 0., 'max_height_above_floor_m': .1})
        self.assertEqual(result, result_disabled)

    def test_forward_45_is_181_of_1081_with_unchanged_indices(self):
        ranges = [1.] * 1081
        config = {'enabled': True}
        initial_ranges, initial_config = ranges[:], copy.deepcopy(config)
        result, stats = apply(ranges, config, math.radians(-135.), math.radians(.25), pose(50), pose(50))
        selected = np.flatnonzero(np.isfinite(result))
        np.testing.assert_array_equal(selected, np.arange(450, 631))
        self.assertEqual(len(result), 1081)
        self.assertEqual(stats['kept_rays'], 181)
        self.assertEqual(stats['angle_rejected'], 900)
        self.assertEqual(stats['direction_rejected'], 0)
        self.assertEqual(ranges, initial_ranges)
        self.assertEqual(config, initial_config)

    def test_negative_increment_and_wrapped_center(self):
        config = {'enabled': True, 'downward_only': False, 'center_angle_deg': 180., 'width_deg': 30.}
        forward, _ = apply([1.] * 9, config, math.radians(160.), math.radians(5.))
        reverse, _ = apply([1.] * 9, config, math.radians(200.), math.radians(-5.))
        np.testing.assert_array_equal(np.isfinite(forward), np.isfinite(reverse)[::-1])
        self.assertEqual(np.flatnonzero(np.isfinite(forward)).tolist(), list(range(1, 8)))
        wrapped, _ = apply([1.] * 9, config, math.radians(-200.), math.radians(5.))
        self.assertEqual(forward, wrapped)

    def test_direction_is_independent_of_translation(self):
        cfg = {'enabled': True}
        for xyz in [(0., 0., 0.), (12., -7., 100.)]:
            down, d = apply([1.] * 3, cfg, -.1, .1, pose(50, xyz), pose(50, xyz))
            up, u = apply([1.] * 3, cfg, -.1, .1, pose(-50, xyz), pose(-50, xyz))
            horizontal, h = apply([1.] * 3, cfg, -.1, .1, pose(0, xyz), pose(0, xyz))
            self.assertEqual(d['kept_rays'], 3)
            self.assertEqual(u['direction_rejected'], 3)
            self.assertEqual(h['direction_rejected'], 3)
            self.assertTrue(all(math.isinf(x) for x in up + horizontal))

    def test_floor_height_band_includes_floor_and_box_top(self):
        cfg = {'enabled': True, 'floor_z_m': 0., 'max_height_above_floor_m': .05,
               'floor_tolerance_m': .02}
        # Sensor 1m high, looking straight down. Beam endpoints are
        # z=[-.03,-.02,0,.05,.06], with all beams within the front sector.
        angles = np.arange(5) * 1e-5
        ranges = (1. - np.array([-.03, -.02, 0., .05, .06])) / np.cos(angles)
        result, stats = apply(ranges, cfg, 0., 1e-5, pose(90, (0., 0., 1.)), pose(90, (0., 0., 1.)))
        self.assertEqual(np.flatnonzero(np.isfinite(result)).tolist(), [1, 2, 3])
        self.assertEqual(stats['height_rejected'], 2)

    def test_floor_lower_bound_without_assumed_object_height(self):
        cfg = {'enabled': True, 'floor_z_m': .02, 'floor_tolerance_m': .02}
        normalized = normalize_scan_filter(cfg)
        self.assertIsNone(normalized['max_height_above_floor_m'])
        # Lower bound is 0m, while tops at .07 and .9m must not be cut off
        # by an invented maximum object height.
        angles = np.arange(4) * 1e-5
        ranges = (1. - np.array([-.01, 0., .07, .9])) / np.cos(angles)
        result, stats = apply(ranges, cfg, 0., 1e-5, pose(90, (0., 0., 1.)), pose(90, (0., 0., 1.)))
        self.assertEqual(np.flatnonzero(np.isfinite(result)).tolist(), [1, 2, 3])
        self.assertEqual(stats['height_rejected'], 1)

    def test_moving_pose_uses_each_original_beam_time(self):
        cfg = {'enabled': True, 'downward_only': False, 'width_deg': 360.,
               'floor_z_m': -.05, 'max_height_above_floor_m': .15, 'floor_tolerance_m': 0.}
        # Z endpoints: 0, .5 - sin(45)*cos(10) ~= -.1964, 1-cos(20) ~= .0603.
        result, stats = apply([1., 1., 1.], cfg, 0., math.radians(10), pose(0), pose(90, (0., 0., 1.)))
        self.assertEqual(np.flatnonzero(np.isfinite(result)).tolist(), [0, 2])
        self.assertEqual(stats['height_rejected'], 1)
        # Only middle beam selected: it must retain t=0.5 after masking.
        cfg.update(center_angle_deg=10., width_deg=1., floor_z_m=-.20,
                   max_height_above_floor_m=.01)
        result, stats = apply([1., 1., 1.], cfg, 0., math.radians(10), pose(0), pose(90, (0., 0., 1.)))
        self.assertEqual(np.flatnonzero(np.isfinite(result)).tolist(), [1])
        self.assertEqual(stats['angle_rejected'], 2)

    def test_quaternion_shortest_arc_sign_and_normalization(self):
        cfg = {'enabled': True}
        regular, _ = apply([1.] * 5, cfg, -.2, .1, pose(40), pose(60))
        antipodal, _ = apply([1.] * 5, cfg, -.2, .1, pose(40, sign=3), pose(60, sign=-2))
        self.assertEqual(regular, antipodal)
        same, stats = apply([1.] * 5, cfg, -.2, .1, pose(50), pose(50, sign=-1))
        self.assertEqual(stats['kept_rays'], 5)

    def test_empty_single_and_no_retained_scan(self):
        result, stats = apply([], increment=0.)
        self.assertEqual(result, [])
        self.assertEqual(sum(stats.values()), 0)
        result, stats = apply([1.], {'enabled': True}, increment=0., start=pose(50), end=pose(-50))
        self.assertEqual(stats['kept_rays'], 1)  # one beam is at start time
        result, stats = apply([1., math.nan], {'enabled': True}, angle_min=2., start=pose(50), end=pose(50))
        self.assertEqual(stats['angle_rejected'], 1)
        self.assertEqual(stats['range_rejected'], 1)
        self.assertEqual(stats['kept_rays'], 0)
        self.assertEqual(stats['input_rays'], sum(stats[k] for k in ('range_rejected', 'angle_rejected', 'direction_rejected', 'height_rejected', 'kept_rays')))

    def test_invalid_settings_are_rejected(self):
        cases = [False, [], {'enabled': 1}, {'downward_only': 1},
                 {'width_deg': 0}, {'width_deg': 361}, {'width_deg': True},
                 {'center_angle_deg': math.nan}, {'floor_tolerance_m': -.01},
                 {'max_height_above_floor_m': .05}, {'floor_z_m': True},
                 {'floor_z_m': False, 'max_height_above_floor_m': .05},
                 {'floor_z_m': 0., 'max_height_above_floor_m': 0.},
                 {'floor_z_m': math.inf, 'max_height_above_floor_m': .05}]
        for value in cases:
            with self.subTest(value=value), self.assertRaises(ValueError):
                normalize_scan_filter(value)

    def test_invalid_scan_and_transform_are_rejected(self):
        cases = [dict(angle_min=math.nan), dict(increment=math.inf), dict(increment=0.),
                 dict(low=True), dict(low=-1.), dict(low=2., high=1.), dict(high=math.inf)]
        for kwargs in cases:
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                apply([1., 1.], **kwargs)
        for ranges in [[[1.]], ['1.'], [True]]:
            with self.subTest(ranges=ranges), self.assertRaises(ValueError):
                apply(ranges)
        for transform in [None, ([0., 0.], [0., 0., 0., 1.]),
                          ([0., 0., math.inf], [0., 0., 0., 1.]),
                          ([0., 0., 0.], [0., 0., 0., 0.]),
                          ([0., 0., 0.], [0., 0., math.nan, 1.])]:
            with self.subTest(transform=transform), self.assertRaises(ValueError):
                apply([1.], {'enabled': True}, start=transform, end=pose(50))


if __name__ == '__main__':
    unittest.main(verbosity=2)
