"""Synthetic geometry tests; no ROS, devices or robot motion are used."""
import json
import unittest

import numpy as np

from airbot_lidar.box_mapping import BoxConfig, analyze_boxes


def plane_grid(x_range, y_range, nx, ny, a=0., b=0., c=0., height=0.):
    x, y = np.meshgrid(np.linspace(*x_range, nx), np.linspace(*y_range, ny))
    # Height is perpendicular to the floor, while reported XY remains fixed XY.
    z = a*x + b*y + c + height*np.sqrt(1+a*a+b*b)
    return np.column_stack((x.ravel(), y.ravel(), z.ravel()))


class BoxMappingTests(unittest.TestCase):
    def test_tilted_floor_two_boxes_with_noise_and_outliers(self):
        rng = np.random.default_rng(2)
        floor = plane_grid((-.4, .4), (-.3, .3), 45, 40, a=.08, b=-.04, c=-.1)
        floor[:, 2] += rng.normal(0, .003, len(floor))
        left = plane_grid((-.25, -.10), (-.10, .04), 14, 14, a=.08, b=-.04, c=-.1, height=.12)
        right = plane_grid((.10, .27), (.03, .21), 15, 16, a=.08, b=-.04, c=-.1, height=.20)
        isolated = np.array([[.9, .9, .3], [-.8, .8, .4], [-.9, -.9, -.6]])
        result = analyze_boxes(np.vstack((floor, left, right, isolated)))
        self.assertEqual(len(result.boxes), 2, result.to_dict())
        np.testing.assert_allclose(result.floor_normal, np.array([-.08, .04, 1]) / np.linalg.norm([-.08, .04, 1]), atol=.003)
        np.testing.assert_allclose(result.boxes[0].center_xy, [-.175, -.03], atol=.001)
        np.testing.assert_allclose(result.boxes[1].center_xy, [.185, .12], atol=.001)
        np.testing.assert_allclose([box.height for box in result.boxes], [.12, .20], atol=.004)
        self.assertAlmostEqual(result.boxes[0].floor_z, .08*(-.175)-.04*(-.03)-.1, delta=.003)
        self.assertLess(result.floor_rms, .005)
        self.assertEqual([box.id for box in result.boxes], [1, 2])

    def test_dominant_box_top_does_not_replace_lower_floor(self):
        floor = plane_grid((-.5, .5), (-.5, .5), 24, 24, c=-.25)
        top = plane_grid((-.15, .15), (-.16, .16), 65, 65, c=-.25, height=.22)
        result = analyze_boxes(np.vstack((floor, top)))
        self.assertEqual(len(result.boxes), 1, result.message)
        self.assertAlmostEqual(result.floor_offset, .25, delta=.003)
        self.assertAlmostEqual(result.boxes[0].height, .22, delta=.003)

    def test_known_floor_handles_partial_top_without_inventing_full_size(self):
        partial = plane_grid((.20, .27), (-.14, -.09), 12, 10, c=.13)
        result = analyze_boxes(partial, BoxConfig(floor_z=-.07))
        self.assertEqual(len(result.boxes), 1)
        box = result.boxes[0]
        np.testing.assert_allclose(box.center_xy, [.235, -.115])
        np.testing.assert_allclose(box.size_xy, [.07, .05])
        self.assertAlmostEqual(box.height, .20)
        self.assertIsNone(result.floor_rms)
        encoded = json.dumps(result.to_dict(), allow_nan=False)
        self.assertIn('not_full_box_center', encoded)

    def test_only_flat_top_does_not_claim_object_above_unseen_floor(self):
        flat = plane_grid((-.3, .3), (-.3, .3), 25, 25, c=.23)
        result = analyze_boxes(flat)
        self.assertFalse(result.boxes)
        self.assertTrue(any('unseen floor' in warning for warning in result.warnings))

    def test_line_and_vertical_surface_are_not_supported_floor(self):
        t = np.linspace(-.4, .4, 200)
        line = np.column_stack((t, t, np.zeros(len(t))))
        line_result = analyze_boxes(line)
        self.assertIsNone(line_result.floor_normal)
        self.assertFalse(line_result.boxes)
        wall = plane_grid((-.3, .3), (-.3, .3), 25, 25)
        wall[:, [1, 2]] = wall[:, [2, 1]]
        wall_result = analyze_boxes(wall)
        self.assertIsNone(wall_result.floor_normal)
        self.assertIn('No supported floor', wall_result.message)

    def test_floor_band_stays_floor_when_minimum_height_is_lower(self):
        floor = plane_grid((-.3, .3), (-.3, .3), 30, 30)
        # Positive noise alone would form a broad false candidate if only the
        # smaller min_height threshold were used.
        rng = np.random.default_rng(17)
        floor[:, 2] = rng.uniform(.006, .0199, len(floor))
        result = analyze_boxes(floor, BoxConfig(floor_z=0., floor_tolerance=.02,
                                              min_height=.005))
        self.assertFalse(result.boxes)
        self.assertEqual(result.analyzed_points, len(floor))

    def test_empty_nonfinite_and_invalid_parameters(self):
        for points in ([], np.empty((0, 3)), [[np.nan, 0., 0.], [0., np.inf, 0.]]):
            result = analyze_boxes(points)
            self.assertFalse(result.boxes)
            self.assertEqual(result.analyzed_points, 0)
            json.dumps(result.to_dict(), allow_nan=False)
        for config in (BoxConfig(cluster_gap=0), BoxConfig(floor_z=float('nan')),
                       BoxConfig(max_height=.01), BoxConfig(min_points=1.2)):
            with self.assertRaises(ValueError):
                analyze_boxes([], config)
        with self.assertRaises(ValueError):
            analyze_boxes([[1, 2]])

    def test_touching_objects_merge_with_explicit_warning(self):
        left = plane_grid((-.1, 0.), (-.1, .1), 15, 25, height=.10)
        right = plane_grid((0., .1), (-.1, .1), 15, 25, height=.15)
        result = analyze_boxes(np.vstack((left, right)), BoxConfig(floor_z=0.))
        self.assertEqual(len(result.boxes), 1)
        self.assertTrue(any('merged' in warning for warning in result.warnings))

    def test_tiny_noise_rejected_and_analysis_size_bounded(self):
        floor = plane_grid((-.4, .4), (-.4, .4), 300, 300)
        result = analyze_boxes(floor, BoxConfig(max_analysis_points=4000))
        self.assertEqual(result.input_points, 90000)
        self.assertEqual(result.analyzed_points, 4000)
        self.assertTrue(result.sampled)
        self.assertFalse(result.boxes)
        noise = np.array([[.5, .5, .2], [.501, .501, .21], [.6, .6, .3]])
        result = analyze_boxes(noise, BoxConfig(floor_z=0))
        self.assertFalse(result.boxes)


if __name__ == '__main__':
    unittest.main()
