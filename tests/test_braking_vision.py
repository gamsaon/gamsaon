from math import radians

import cv2
import numpy as np
import pytest

from avsim_odometry.braking_vision import BrakingVision
from avsim_odometry.contracts import CameraModel


def scene():
    rng = np.random.default_rng(151)
    return cv2.GaussianBlur(rng.integers(0, 256, (240, 320, 3), np.uint8), (3, 3), 0)


def bundle(left, right):
    views = [(None, None)]
    for pixels, sign in ((left, 1), (right, -1)):
        views.append((pixels, CameraModel(160., 160., 160., 120., 320, 240, 1.525,
                                         radians(5.), 0., .95*sign, sign*radians(90.))))
    return views


def observe(estimator, views, t, *, active=True, epoch=1, yaw=0., **kwargs):
    return estimator.update(views, (t, t-.002, t-.006), epoch=epoch, active=active, yaw=yaw, **kwargs)


def shift_near(image, dx):
    moved = image.copy()
    moved[113:] = np.roll(moved[113:], dx, axis=1)
    return moved


def test_opposite_side_parallax_and_a_single_moving_object():
    image = scene()
    base = bundle(image, image)
    estimator = BrakingVision()
    observe(estimator, base, 1., active=False)
    result = observe(estimator, bundle(shift_near(image, -5), shift_near(image, 6)), 1.2)
    assert result["state"] == "moving"
    assert result["start_stamp"] == pytest.approx(.998)
    assert result["end_stamp"] == pytest.approx(1.194)

    observe(estimator, base, 2., active=False)
    assert observe(estimator, bundle(image, shift_near(image, 6)), 2.2)["state"] == "unknown"
    observe(estimator, base, 3., active=False)
    assert observe(estimator, base, 3.2)["state"] == "stationary"


def test_rotation_and_a_textureless_road_do_not_report_travel():
    image = scene()
    camera = np.array([[160., 0., 160.], [0., 160., 120.], [0., 0., 1.]])
    rotation, _ = cv2.Rodrigues(np.array([.012, -.006, .015]))
    warped = cv2.warpPerspective(image, camera @ rotation @ np.linalg.inv(camera), (320, 240),
                                 borderMode=cv2.BORDER_REFLECT)
    estimator = BrakingVision()
    observe(estimator, bundle(image, image), 2., active=False)
    assert observe(estimator, bundle(warped, warped), 2.2)["state"] != "moving"
    flat = np.zeros_like(image)
    observe(estimator, bundle(flat, flat), 3., active=False)
    assert observe(estimator, bundle(flat, flat), 3.2)["state"] == "unknown"


def test_brake_onset_skew_turn_gap_repeated_and_missing_side():
    image = scene()
    sides = bundle(image, image)
    estimator = BrakingVision()
    observe(estimator, sides, 1., active=False)
    # Only the left image was exposed on or after the start of braking.
    assert observe(estimator, sides, 1.2, not_before=.996)["reason"] == "before_braking"
    assert observe(estimator, sides, 1.25)["reason"] == "short_interval"
    assert observe(estimator, sides, 1.3)["reason"] == "short_interval"
    assert observe(estimator, sides, 1.35)["state"] == "stationary"
    assert observe(estimator, sides, 1.35)["reason"] == "repeated_exposure"
    assert observe(estimator, sides, 1.6, yaw=.05)["reason"] == "turning"
    assert observe(estimator, sides, 2.2)["reason"] == "exposure_gap"
    assert estimator.update(sides, (2.4, 2.39, 2.37), epoch=1, active=True, yaw=0.)["reason"] == "unsynchronized"
    assert observe(estimator, sides[:1], 2.5)["reason"] == "missing_sides"
    assert observe(estimator, sides, 2.6)["reason"] == "collecting"
    assert observe(estimator, sides, .2, epoch=2)["reason"] == "collecting"


def test_front_ground_motion_needs_distributed_road_parallax_and_enabled_profile():
    from avsim_odometry.optical_geometry import ground_to_image, ground_points

    camera = CameraModel(160., 160., 160., 120., 320, 240, 1.52, radians(4.4), 1.4)
    image = scene()
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    image = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    u, v = np.meshgrid(np.arange(camera.width), np.arange(camera.height))
    xy, visible = ground_points(camera, np.column_stack((u.ravel(), v.ravel())), 25.)
    x, y = xy[visible].T
    old_u, old_v = ground_to_image(camera, x+.30, y)
    source_u, source_v = u.astype(np.float32), v.astype(np.float32)
    source_u.flat[np.flatnonzero(visible)] = old_u
    source_v.flat[np.flatnonzero(visible)] = old_v
    advanced = cv2.remap(image, source_u, source_v, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
    track = BrakingVision(front_ground=True)

    def sample(im, stamp, active=True):
        return track.update(((im, camera),), (stamp,), active=active, epoch=1, yaw=0., not_before=1.)

    assert sample(image, 1., False)["reason"] == "inactive"
    result = sample(advanced, 1.2)
    assert result["source"] == "front_ground" and result["state"] == "moving"
    assert result["front"]["apparent_forward_m"] == pytest.approx(.30, abs=.04)
    assert sample(advanced, 1.4)["state"] == "stationary"
    # One moving patch on an otherwise stationary scene does not confirm travel.
    patch = image.copy()
    patch[140:, :140] = advanced[140:, :140]
    sample(image, 2., False)
    assert sample(patch, 2.2)["state"] != "moving"
    # Longitudinal stripes in the driver's lane can stay fixed in the image
    # despite visibly moving side scenery. Never veto the IMU from those alone.
    roadside = image.copy()
    roadside[:, :75] = np.roll(image[:, :75], 5, axis=1)
    roadside[:, -75:] = np.roll(image[:, -75:], -5, axis=1)
    sample(image, 2.5, False)
    assert sample(roadside, 2.7)["state"] == "unknown"
    blank = np.zeros_like(image)
    sample(blank, 3., False)
    assert sample(blank, 3.2)["state"] == "unknown"
    baseline = BrakingVision()
    assert baseline.update(((image, camera),), (1.,), active=True, epoch=0, yaw=0.)["reason"] == "missing_sides"


def test_front_ground_whole_image_rotation_and_rig_switch():
    camera = CameraModel(160., 160., 160., 120., 320, 240, 1.52, radians(4.4), 1.4)
    image = scene()
    matrix = np.array([[160., 0., 160.], [0., 160., 120.], [0., 0., 1.]])
    rotation, _ = cv2.Rodrigues(np.array([.025, -.006, .008]))
    rotated = cv2.warpPerspective(image, matrix @ rotation @ np.linalg.inv(matrix),
                                  (320, 240), borderMode=cv2.BORDER_REFLECT)
    track = BrakingVision(front_ground=True)
    track.update(((image, camera),), (1.,), active=False, epoch=1, yaw=0.)
    result = track.update(((rotated, camera),), (1.2,), active=True, epoch=1, yaw=0.)
    assert result["state"] != "moving"
    assert observe(track, bundle(image, image), 1.4)["reason"] == "collecting"
    assert track.update(((image, camera),), (1.55,), active=True, epoch=1, yaw=0.)["reason"] == "collecting"
