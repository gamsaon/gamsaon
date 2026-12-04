"""Classify short braking intervals from road parallax relative to a distant scene."""

from math import cos, isfinite, sin, tan

import cv2
import numpy as np

from .ego import wrap
from .optical_geometry import ground_points, track_pixels


def _stratified_tracks(before, after, camera, horizon):
    gray = cv2.cvtColor(before, cv2.COLOR_BGR2GRAY)
    current = cv2.cvtColor(after, cv2.COLOR_BGR2GRAY)
    height, width = gray.shape
    # Sample the upper scene and several depression angles independently. A
    # single global corner quota tends to be exhausted by one distant building.
    rows = np.clip([.05*height, horizon-.012*camera.fy, horizon+.038*camera.fy,
                    horizon+.13*camera.fy, horizon+.30*camera.fy, .94*height], 0, height).astype(int)
    columns = np.linspace(.025*width, .975*width, 6).astype(int)
    corners = []
    for y0, y1 in zip(rows, rows[1:]):
        for x0, x1 in zip(columns, columns[1:]):
            if min(y1-y0, x1-x0) < 6:
                continue
            points = cv2.goodFeaturesToTrack(gray[y0:y1, x0:x1], 7, .012, max(3., .025*camera.fx))
            if points is not None:
                corners.append(points + np.float32([x0, y0]))
    if not corners:
        return np.empty((0, 2)), np.empty((0, 2))
    return track_pixels(gray, current, np.concatenate(corners), (19, 19))


def _bearings(camera, pixels):
    directions = np.column_stack(((pixels[:, 0]-camera.cx)/camera.fx,
                                  (pixels[:, 1]-camera.cy)/camera.fy, np.ones(len(pixels))))
    return directions / np.linalg.norm(directions, axis=1, keepdims=True)


def _remove_rotation(camera, a, b, far):
    # Fit a common rotation to the upper bearings. Angular changes shared by
    # the near and distant scene occur when the chassis pitches, rolls or yaws.
    ray_a, ray_b = _bearings(camera, a), _bearings(camera, b)
    keep = far.copy()
    angular_pixel = camera.fx / 160.  # Pixel thresholds at 90° FOV and 320 px width.
    for _ in range(3):
        if keep.sum() < 6 or np.ptp(a[keep, 0]) < .17*camera.width:
            return None
        u, _, vt = np.linalg.svd(ray_a[keep].T @ ray_b[keep])
        rotation = (u * [1., 1., np.linalg.det(u @ vt)]) @ vt
        rotated = ray_a @ rotation
        if np.trace(rotation) < 1+2*cos(.06) or (rotated[:, 2] <= 0).any():
            return None
        predicted = rotated[:, :2] / rotated[:, 2, None] * [camera.fx, camera.fy] + [camera.cx, camera.cy]
        flow = (b - predicted) / angular_pixel
        residual = np.linalg.norm(flow, axis=1)
        keep = far & (residual <= max(.5, 1.3*np.percentile(residual[far], 75)))
    if np.median(residual[far]) > 1.15:
        return None

    return predicted, flow, residual


def _road_patch(image, pixels, radius):
    """Keep a feature next to visible, unsaturated neutral pavement or AvSim's red pavement."""
    xy = np.rint(pixels).astype(int)
    offsets = np.array([[-1, -1], [-1, 0], [-1, 1], [0, -1], [0, 0],
                        [0, 1], [1, -1], [1, 0], [1, 1]]) * radius
    samples = xy[:, None, :] + offsets
    pixels = image[np.clip(samples[..., 1], 0, image.shape[0]-1),
                   np.clip(samples[..., 0], 0, image.shape[1]-1)].astype(np.int16)
    blue, green, red = pixels[..., 0], pixels[..., 1], pixels[..., 2]
    neutral = (pixels.max(axis=2) - pixels.min(axis=2) <= 38) & (pixels.max(axis=2) < 180)
    red_road = (red > 1.45*blue) & (red > 1.45*green) & (red > 65)
    return np.count_nonzero((neutral | red_road) & (pixels.max(axis=2) > 22), axis=1) >= 3


def _front_evidence(before, after, camera):
    horizon = camera.cy - camera.fy*tan(camera.pitch_rad)
    a, b = _stratified_tracks(before, after, camera, horizon)
    far = (a[:, 1] < horizon-.025*camera.fy) & (b[:, 1] < horizon)
    stats = dict(state="unknown", far_tracks=int(far.sum()), road_tracks=0)
    if far.sum() < 8:
        return stats
    compensated = _remove_rotation(camera, a, b, far)
    if compensated is None:
        return stats
    predicted, _, residual = compensated
    old, valid_old = ground_points(camera, predicted, 12.)
    new, valid_new = ground_points(camera, b, 12.)
    radius = max(2, round(camera.fx*.025))
    road = (valid_old & valid_new & (old[:, 0] > 2.8) & (new[:, 0] > 2.8)
            & (abs(old[:, 1]) < 2.4) & (abs(new[:, 1]) < 2.4)
            & _road_patch(before, a, radius) & _road_patch(after, b, radius))
    stats["road_tracks"] = count = int(road.sum())
    if count < 12:
        return stats
    x, y = old[road].T
    left, right = y > .25, y < -.25
    if min(left.sum(), right.sum()) < 3 or np.percentile(x, 85)-np.percentile(x, 15) < 1.:
        return stats
    # Translation of fixed road points should agree on both sides, across
    # different ranges; a single vehicle, shadow edge or pitching body often does not.
    dx, dy = (old[road] - new[road]).T
    distance = float(np.median(dx))
    supported = (abs(dx-distance) <= max(.07, .28*abs(distance))) & (abs(dy) <= max(.05, .22*abs(distance)))
    stats.update(apparent_forward_m=round(distance, 3), supporting_tracks=int(supported.sum()))
    if (distance >= .09 and supported.mean() >= .70 and np.median(residual[road]) >= .80
            and min(np.count_nonzero(left & supported), np.count_nonzero(right & supported)) >= 3):
        stats["state"] = "moving"
    else:
        # Long stripes parallel to travel can show almost no optical motion
        # while buildings or other edges across the frame still move. A single
        # camera must also see a settled *scene* to veto inertial motion.
        scene_flow = np.linalg.norm(b-a, axis=1)/(camera.fx/160.)
        stats["scene_flow_p85_px_at_320"] = round(float(np.percentile(scene_flow, 85)), 3)
        if (np.percentile(np.hypot(dx, dy), 75) < .045 and np.percentile(residual[road], 75) < .60
                and stats["scene_flow_p85_px_at_320"] < .55):
            stats["state"] = "stationary"
    return stats


def _side_evidence(before, after, camera):
    horizon = camera.cy-camera.fy*tan(camera.pitch_rad)
    a, b = _stratified_tracks(before, after, camera, horizon)
    far = (a[:, 1] < horizon-.012*camera.fy) & (b[:, 1] < horizon+.02*camera.fy)
    near = (a[:, 1] > horizon+.055*camera.fy) & (b[:, 1] > horizon+.05*camera.fy)
    stats = dict(state="unknown", near_tracks=int(near.sum()), far_tracks=int(far.sum()))
    if far.sum() < 8 or near.sum() < 12 or np.ptp(a[near, 0]) < .35*camera.width:
        return stats

    compensated = _remove_rotation(camera, a, b, far)
    if compensated is None:
        return stats
    _, flow, residual = compensated
    angular_pixel = camera.fx / 160.

    # Forward translation moves static landmarks in opposite horizontal
    # directions in the left and right views. Require support across the image.
    forward = -np.sign(sin(camera.yaw_rad))*flow[near, 0]
    cells = np.floor(5*a[near, 0]/camera.width).astype(int)
    supported = sum(np.count_nonzero(cells == i) >= 3 and np.median(forward[cells == i]) > 1.
                    for i in range(5))
    shift = float(np.median(forward))
    stats.update(forward_parallax_mrad=round(1000*shift/160., 2), supporting_columns=int(supported))
    if (supported >= 3 and shift >= 1.15 and np.mean(forward > .75) >= .65
            and np.median(abs(flow[near, 1])) <= max(.7, .4*shift)):
        stats["state"] = "moving"
    elif (np.percentile(residual[near], 70) <= .60
          and np.median(np.linalg.norm((b-a)[near], axis=1))/angular_pixel < .55):
        stats["state"] = "stationary"
    return stats


class BrakingVision:
    """Retain a reference during cruising; track features only inside a brake episode."""

    def __init__(self, max_skew_s=.020, *, front_ground=False):
        if not 0 < max_skew_s < .05:
            raise ValueError("Side-camera skew must be below 50 ms")
        self.front_ground = bool(front_ground)
        self.max_skew_s = max_skew_s
        self.reset()

    def reset(self):
        self.epoch = None
        self.reference = None
        self.latest = None

    def update(self, views, stamps, *, epoch, active, yaw, not_before=None):
        """Use native camera exposures; each verdict covers their common time interval."""
        result = dict(state="unknown", reason="missing_sides", start_stamp=None, end_stamp=None)
        if self.epoch != epoch:
            self.reset()
            self.epoch = epoch
        front_only = self.front_ground and len(views) == len(stamps) == 1
        if not front_only and (len(views) != 3 or len(stamps) != 3):
            self.reference = None
            return result
        selected = tuple(views if front_only else views[1:])
        result["source"] = "front_ground" if front_only else "side_pair"
        if (not all(isfinite(t) for t in stamps) or max(stamps)-min(stamps) > self.max_skew_s
                or yaw is None or not isfinite(yaw)):
            self.reference = None
            result["reason"] = "unsynchronized"
            return result
        for sign, (image, camera) in zip((0,) if front_only else (1, -1), selected):
            if (image is None or camera is None or getattr(image, "shape", None) != (camera.height, camera.width, 3)
                    or image.dtype != np.uint8 or min(camera.fx, camera.fy) <= 0
                    or not all(isfinite(v) for v in (camera.fx, camera.fy, camera.cx, camera.cy,
                                                       camera.pitch_rad, camera.yaw_rad))
                    or not isfinite(camera.height_m) or camera.height_m <= 0.
                    or (abs(camera.yaw_rad) > .10 if front_only else sign*sin(camera.yaw_rad) < .9)):
                self.reference = None
                result["reason"] = "front_calibration" if front_only else "side_calibration"
                return result
        times = tuple(stamps if front_only else stamps[1:])
        if self.latest is not None and len(times) != len(self.latest):
            self.reference = self.latest = None
        if self.latest is not None and any(t <= last for t, last in zip(times, self.latest)):
            result["reason"] = "repeated_exposure"
            return result
        self.latest = times
        old = self.reference
        current = (times, selected, yaw)
        if not active or old is None:
            self.reference = current
            result["reason"] = "collecting" if active else "inactive"
            return result

        previous_times, previous_views, previous_yaw = old
        start, end = max(previous_times), min(times)
        if not_before is not None and (not isfinite(not_before) or min(previous_times) < not_before):
            self.reference = current
            result["reason"] = "before_braking"
            return result
        if any(view[1] != prev[1] for view, prev in zip(selected, previous_views)):
            self.reference = current
            result["reason"] = "changed_camera"
            return result
        if max(t-prev for t, prev in zip(times, previous_times)) > .45:
            self.reference = current
            result["reason"] = "exposure_gap"
            return result
        if end-start < .10:
            result["reason"] = "short_interval"
            return result
        self.reference = current
        result.update(start_stamp=float(start), end_stamp=float(end))
        if abs(wrap(yaw-previous_yaw)) > .035:
            result["reason"] = "turning"
            return result

        if front_only:
            front = _front_evidence(previous_views[0][0], selected[0][0], selected[0][1])
            state = front["state"]
            result.update(front=front, reason="front_ground" if state != "unknown" else "insufficient_ground")
        else:
            left, right = [_side_evidence(prev[0], view[0], view[1]) for prev, view in zip(previous_views, selected)]
            state = left["state"] if left["state"] == right["state"] else "unknown"
            result.update(left=left, right=right, reason="both_sides" if state != "unknown" else "insufficient_agreement")
        if state == "unknown" and end-start < .20:
            # Small displacements can need a longer baseline at the native camera rate.
            self.reference = old
        result["state"] = state
        return result
