"""Ground-ray intersections and bidirectional image tracks used for braking evidence."""
from math import cos, sin

import cv2
import numpy as np

from .contracts import CameraModel


def ground_points(camera, pixels, max_forward_m=17.):
    """Intersect image rays with the road and express them at the vehicle centre."""
    u, v = np.asarray(pixels).T
    c, s = cos(camera.pitch_rad), sin(camera.pitch_rad)
    up = (camera.cy-v)/camera.fy
    down = s-c*up
    with np.errstate(invalid="ignore", divide="ignore"):
        scale = camera.height_m/down
        forward = scale*(c+s*up)
        left = scale*(camera.cx-u)/camera.fx
        a, b = cos(camera.yaw_rad), sin(camera.yaw_rad)
        x = camera.camera_x_m + a*forward-b*left
        y = camera.camera_y_m + b*forward+a*left
    return np.column_stack((x, y)), (down > 0.) & (forward >= 1.45) & (forward <= max_forward_m)


def track_pixels(before, after, points, window):
    """Keep points that track consistently in both directions."""
    if not len(points):
        return np.empty((0, 2)), np.empty((0, 2))
    flow, found, _ = cv2.calcOpticalFlowPyrLK(before, after, points, None, winSize=window, maxLevel=3)
    if flow is None:
        return np.empty((0, 2)), np.empty((0, 2))
    valid = found.ravel().astype(bool) & np.isfinite(flow).all(axis=(1, 2))
    points, flow = points[valid], flow[valid]
    if not len(points):
        return np.empty((0, 2)), np.empty((0, 2))
    back, matched, _ = cv2.calcOpticalFlowPyrLK(after, before, flow, None, winSize=window, maxLevel=3)
    if back is None:
        return np.empty((0, 2)), np.empty((0, 2))
    pixels = flow[:, 0]
    height, width = after.shape
    inside = ((pixels[:, 0] >= 2.) & (pixels[:, 0] < width-2.) &
              (pixels[:, 1] >= 2.) & (pixels[:, 1] < .97*height))
    good = matched.ravel().astype(bool) & (np.linalg.norm(back-points, axis=2).ravel() < .9) & inside
    return points[good, 0], pixels[good]


def ground_to_image(camera: CameraModel, xs, ys):
    """Project ground-plane coordinates back into the unscaled frame."""
    c, s = cos(camera.pitch_rad), sin(camera.pitch_rad)
    dx = np.asarray(xs) - camera.camera_x_m
    dy = np.asarray(ys) - camera.camera_y_m
    a, b = cos(camera.yaw_rad), sin(camera.yaw_rad)
    front = a * dx + b * dy
    left = -b * dx + a * dy
    forward = c * front + s * camera.height_m
    up = s * front - c * camera.height_m
    with np.errstate(divide="ignore", invalid="ignore"):
        u = camera.cx - camera.fx * left / forward
        v = camera.cy - camera.fy * up / forward
    return u, v
