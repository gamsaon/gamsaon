"""Beam-preserving range/sector/height filters, independent of ROS.

The scan's array length and index-to-time mapping never change.  Invalid or
excluded measurements become infinity.  Poses are (xyz, quaternion_xyzw) at
first/last beam time; interpolation matches a shortest-arc deskew model.
"""
import math
from numbers import Real

import numpy as np


def _number(value, name):
    if isinstance(value, (bool, np.bool_)) or not isinstance(value, Real):
        raise ValueError(name + ' must be a finite number')
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(name + ' must be a finite number')
    return value


def _boolean(value, name):
    if not isinstance(value, bool):
        raise ValueError(name + ' must be boolean')
    return value


def normalize_scan_filter(value):
    """Validate optional YAML filter settings; absent settings stay disabled."""
    if value is None:
        value = {}
    if not isinstance(value, dict):
        raise ValueError('scan_filter must be a mapping')
    result = {
        'enabled': _boolean(value.get('enabled', False), 'enabled'),
        'center_angle_deg': _number(value.get('center_angle_deg', 0.), 'center_angle_deg'),
        'width_deg': _number(value.get('width_deg', 45.), 'width_deg'),
        'downward_only': _boolean(value.get('downward_only', True), 'downward_only'),
        'floor_z_m': value.get('floor_z_m'),
        'max_height_above_floor_m': value.get('max_height_above_floor_m'),
        'floor_tolerance_m': _number(value.get('floor_tolerance_m', .02), 'floor_tolerance_m'),
    }
    if not 0. < result['width_deg'] <= 360.:
        raise ValueError('width_deg must be greater than 0 and at most 360')
    if result['floor_tolerance_m'] < 0.:
        raise ValueError('floor_tolerance_m must be nonnegative')
    floor, height = result['floor_z_m'], result['max_height_above_floor_m']
    if floor is None and height is not None:
        raise ValueError('max_height_above_floor_m requires floor_z_m')
    if floor is not None:
        result['floor_z_m'] = _number(floor, 'floor_z_m')
        if not math.isfinite(result['floor_z_m'] - result['floor_tolerance_m']):
            raise ValueError('Floor lower bound must be finite')
        if height is not None:
            result['max_height_above_floor_m'] = _number(height, 'max_height_above_floor_m')
            if result['max_height_above_floor_m'] <= 0.:
                raise ValueError('max_height_above_floor_m must be positive')
            if not math.isfinite(result['floor_z_m'] + result['max_height_above_floor_m']):
                raise ValueError('Floor upper bound must be finite')
    return result


def _pose(value, name):
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise ValueError(name + ' must be (xyz, quaternion_xyzw)')
    vectors = []
    for item, size in zip(value, (3, 4)):
        raw = np.asarray(item)
        if raw.shape != (size,) or raw.dtype.kind not in 'fiu':
            raise ValueError(name + ' has an invalid pose vector')
        array = np.asarray(item, dtype=np.float64)
        if not np.isfinite(array).all():
            raise ValueError(name + ' must be finite')
        vectors.append(array)
    xyz, q = vectors
    scale = np.max(np.abs(q))
    if scale == 0.:
        raise ValueError(name + ' has a zero quaternion')
    q = q / scale
    q = q / np.linalg.norm(q)
    return xyz, q


def _interpolated_poses(start_pose, end_pose, fraction):
    start_xyz, start_q = _pose(start_pose, 'start_pose')
    end_xyz, end_q = _pose(end_pose, 'end_pose')
    dot = float(np.dot(start_q, end_q))
    if dot < 0.:
        end_q = -end_q
        dot = -dot
    dot = min(1., max(0., dot))
    if dot > .9995:
        quaternions = (1. - fraction[:, None]) * start_q + fraction[:, None] * end_q
    else:
        angle = math.acos(dot)
        quaternions = (
            np.sin((1. - fraction[:, None]) * angle) * start_q
            + np.sin(fraction[:, None] * angle) * end_q) / math.sin(angle)
    quaternions /= np.linalg.norm(quaternions, axis=1)[:, None]
    xyz = ((1. - fraction[:, None]) * start_xyz + fraction[:, None] * end_xyz)
    return xyz, quaternions


def filter_ranges(ranges, angle_min, angle_increment, range_min, range_max,
                  config, start_pose=None, end_pose=None):
    """Return filtered ranges and mutually exclusive rejection counts.

    With N beams, beam i uses fraction i/(N-1) between timestamped poses.
    A one-beam scan uses its first pose.  The filter does not modify any input.
    """
    config = normalize_scan_filter(config)
    raw = np.asarray(ranges)
    if raw.ndim != 1 or raw.dtype.kind not in 'fiu':
        raise ValueError('ranges must be a one-dimensional numeric sequence')
    values = np.asarray(ranges, dtype=np.float64)
    angle_min = _number(angle_min, 'angle_min')
    angle_increment = _number(angle_increment, 'angle_increment')
    range_min = _number(range_min, 'range_min')
    range_max = _number(range_max, 'range_max')
    if len(values) > 1 and angle_increment == 0.:
        raise ValueError('angle_increment must be nonzero for multiple beams')
    if range_min < 0. or range_max < range_min:
        raise ValueError('Invalid range limits')
    if len(values) and not math.isfinite(angle_min + (len(values) - 1) * angle_increment):
        raise ValueError('Scan beam angles must be finite')
    stats = dict(input_rays=len(values), range_rejected=0, angle_rejected=0,
                 direction_rejected=0, height_rejected=0, kept_rays=0)
    keep = np.isfinite(values) & (values >= range_min) & (values <= range_max)
    stats['range_rejected'] = int(np.count_nonzero(~keep))
    need_pose = config['enabled'] and (
        config['downward_only'] or config['floor_z_m'] is not None)
    if need_pose:
        # Check even empty scans so malformed calibration does not go unnoticed.
        _pose(start_pose, 'start_pose')
        _pose(end_pose, 'end_pose')
    if config['enabled'] and len(values):
        angles = angle_min + np.arange(len(values)) * angle_increment
        # Canonical wrapping keeps sectors crossing -pi/+pi contiguous.
        center = math.radians(config['center_angle_deg'] % 360.)
        delta = (angles - center + math.pi) % (2. * math.pi) - math.pi
        inside = np.abs(delta) <= math.radians(config['width_deg'] / 2.) + 1e-12
        stats['angle_rejected'] = int(np.count_nonzero(keep & ~inside))
        keep &= inside
        if need_pose:
            fraction = np.arange(len(values), dtype=float) / max(1, len(values) - 1)
            xyz, q = _interpolated_poses(start_pose, end_pose, fraction)
            rays = np.column_stack((np.cos(angles), np.sin(angles), np.zeros(len(values))))
            direction = rays + 2. * np.cross(q[:, :3], np.cross(q[:, :3], rays) + q[:, 3, None] * rays)
            if config['downward_only']:
                downward = direction[:, 2] < 0.
                stats['direction_rejected'] = int(np.count_nonzero(keep & ~downward))
                keep &= downward
            if config['floor_z_m'] is not None:
                # Work only on retained finite rays; inf * 0 must not make NaNs.
                accepted = np.flatnonzero(keep)
                height = xyz[accepted, 2] + values[accepted] * direction[accepted, 2]
                low = config['floor_z_m'] - config['floor_tolerance_m']
                inside_height = height >= low - 1e-12
                # Without an object-height limit, retain all points above the
                # floor band; downward_only still restricts ray direction.
                if config['max_height_above_floor_m'] is not None:
                    high = config['floor_z_m'] + config['max_height_above_floor_m']
                    inside_height &= height <= high + 1e-12
                rejected = accepted[~inside_height]
                stats['height_rejected'] = len(rejected)
                keep[rejected] = False
    stats['kept_rays'] = int(np.count_nonzero(keep))
    result = np.where(keep, values, math.inf)
    return result.tolist(), stats
