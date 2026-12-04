"""Bounded, ROS-independent decoding for sensor_msgs PointCloud2 and LaserScan."""
from dataclasses import dataclass
import math
import numpy as np


_TYPES = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}


@dataclass
class Cloud:
    xyz: np.ndarray
    frame: str
    stamp_ns: int
    source_points: int
    sampled: bool


def stamp_ns(stamp):
    return int(stamp.sec) * 1000000000 + int(stamp.nanosec)


def decode_cloud(msg, max_points=200000):
    """Sample before copying, respect organized row padding and payload endianness.

    max_points bounds memory used for copied coordinates. Unknown extra fields
    such as packed rgb are ignored. Nonfinite XYZ values are removed.
    """
    if max_points < 1:
        raise ValueError('max_points must be positive')
    width, height = int(msg.width), int(msg.height)
    total = width * height
    if width < 0 or height < 0:
        raise ValueError('Negative point-cloud dimensions')
    if total == 0:
        return Cloud(np.empty((0, 3), dtype=np.float64), msg.header.frame_id,
                     stamp_ns(msg.header.stamp), 0, False)
    point_step, row_step = int(msg.point_step), int(msg.row_step)
    if point_step <= 0 or row_step < width * point_step:
        raise ValueError('Invalid PointCloud2 strides')
    if len(msg.data) < (height - 1) * row_step + width * point_step:
        raise ValueError('Truncated PointCloud2 buffer')
    fields = {}
    for field in msg.fields:
        if field.name in ('x', 'y', 'z'):
            if field.name in fields:
                raise ValueError('Duplicate coordinate field: ' + field.name)
            fields[field.name] = field
    if set(fields) != {'x', 'y', 'z'}:
        raise ValueError('Point cloud needs x, y and z fields')
    formats, offsets = [], []
    byteorder = '>' if msg.is_bigendian else '<'
    for name in ('x', 'y', 'z'):
        field = fields[name]
        if field.count != 1 or field.datatype not in (7, 8):
            raise ValueError(name + ' must be a scalar FLOAT32/FLOAT64 field')
        dtype = np.dtype(byteorder + _TYPES[field.datatype])
        if field.offset < 0 or field.offset + dtype.itemsize > point_step:
            raise ValueError('Coordinate offset exceeds point_step')
        formats.append(dtype)
        offsets.append(field.offset)
    dtype = np.dtype({'names': ['x', 'y', 'z'], 'formats': formats,
                     'offsets': offsets, 'itemsize': point_step})
    view = np.ndarray((height, width), dtype=dtype, buffer=msg.data,
                      strides=(row_step, point_step))
    stride = max(1, math.ceil(total / max_points))
    indices = np.arange(0, total, stride, dtype=np.int64)
    selected = view[indices // width, indices % width]
    xyz = np.column_stack([selected[name] for name in ('x', 'y', 'z')]).astype(np.float64)
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    return Cloud(xyz, msg.header.frame_id, stamp_ns(msg.header.stamp), total, stride > 1)


def decode_scan(msg, max_points=10000):
    if max_points < 1:
        raise ValueError('max_points must be positive')
    if not all(math.isfinite(float(value)) for value in
               (msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)):
        raise ValueError('Invalid LaserScan angles/range bounds')
    if msg.range_min < 0 or msg.range_max < msg.range_min:
        raise ValueError('Invalid LaserScan range bounds')
    stride = max(1, math.ceil(len(msg.ranges) / max_points))
    indices = np.arange(0, len(msg.ranges), stride, dtype=np.int64)
    ranges = np.asarray(msg.ranges)[indices]
    valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
    angles = msg.angle_min + indices[valid] * msg.angle_increment
    return np.column_stack((ranges[valid] * np.cos(angles), ranges[valid] * np.sin(angles)))
