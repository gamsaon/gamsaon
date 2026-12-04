"""Floor-relative object candidates from an already transformed point cloud.

Input XYZ must already be in a fixed robot frame whose +Z points approximately
up. This module never applies robot or sensor transforms a second time. It uses
NumPy only, limits point/plane work, and does not infer hidden box surfaces.
"""
from dataclasses import asdict, dataclass, field
import math
from typing import Optional

import numpy as np


@dataclass(frozen=True)
class BoxConfig:
    floor_z: Optional[float] = None
    floor_tolerance: float = .02
    min_height: float = .04
    max_height: float = 1.0
    cluster_gap: float = .025
    min_points: int = 12
    min_extent: float = .02
    max_floor_tilt_deg: float = 15.
    max_analysis_points: int = 60000
    min_floor_points: int = 60
    min_floor_fraction: float = .06
    min_floor_extent: float = .10
    floor_sample_points: int = 6000
    plane_trials: int = 160


@dataclass
class BoxCandidate:
    id: int
    center_xy: tuple
    size_xy: tuple
    floor_z: float
    height: float
    min_xyz: tuple
    max_xyz: tuple
    point_count: int


@dataclass
class BoxAnalysis:
    boxes: list = field(default_factory=list)
    floor_normal: Optional[tuple] = None
    floor_offset: Optional[float] = None
    floor_rms: Optional[float] = None
    input_points: int = 0
    analyzed_points: int = 0
    sampled: bool = False
    message: str = ''
    warnings: list = field(default_factory=list)

    def to_dict(self):
        """JSON-safe values; frame/session/mount metadata belong to the caller."""
        values = asdict(self)
        values.update(
            position_definition='observed_xy_bounds_center_not_full_box_center',
            height_definition='95th_percentile_observed_distance_above_floor_m',
            plane_definition='normal_dot_xyz_plus_offset_equals_zero',
            clustering_definition='8_connected_xy_grid_cells',
            units='m',
        )
        return values


def _validate(config):
    for name in ('floor_tolerance', 'min_height', 'max_height', 'cluster_gap',
                 'min_extent', 'min_floor_extent'):
        value = getattr(config, name)
        if not math.isfinite(value) or value <= 0:
            raise ValueError(name + ' must be finite and positive')
    for name in ('min_points', 'max_analysis_points', 'min_floor_points',
                 'floor_sample_points', 'plane_trials'):
        value = getattr(config, name)
        if not isinstance(value, (int, np.integer)) or isinstance(value, bool) or value < 1:
            raise ValueError(name + ' must be a positive integer')
    if config.floor_z is not None and not math.isfinite(config.floor_z):
        raise ValueError('floor_z must be finite or None')
    if not 0 < config.max_floor_tilt_deg < 45:
        raise ValueError('max_floor_tilt_deg must be between 0 and 45')
    if not 0 < config.min_floor_fraction <= 1:
        raise ValueError('min_floor_fraction must be in (0, 1]')
    if config.max_height <= config.min_height:
        raise ValueError('max_height must exceed min_height')


def _distance(points, normal, offset):
    # Elementwise reduction avoids spawning large BLAS pools for small vectors.
    return np.sum(points * normal, axis=1) + offset


def _fit_plane(points):
    """Least-squares z=a*x+b*y+c, returned as unit upward normal + offset."""
    center = np.mean(points, axis=0)
    xy = points[:, :2] - center[:2]
    coefficients, _, rank, _ = np.linalg.lstsq(xy, points[:, 2] - center[2], rcond=None)
    if rank != 2:
        return None
    normal = np.array([-coefficients[0], -coefficients[1], 1.])
    normal /= np.linalg.norm(normal)
    return normal, float(-normal @ center)


def _supported_plane(points, normal, offset, config, required):
    distances = _distance(points, normal, offset)
    inside = np.abs(distances) <= config.floor_tolerance
    if np.count_nonzero(inside) < required:
        return None
    support = points[inside]
    # A line/single scan strip cannot reliably identify a floor plane.
    extents = np.percentile(support[:, :2], 95, axis=0) - np.percentile(support[:, :2], 5, axis=0)
    if np.min(extents) < config.min_floor_extent:
        return None
    centered = support[:, :2] - np.mean(support[:, :2], axis=0)
    covariance = centered.T @ centered / len(centered)
    if np.linalg.eigvalsh(covariance)[0] < (config.min_floor_extent / 8.) ** 2:
        return None
    # A box top often has genuine floor returns below it. Reject such planes.
    if np.count_nonzero(distances < -2 * config.floor_tolerance) > max(3, .08 * len(points)):
        return None
    return inside


def _estimate_floor(points, config):
    """Choose the lowest supported, near-horizontal plane, not the largest one."""
    if len(points) > config.floor_sample_points:
        indices = np.linspace(0, len(points) - 1, config.floor_sample_points, dtype=np.int64)
        sample = points[indices]
    else:
        sample = points
    required = max(config.min_floor_points, int(math.ceil(len(sample) * config.min_floor_fraction)))
    if len(sample) < max(3, required):
        return None
    min_normal_z = math.cos(math.radians(config.max_floor_tilt_deg))
    rng = np.random.default_rng(731)
    # Limit the count rather than thresholding a quantile: a densely sampled
    # perfectly flat box top otherwise ties at the cutoff and fills this pool.
    low_count = max(3, int(math.ceil(len(sample) * .3)))
    low_indices = np.argsort(sample[:, 2], kind='stable')[:low_count]
    all_indices = np.arange(len(sample))
    reference_xy = np.median(sample[:, :2], axis=0)
    hypotheses = []
    # The lower sample helps find a visible floor even when box tops dominate.
    for trial in range(config.plane_trials):
        pool = low_indices if trial % 2 == 0 and len(low_indices) >= 3 else all_indices
        triplet = sample[rng.choice(pool, 3, replace=False)]
        normal = np.cross(triplet[1] - triplet[0], triplet[2] - triplet[0])
        norm = np.linalg.norm(normal)
        if norm < 1e-9:
            continue
        normal /= norm
        if normal[2] < 0:
            normal = -normal
        if normal[2] < min_normal_z:
            continue
        offset = float(-normal @ triplet[0])
        inside = _supported_plane(sample, normal, offset, config, required)
        if inside is None:
            continue
        fitted = _fit_plane(sample[inside])
        if fitted is None:
            continue
        normal, offset = fitted
        if normal[2] < min_normal_z:
            continue
        inside = _supported_plane(sample, normal, offset, config, required)
        if inside is None:
            continue
        fitted = _fit_plane(sample[inside])
        if fitted is None:
            continue
        normal, offset = fitted
        if normal[2] < min_normal_z:
            continue
        height = float(-(normal[:2] @ reference_xy + offset) / normal[2])
        rms = float(np.sqrt(np.mean(_distance(sample[inside], normal, offset) ** 2)))
        hypotheses.append((height, -int(np.count_nonzero(inside)), rms, normal, offset))
    if not hypotheses:
        return None
    lowest = min(candidate[0] for candidate in hypotheses)
    # Equivalent low planes are ranked by support, avoiding a downward-biased
    # edge-of-tolerance fit. A distinctly higher box top stays excluded.
    candidates = [candidate for candidate in hypotheses
                  if candidate[0] <= lowest + config.floor_tolerance]
    best = min(candidates, key=lambda candidate: (candidate[1], candidate[2]))
    normal, offset = best[3], best[4]
    inside = np.abs(_distance(points, normal, offset)) <= config.floor_tolerance
    fitted = _fit_plane(points[inside])
    if fitted is not None and fitted[0][2] >= min_normal_z:
        normal, offset = fitted
    return normal, offset


def _components(points, gap):
    """O(N log N) occupied-grid components; memory is bounded by point count."""
    # Translate before quantization so far-from-origin coordinates remain safe.
    scaled = (points[:, :2] - np.min(points[:, :2], axis=0)) / gap
    if np.max(scaled) > 2 ** 52:
        raise ValueError('Point-cloud span is too large for the cluster grid')
    cells = np.floor(scaled).astype(np.int64)
    unique, inverse, counts = np.unique(cells, axis=0, return_inverse=True, return_counts=True)
    lookup = {tuple(cell): index for index, cell in enumerate(unique)}
    unseen = set(range(len(unique)))
    cell_labels = np.full(len(unique), -1, dtype=np.int64)
    component = 0
    neighbors = [(x, y) for x in (-1, 0, 1) for y in (-1, 0, 1) if x or y]
    while unseen:
        first = unseen.pop()
        pending = [first]
        cell_labels[first] = component
        while pending:
            index = pending.pop()
            x, y = unique[index]
            for dx, dy in neighbors:
                neighbor = lookup.get((x + dx, y + dy))
                if neighbor is not None and neighbor in unseen:
                    unseen.remove(neighbor)
                    cell_labels[neighbor] = component
                    pending.append(neighbor)
        component += 1
    point_labels = cell_labels[inverse]
    order = np.argsort(point_labels, kind='stable')
    split = np.flatnonzero(np.diff(point_labels[order])) + 1
    return np.split(order, split)


def analyze_boxes(xyz, config=BoxConfig()):
    """Find observed above-floor components; never claim a hidden box center.

    Auto floor is an estimate: a scan that observes only a tabletop cannot prove
    that surface is the physical floor. A supplied floor_z removes that choice.
    cluster_gap is the XY cell width; occupied cells connect in eight directions.
    Touching or closely spaced objects may therefore form one candidate.
    """
    _validate(config)
    points = np.asarray(xyz, dtype=np.float64)
    if points.size == 0:
        points = np.empty((0, 3), dtype=np.float64)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError('xyz must have shape (N, 3)')
    result = BoxAnalysis(input_points=len(points))
    finite = np.isfinite(points).all(axis=1)
    if not np.all(finite):
        result.warnings.append('Ignored %d non-finite points.' % np.count_nonzero(~finite))
        points = points[finite]
    if len(points) > config.max_analysis_points:
        indices = np.linspace(0, len(points) - 1, config.max_analysis_points, dtype=np.int64)
        points = points[indices]
        result.sampled = True
        result.warnings.append('Analysis uses a bounded sample of the input cloud.')
    result.analyzed_points = len(points)
    if not len(points):
        result.message = 'No finite points to analyze.'
        return result
    if config.floor_z is None:
        result.warnings.append(
            'Automatic floor is an estimate; unseen floor cannot be distinguished from an isolated flat top. '
            'Confirm the floor or supply its Z height.')
        plane = _estimate_floor(points, config)
        if plane is None:
            result.message = 'No supported floor plane. Scan more visible floor or enter floor Z.'
            return result
        normal, offset = plane
    else:
        normal, offset = np.array([0., 0., 1.]), -float(config.floor_z)
        result.warnings.append('Using the supplied horizontal floor Z; its accuracy is not verified by this cloud.')
    result.floor_normal = tuple(float(value) for value in normal)
    result.floor_offset = float(offset)
    heights = _distance(points, normal, offset)
    floor_points = heights[np.abs(heights) <= config.floor_tolerance]
    result.floor_rms = (float(np.sqrt(np.mean(floor_points ** 2))) if len(floor_points) else None)
    # A low object threshold must not promote returns already assigned to the
    # floor tolerance band into object candidates.
    valid = ((heights > config.floor_tolerance) & (heights >= config.min_height) &
             (heights <= config.max_height))
    objects, object_heights = points[valid], heights[valid]
    result.warnings.extend([
        'Positions and sizes describe observed returns, not complete box geometry or grasp targets.',
        'Touching or closely spaced objects can be merged into one candidate; IDs belong to this analysis only.',
    ])
    if not len(objects):
        result.message = 'Floor estimated; no observed objects above the minimum height.'
        return result
    for indices in _components(objects, config.cluster_gap):
        if len(indices) < config.min_points:
            continue
        subset = objects[indices]
        minimum, maximum = np.min(subset, axis=0), np.max(subset, axis=0)
        size = maximum[:2] - minimum[:2]
        if np.min(size) < config.min_extent:
            continue
        center = (minimum[:2] + maximum[:2]) / 2.
        floor_z = -(normal[:2] @ center + offset) / normal[2]
        result.boxes.append(BoxCandidate(
            id=0,
            center_xy=tuple(float(value) for value in center),
            size_xy=tuple(float(value) for value in size),
            floor_z=float(floor_z),
            height=float(np.percentile(object_heights[indices], 95)),
            min_xyz=tuple(float(value) for value in minimum),
            max_xyz=tuple(float(value) for value in maximum),
            point_count=len(indices),
        ))
    result.boxes.sort(key=lambda box: box.center_xy)
    for index, box in enumerate(result.boxes, 1):
        box.id = index
    result.message = ('%d observed object candidate(s); coordinates are in the input fixed frame.' % len(result.boxes)
                      if result.boxes else 'No sufficiently supported object candidates above the floor.')
    return result
