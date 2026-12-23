"""Shared observation encoding for r040 training and a future ROS adapter."""

import math

import numpy as np


SECTORS = 72
RAYS = 1440
RANGE_MIN = 0.15
RANGE_MAX = 20.0
DISTANCE_SCALE = 5.0
TARGET_SCALE = 0.7
OBSERVATION_DIM = 2 * SECTORS + 4
GOAL_CONTEXT_SCALE = 5.0
CONTEXT_OBSERVATION_DIM = OBSERVATION_DIM + 6


def point_in_chassis(point, pose):
    x, y = point - pose[:2]
    cosine, sine = math.cos(pose[2]), math.sin(pose[2])
    return cosine * x + sine * y, -sine * x + cosine * y


def append_navigation_context(observation, pose, goal, applied_controls, limits):
    x, y = point_in_chassis(goal, pose)
    speed_scale = limits['max_linear_m_s']
    turn_scale = limits['max_angular_rad_s']
    values = [x / GOAL_CONTEXT_SCALE, y / GOAL_CONTEXT_SCALE]
    for speed, turn in applied_controls:
        values.extend((speed / speed_scale, turn / turn_scale))
    context = np.asarray(values, dtype=np.float32)
    if context.shape != (6,) or not np.isfinite(context).all():
        raise ValueError('Expected a finite relative goal and two applied controls')
    return np.concatenate((observation, np.clip(context, -1.0, 1.0)))


class ScanEncoder:
    def __init__(self, ray_count=RAYS, angle_min=-math.pi,
                 angle_increment=2 * math.pi / RAYS):
        if ray_count < 1 or not math.isfinite(angle_min) or not math.isfinite(angle_increment) or angle_increment == 0:
            raise ValueError('Invalid LaserScan geometry')
        angles = angle_min + angle_increment * np.arange(ray_count)
        bins = ((angles + math.pi) % (2 * math.pi)) * (SECTORS / (2 * math.pi))
        # LaserScan metadata is float32. Snap near sector boundaries consistently.
        rounded = np.rint(bins)
        bins = np.where(np.abs(bins - rounded) < 2e-5, rounded, bins)
        self.indices = bins.astype(np.intp) % SECTORS
        self.counts = np.bincount(self.indices, minlength=SECTORS)

    def encode(self, ranges, target, velocity, limits,
               range_min=RANGE_MIN, range_max=RANGE_MAX):
        ranges = np.asarray(ranges, dtype=np.float32)
        if ranges.shape != self.indices.shape:
            raise ValueError('Unexpected LaserScan size')
        if not (0 < range_min < range_max < math.inf):
            raise ValueError('Invalid LaserScan range bounds')
        valid = np.isfinite(ranges) & (ranges >= range_min) & (ranges <= range_max)
        indices = self.indices[valid]
        closest = np.full(SECTORS, np.inf, dtype=np.float32)
        np.minimum.at(closest, indices, ranges[valid])
        counts = np.bincount(indices, minlength=SECTORS)
        coverage = counts / np.maximum(self.counts, 1)
        normalized = np.where(counts > 0, np.minimum(closest / DISTANCE_SCALE, 1.0), 0.0)
        state = np.asarray((target[0] / TARGET_SCALE, target[1] / TARGET_SCALE,
                            velocity[0] / limits['max_linear_m_s'],
                            velocity[1] / limits['max_angular_rad_s']), dtype=np.float32)
        if not np.isfinite(state).all():
            raise ValueError('Nonfinite target or velocity')
        return np.concatenate((normalized, coverage, np.clip(state, -1.0, 1.0))).astype(np.float32)


class ReferencePath:
    """Polyline projection and interpolation in metres along a fixed route."""

    def __init__(self, points):
        points = np.asarray(points, dtype=float)
        if points.ndim != 2 or points.shape[1] != 2 or len(points) < 2 or not np.isfinite(points).all():
            raise ValueError('Expected at least two finite XY path points')
        points = points[np.r_[True, np.any(np.diff(points, axis=0) != 0.0, axis=1)]]
        if len(points) < 2:
            raise ValueError('Path has zero length')
        self.points = points
        self.segments = np.diff(points, axis=0)
        self.lengths = np.linalg.norm(self.segments, axis=1)
        self.cumulative = np.r_[0.0, np.cumsum(self.lengths)]

    def project(self, xy, previous=None, window=0.75):
        projection = np.sum((xy - self.points[:-1]) * self.segments, axis=1) / self.lengths
        lower, upper = 0.0, self.cumulative[-1]
        if previous is not None:
            lower, upper = max(lower, previous - window), min(upper, previous + window)
        starts = self.cumulative[:-1]
        active = (starts <= upper) & (self.cumulative[1:] >= lower)
        along = np.clip(starts[active] + projection[active], np.maximum(starts[active], lower),
                        np.minimum(self.cumulative[1:][active], upper))
        nearest = self.points[:-1][active] + self.segments[active] * (
            (along - starts[active]) / self.lengths[active])[:, None]
        return float(along[np.argmin(np.sum((nearest - xy) ** 2, axis=1))])

    def at(self, along):
        along = np.clip(along, 0.0, self.cumulative[-1])
        return np.array([np.interp(along, self.cumulative, self.points[:, axis]) for axis in (0, 1)])

    def target_in_chassis(self, pose, progress, lookahead=TARGET_SCALE):
        return point_in_chassis(self.at(progress + lookahead), pose)
