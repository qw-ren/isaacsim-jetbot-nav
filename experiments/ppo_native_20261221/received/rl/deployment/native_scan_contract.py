"""Partial scan statistics and radial guard shared across training and ROS."""
import math
import numpy as np
from .ppo_policy_core import SECTORS,DISTANCE_SCALE_M
RAYS=1440

def sector_statistics(ranges, angle_min, angle_increment, range_min, range_max):
    ranges = np.asarray(ranges, dtype=np.float64)
    if (ranges.ndim != 1 or ranges.size < SECTORS or
            not np.isfinite([angle_min, angle_increment, range_min, range_max]).all() or
            angle_increment == 0 or not 0 < range_min < range_max):
        raise ValueError('Invalid LaserScan geometry or bounds')
    # A short FOV must not masquerade as a full native scan; boundaries match V1.
    if not math.isclose(abs(angle_increment) * len(ranges), 2*math.pi, abs_tol=1e-4):
        raise ValueError('Expected one full revolution of LaserScan rays')
    angles = angle_min + angle_increment*np.arange(len(ranges))
    bins_float = ((angles+math.pi) % (2*math.pi))*(SECTORS/(2*math.pi))
    rounded = np.rint(bins_float)
    bins = np.where(np.abs(bins_float-rounded) < 2e-5, rounded, bins_float).astype(np.int64) % SECTORS
    valid = np.isfinite(ranges) & (ranges >= range_min) & (ranges <= range_max)
    total = np.bincount(bins, minlength=SECTORS)
    counts = np.bincount(bins[valid], minlength=SECTORS)
    closest = np.full(SECTORS, np.inf, dtype=np.float64)
    np.minimum.at(closest, bins[valid], ranges[valid])
    normalized = np.zeros(SECTORS, dtype=np.float32)
    observed = counts > 0
    normalized[observed] = np.minimum(closest[observed]/DISTANCE_SCALE_M, 1.0)
    coverage = np.divide(counts, total, out=np.zeros(SECTORS, dtype=float), where=total > 0)
    return normalized, coverage.astype(np.float32), counts, total, valid


def scan_fault(ranges, angle_min, angle_increment, range_min, range_max):
    """Retain the CASE 0.40 m radial guard; an all-invalid scan is unusable.

    Partial masks are permitted only with a partial-scan candidate. This does not
    certify unknown space as traversable. The existing mux/gate remain required.
    """
    *_, valid = sector_statistics(ranges, angle_min, angle_increment, range_min, range_max)
    if not valid.any():
        return 'scan has no valid returns'
    if np.min(np.asarray(ranges)[valid]) <= .40:
        return 'observed return within retained 0.40m radial guard'
    return None


