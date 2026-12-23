"""Optional low-speed goal approach using the policy's LiDAR observation."""

import math

import numpy as np

from interface_core import physical_action
from r040_observation import DISTANCE_SCALE, SECTORS


APPROACH_DISTANCE_M = 0.60
MAX_APPROACH_SPEED_M_S = 0.22
SECTOR_WIDTH = 2 * math.pi / SECTORS
SECTOR_CENTERS = -math.pi + (np.arange(SECTORS) + 0.5) * SECTOR_WIDTH


def goal_approach_action(observation, goal_in_chassis, remaining_path_m, limits, goal_tolerance,
                         *, approach_distance_m=APPROACH_DISTANCE_M, require_coverage=True):
    """Return a normalized approach action, or None to defer to PPO."""
    x, y = goal_in_chassis
    distance = math.hypot(x, y)
    if distance <= goal_tolerance or max(distance, remaining_path_m) > approach_distance_m:
        return None

    bearing = math.atan2(y, x)
    relative_angles = (SECTOR_CENTERS - bearing + math.pi) % (2 * math.pi) - math.pi
    known = observation[SECTORS:2 * SECTORS] > 0
    toward_goal = np.abs(relative_angles) < math.pi / 4
    if require_coverage and np.count_nonzero(known & toward_goal) * 2 < np.count_nonzero(toward_goal):
        return None

    ranges = DISTANCE_SCALE * observation[:SECTORS][known]
    angles = relative_angles[known]
    along = ranges * np.cos(angles)
    lateral = ranges * np.sin(angles)
    offset = along - np.clip(along, 0.0, distance)
    # Account for the unknown bearing of the closest return within each sector.
    clearance = limits['footprint_radius_m'] + 0.04 + ranges * math.sin(SECTOR_WIDTH / 2)
    if np.any(np.hypot(offset, lateral) <= clearance):
        return None

    turn_limit = physical_action((-1.0, 1.0), limits)[1]
    turn_action = max(-1.0, min(1.0, 2.6 * bearing / turn_limit))
    speed_limit = physical_action((1.0, turn_action), limits)[0]
    speed = min(MAX_APPROACH_SPEED_M_S, 0.9 * distance) * max(0.0, 1.0 - abs(bearing) / 0.65)
    forward = min(speed, speed_limit) / speed_limit if speed_limit > 0 else 0.0
    return np.array((2 * forward - 1, turn_action), dtype=np.float32)
