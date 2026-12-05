"""Inference and observation contract for the frozen Isaac-trained JetBot PPO actor."""
from __future__ import annotations

import hashlib
import math
from pathlib import Path

import numpy as np
import torch
from torch import nn

OBSERVATION_DIM = 148
SECTORS = 72
DISTANCE_SCALE_M = 5.0
LOOKAHEAD_M = 0.7
TARGET_SCALE_M = 0.7
EXPECTED_LIMITS = {
    # Exact inverse-action geometry used by the PR8 PPO training adapter.
    "max_linear_m_s": 0.8,
    "max_angular_rad_s": 0.6,
    "wheel_radius_m": 0.1005,
    "wheel_base_m": 0.2802,
    "max_wheel_rad_s": 12.560000333031704,
    "footprint_radius_m": 0.34,
    "scan_clearance_m": 0.4,
}
CURRENT_PROJECT_3X_LIMITS = {
    **EXPECTED_LIMITS,
    # Current frozen v2 3x CASE reports the measured official-asset wheel radius.
    "wheel_radius_m": 0.10086589826198145,
}
EXPECTED_MAP_SHA256 = "d42be37e98acac1017e473188ad1f69bd8f202818d985ed9976450a9e8aed4d0"
EXPECTED_CHECKPOINT_SHA256 = "92ec05d0085a52a8e02985c39f9dc66149194f2382c9d91b544641534a18eb47"


class ActorCritic(nn.Module):
    """Architecture-compatible loader for the checkpoint; deployment uses Actor only."""

    def __init__(self, observation_dim: int = OBSERVATION_DIM):
        super().__init__()

        def network(output_dim):
            return nn.Sequential(nn.Linear(observation_dim, 128), nn.Tanh(),
                                 nn.Linear(128, 128), nn.Tanh(), nn.Linear(128, output_dim))

        self.actor = network(2)
        self.critic = network(1)
        self.logstd = nn.Parameter(torch.full((2,), -0.5))


def file_sha256(path: str | Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def load_policy(path: str | Path, *, verify_hash: bool = True) -> tuple[ActorCritic, dict]:
    path = Path(path)
    digest = file_sha256(path)
    if verify_hash and digest != EXPECTED_CHECKPOINT_SHA256:
        raise ValueError(f"Checkpoint SHA256 mismatch: {digest}")
    payload = torch.load(path, map_location="cpu", weights_only=True)
    if payload.get("map_sha256") != EXPECTED_MAP_SHA256 or float(payload.get("goal_tolerance_m", -1)) != 0.05:
        raise ValueError("Checkpoint is not the frozen R040 / 5 cm JetBot policy")
    model = ActorCritic(OBSERVATION_DIM)
    model.load_state_dict(payload["model"], strict=True)
    model.eval()
    return model, payload


def validate_case_limits(limits: dict, tolerance: float = 1e-6) -> None:
    """Accept the current 3x profile and reject legacy 1x / other robot CASE files."""
    for name, expected in CURRENT_PROJECT_3X_LIMITS.items():
        actual = limits.get(name)
        if isinstance(actual, bool) or not isinstance(actual, (int, float)) or not math.isfinite(actual):
            raise ValueError(f"CASE motion limit missing/invalid: {name}")
        if abs(float(actual) - expected) > tolerance:
            raise ValueError(f"CASE {name}={actual} differs from current project 3x value {expected}")


def scan_to_sectors(ranges, angle_min: float, angle_increment: float,
                    range_min: float, range_max: float) -> tuple[np.ndarray, np.ndarray]:
    """Encode a full 360-degree LaserScan; any invalid ray marks its whole sector unknown."""
    ranges = np.asarray(ranges, dtype=np.float64)
    if (ranges.ndim != 1 or ranges.size < SECTORS or not np.isfinite([angle_min, angle_increment,
            range_min, range_max]).all() or angle_increment == 0 or not 0 < range_min < range_max):
        raise ValueError("Invalid LaserScan geometry or range bounds")
    angles = angle_min + angle_increment * np.arange(ranges.size)
    bins_float = ((angles + math.pi) % (2 * math.pi)) * (SECTORS / (2 * math.pi))
    rounded = np.rint(bins_float)
    bins = np.where(np.abs(bins_float-rounded) < 2e-5, rounded, bins_float).astype(np.int64) % SECTORS
    seen = np.bincount(bins, minlength=SECTORS)
    valid = np.isfinite(ranges) & (ranges >= range_min) & (ranges <= range_max)
    counts = np.bincount(bins[valid], minlength=SECTORS)
    closest = np.full(SECTORS, np.inf, dtype=np.float64)
    np.minimum.at(closest, bins[valid], ranges[valid])
    invalid_by_sector = np.bincount(bins[~valid], minlength=SECTORS) > 0
    known = (seen > 0) & (counts > 0) & ~invalid_by_sector
    normalized = np.zeros(SECTORS, dtype=np.float32)
    normalized[known] = np.minimum(closest[known] / DISTANCE_SCALE_M, 1.0)
    coverage = known.astype(np.float32)
    return normalized, coverage


def path_target_in_chassis(points, map_to_chassis) -> tuple[tuple[float, float], float]:
    """Transform a map-frame path into chassis coordinates; return 0.7 m lookahead and remaining length."""
    points = np.asarray(points, dtype=np.float64)
    tx, ty, qx, qy, qz, qw = map(float, map_to_chassis)
    if points.ndim != 2 or points.shape[1] != 2 or points.shape[0] < 2 or not np.isfinite(points).all():
        raise ValueError("Path must contain at least two finite XY poses")
    if not np.isfinite([tx, ty, qx, qy, qz, qw]).all():
        raise ValueError("Non-finite map-to-chassis transform")
    norm = math.sqrt(qx*qx+qy*qy+qz*qz+qw*qw)
    if abs(norm-1.0) > .01:
        raise ValueError("Invalid map-to-chassis quaternion")
    qx, qy, qz, qw = (v/norm for v in (qx, qy, qz, qw))
    r00, r01 = 1-2*(qy*qy+qz*qz), 2*(qx*qy-qz*qw)
    r10, r11 = 2*(qx*qy+qz*qw), 1-2*(qx*qx+qz*qz)
    local = np.column_stack((tx+r00*points[:, 0]+r01*points[:, 1],
                             ty+r10*points[:, 0]+r11*points[:, 1]))
    segment = np.diff(local, axis=0)
    lengths = np.linalg.norm(segment, axis=1)
    valid = lengths > 1e-8
    if not valid.any():
        raise ValueError("Global path has zero length")
    starts = local[:-1][valid]
    vectors = segment[valid]
    lens = lengths[valid]
    projection = np.clip(-np.sum(starts*vectors, axis=1)/(lens*lens), 0.0, 1.0)
    nearest = starts+vectors*projection[:, None]
    selected = int(np.argmin(np.sum(nearest*nearest, axis=1)))
    remaining_on_segment = (1.0-projection[selected])*lens[selected]
    remaining = float(remaining_on_segment + lens[selected+1:].sum())
    distance = LOOKAHEAD_M
    point = nearest[selected].copy()
    left = distance
    point += vectors[selected]/lens[selected]*min(left, remaining_on_segment)
    left -= min(left, remaining_on_segment)
    for j in range(selected+1, len(vectors)):
        step = min(left, lens[j])
        point += vectors[j]/lens[j]*step
        left -= step
        if left <= 1e-9:
            break
    if left > 1e-9:
        point = local[-1].copy()
    return (float(point[0]), float(point[1])), remaining


def point_in_chassis(point, map_to_chassis) -> tuple[float, float]:
    """Transform one map-frame XY point with a chassis<-map transform."""
    x, y = map(float, point)
    tx, ty, qx, qy, qz, qw = map(float, map_to_chassis)
    norm = math.sqrt(qx*qx+qy*qy+qz*qz+qw*qw)
    if not np.isfinite([x, y, tx, ty, qx, qy, qz, qw]).all() or abs(norm-1.0) > .01:
        raise ValueError("Invalid map point or chassis transform")
    qx, qy, qz, qw = (v/norm for v in (qx, qy, qz, qw))
    return (tx+(1-2*(qy*qy+qz*qz))*x+2*(qx*qy-qz*qw)*y,
            ty+2*(qx*qy+qz*qw)*x+(1-2*(qx*qx+qz*qz))*y)


def observation(scan_normalized, coverage, target, velocity) -> np.ndarray:
    if len(scan_normalized) != SECTORS or len(coverage) != SECTORS:
        raise ValueError("Expected 72 scan distance and coverage sectors")
    values = np.asarray(scan_normalized, dtype=np.float32)
    mask = np.asarray(coverage, dtype=np.float32)
    if not np.isfinite(values).all() or not np.isfinite(mask).all():
        raise ValueError("Non-finite scan encoding")
    clip = lambda x: float(np.clip(x, -1.0, 1.0))
    vector = np.concatenate((values, mask, np.asarray((
        clip(target[0]/TARGET_SCALE_M), clip(target[1]/TARGET_SCALE_M),
        clip(velocity[0]/EXPECTED_LIMITS['max_linear_m_s']),
        clip(velocity[1]/EXPECTED_LIMITS['max_angular_rad_s'])), dtype=np.float32)))
    if vector.shape != (OBSERVATION_DIM,):
        raise AssertionError("PPO observation shape mismatch")
    return vector


def normalized_action(model: ActorCritic, obs: np.ndarray) -> np.ndarray:
    with torch.inference_mode():
        output = model.actor(torch.as_tensor(obs, dtype=torch.float32)).tanh().cpu().numpy()
    if output.shape != (2,) or not np.isfinite(output).all():
        raise ValueError("Actor produced invalid action")
    return output.astype(np.float32)


def physical_action(action, limits=EXPECTED_LIMITS) -> tuple[float, float]:
    """Match the training inverse differential-drive action mapping."""
    if len(action) != 2 or not np.isfinite(action).all():
        raise ValueError("Action must contain two finite values")
    forward, turn = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
    wheel_speed = limits['max_wheel_rad_s']*limits['wheel_radius_m']
    angular_cap = min(limits['max_angular_rad_s'], 2*wheel_speed/limits['wheel_base_m'])
    w = float(turn*angular_cap)
    v_cap = min(limits['max_linear_m_s'], max(0.0, wheel_speed-abs(w)*limits['wheel_base_m']/2))
    return float((forward+1)*.5*v_cap), w


def goal_approach_action(obs, goal_xy, remaining_path_m, limits=EXPECTED_LIMITS, tolerance=.05):
    """Training-matched low-speed terminal controller; None means use PPO actor."""
    x, y = map(float, goal_xy)
    distance = math.hypot(x, y)
    if distance <= tolerance or max(distance, remaining_path_m) > .60:
        return None
    bearing = math.atan2(y, x)
    centers = -math.pi+(np.arange(SECTORS)+.5)*(2*math.pi/SECTORS)
    relative = (centers-bearing+math.pi)%(2*math.pi)-math.pi
    known = np.asarray(obs[SECTORS:2*SECTORS]) > 0
    toward = np.abs(relative) < math.pi/4
    if np.count_nonzero(known & toward)*2 < np.count_nonzero(toward):
        return None
    ranges = DISTANCE_SCALE_M*np.asarray(obs[:SECTORS])[known]
    angles = relative[known]
    along, lateral = ranges*np.cos(angles), ranges*np.sin(angles)
    offset = along-np.clip(along, 0.0, distance)
    clearance = limits['footprint_radius_m']+.04+ranges*math.sin(math.pi/SECTORS)
    if np.any(np.hypot(offset, lateral) <= clearance):
        return None
    turn_limit = physical_action((-1., 1.), limits)[1]
    turn_action = float(np.clip(2.6*bearing/turn_limit, -1., 1.))
    speed_limit = physical_action((1., turn_action), limits)[0]
    speed = min(.22, .9*distance)*max(0., 1.-abs(bearing)/.65)
    forward = min(speed, speed_limit)/speed_limit if speed_limit > 0 else 0.
    return np.asarray((2*forward-1, turn_action), dtype=np.float32)
