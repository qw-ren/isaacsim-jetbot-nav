"""Frozen project geometry, CASE validation and physical limits."""
from __future__ import annotations
import hashlib
import math
from pathlib import Path
import numpy as np

SECTORS = 72
DISTANCE_SCALE_M = 5.0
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
def file_sha256(path: str | Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def validate_case_limits(limits: dict, tolerance: float = 1e-6) -> None:
    """Accept the current 3x profile and reject legacy 1x / other robot CASE files."""
    for name, expected in CURRENT_PROJECT_3X_LIMITS.items():
        actual = limits.get(name)
        if isinstance(actual, bool) or not isinstance(actual, (int, float)) or not math.isfinite(actual):
            raise ValueError(f"CASE motion limit missing/invalid: {name}")
        if abs(float(actual) - expected) > tolerance:
            raise ValueError(f"CASE {name}={actual} differs from current project 3x value {expected}")


def physical_action(action, limits=CURRENT_PROJECT_3X_LIMITS) -> tuple[float, float]:
    """Match the training inverse differential-drive action mapping."""
    if len(action) != 2 or not np.isfinite(action).all():
        raise ValueError("Action must contain two finite values")
    forward, turn = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
    wheel_speed = limits['max_wheel_rad_s']*limits['wheel_radius_m']
    angular_cap = min(limits['max_angular_rad_s'], 2*wheel_speed/limits['wheel_base_m'])
    w = float(turn*angular_cap)
    v_cap = min(limits['max_linear_m_s'], max(0.0, wheel_speed-abs(w)*limits['wheel_base_m']/2))
    return float((forward+1)*.5*v_cap), w


