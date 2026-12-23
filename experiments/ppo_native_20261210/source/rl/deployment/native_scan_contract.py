"""Versioned partial-return contract shared by training, replay and candidate ROS.

V1 stays in ppo_policy_core.py. V2 never fills an absent ray with free space:
it preserves minima of observed rays and the observed fraction of each sector.
Fractional coverage is evidence of partial returns, not free-space visibility.
"""
from __future__ import annotations

import math
from pathlib import Path
import numpy as np

if __package__:
    from .ppo_policy_core import (SECTORS, DISTANCE_SCALE_M, observation,
        file_sha256, EXPECTED_CHECKPOINT_SHA256, EXPECTED_MAP_SHA256, ActorCritic)
else:
    from ppo_policy_core import (SECTORS, DISTANCE_SCALE_M, observation,
        file_sha256, EXPECTED_CHECKPOINT_SHA256, EXPECTED_MAP_SHA256, ActorCritic)

CONTRACT_ID = 'jetbot.ppo.native_scan_fraction_v2'
RAYS = 1440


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


def scan_to_sectors(ranges, angle_min, angle_increment, range_min, range_max):
    values, coverage, *_ = sector_statistics(ranges, angle_min, angle_increment, range_min, range_max)
    return values, coverage


def encode(ranges, target, velocity, *, angle_min=-math.pi,
           angle_increment=2*math.pi/RAYS, range_min=.15, range_max=20.):
    if np.asarray(target).shape != (2,) or np.asarray(velocity).shape != (2,):
        raise ValueError('Expected two target and two velocity components')
    if not np.isfinite([*target, *velocity]).all():
        raise ValueError('Nonfinite target/velocity')
    values, coverage = scan_to_sectors(ranges, angle_min, angle_increment, range_min, range_max)
    result = observation(values, coverage, target, velocity)
    validate_observation(result)
    return result


def validate_observation(obs):
    obs = np.asarray(obs)
    if obs.shape != (148,) or not np.isfinite(obs).all():
        raise ValueError('Expected a finite 148D observation')
    if np.any((obs[:144] < 0) | (obs[:144] > 1)) or np.any(np.abs(obs[144:]) > 1):
        raise ValueError('Observation outside contract normalization bounds')
    if np.any(obs[:72][obs[72:144] == 0] != 0):
        raise ValueError('Unobserved sectors must have distance=0 and coverage=0')


def scan_fault(ranges, angle_min, angle_increment, range_min, range_max):
    """Retain the CASE 0.40 m radial guard; an all-invalid scan is unusable.

    Partial masks are permitted only with a V2-trained candidate. This does not
    certify unknown space as traversable. The existing mux/gate remain required.
    """
    *_, valid = sector_statistics(ranges, angle_min, angle_increment, range_min, range_max)
    if not valid.any():
        return 'scan has no valid returns'
    if np.min(np.asarray(ranges)[valid]) <= .40:
        return 'observed return within retained 0.40m radial guard'
    return None


def validate_candidate_payload(payload):
    meta = payload.get('native_scan_adaptation', {})
    if meta.get('contract_id') != CONTRACT_ID:
        raise ValueError('Candidate does not declare the V2 observation contract')
    if meta.get('encoder_sha256') != file_sha256(__file__):
        raise ValueError('Candidate encoder differs from runtime encoder')
    if meta.get('policy_sha256') != file_sha256(Path(__file__).with_name('native_policy.py')):
        raise ValueError('Candidate terminal controller differs from runtime controller')
    if meta.get('initial_checkpoint_sha256') != EXPECTED_CHECKPOINT_SHA256:
        raise ValueError('Candidate does not identify the frozen initialization')
    if meta.get('training_sensor_mode') != 'physx_geometry_with_recorded_return_masks':
        raise ValueError('Unsupported candidate training sensor mode')
    if (not isinstance(meta.get('ppo_steps'), int) or meta['ppo_steps'] <= 0 or
            not isinstance(meta.get('masked_actor_steps'), int) or meta['masked_actor_steps'] <= 0):
        raise ValueError('Candidate has no actual masked PPO actor transitions')
    if meta.get('uses_holdout_for_training') is not False:
        raise ValueError('Candidate must explicitly exclude native holdout data from training')
    if payload.get('map_sha256') != EXPECTED_MAP_SHA256 or payload.get('goal_tolerance_m') != .05:
        raise ValueError('Candidate map or arrival criterion mismatch')
    return meta


def load_candidate(path, expected_sha256):
    import torch
    if len(expected_sha256) != 64 or file_sha256(path) != expected_sha256.lower():
        raise ValueError('Candidate SHA256 mismatch; pin the exact reviewed artifact')
    payload = torch.load(Path(path), map_location='cpu', weights_only=True)
    validate_candidate_payload(payload)
    model = ActorCritic()
    model.load_state_dict(payload['model'], strict=True)
    if any(not torch.isfinite(p).all() for p in model.parameters()):
        raise ValueError('Candidate has nonfinite weights')
    return model.eval(), payload
