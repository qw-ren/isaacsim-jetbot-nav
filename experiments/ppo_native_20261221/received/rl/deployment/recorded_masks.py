"""Contiguous measured dropout sequences; no range replay as moving-world truth."""
from __future__ import annotations

import json
from pathlib import Path
import numpy as np
from .native_scan_contract import RAYS
from .ppo_policy_core import file_sha256

class MaskSequence:
    def __init__(self, path, *, for_training=False):
        self.path = Path(path)
        with np.load(path, allow_pickle=False) as data:
            self.masks = data['valid_masks'].copy()
            self.stamps = data['stamps'].copy()
            self.metadata = json.loads(str(data['metadata'].item()))
        if (self.masks.dtype != bool or self.masks.ndim != 2 or self.masks.shape[1] != RAYS or
                len(self.masks) < 2 or self.stamps.shape != (len(self.masks),) or
                not np.isfinite(self.stamps).all() or not np.all(np.diff(self.stamps) > 0)):
            raise ValueError('Malformed recorded mask sequence')
        if for_training and self.metadata['split'] != 'train_candidate':
            raise ValueError('Holdout mask run must never enter training or model selection')
        if not self.masks.any(axis=1).all():
            raise ValueError('Recorded bank includes all-invalid scans; isolate fault examples')
        self.sha256 = file_sha256(path)


class MaskedEncoder:
    """Time-indexed masks for ideal PhysX ranges after measured return masking.

    Each episode selects one contiguous slice by actual scan timestamps. The
    sequence wraps explicitly at its end. No rotations, holdout
    masks, interpolated ranges or teacher actions are introduced.
    """
    def __init__(self, sequence, seed, complete_probability):
        if not 0 <= complete_probability <= 1:
            raise ValueError('Complete-scan mix must be in [0,1]')
        self.sequence = sequence
        self.rng = np.random.default_rng(seed)
        self.complete_probability = complete_probability
        self.complete = True
        self.start = self.elapsed = 0.
        self.stats = dict(complete_observations=0, masked_observations=0)

    def reset(self):
        self.complete = bool(self.rng.random() < self.complete_probability)
        self.start = float(self.sequence.stamps[int(self.rng.integers(len(self.sequence.stamps)))])
        self.elapsed = 0.

    def set_elapsed(self, elapsed):
        if not np.isfinite(elapsed) or elapsed < 0:
            raise ValueError('Invalid episode simulation time')
        self.elapsed = float(elapsed)

    def mask_at(self, elapsed):
        stamps = self.sequence.stamps
        duration = stamps[-1]-stamps[0]+float(np.median(np.diff(stamps)))
        time = stamps[0]+(self.start-stamps[0]+elapsed) % duration
        index = max(0, int(np.searchsorted(stamps, time, side='right')-1))
        return self.sequence.masks[index]

    def state_dict(self):
        return dict(rng=self.rng.bit_generator.state, complete=self.complete,
                    start=self.start, elapsed=self.elapsed, stats=self.stats.copy())

    def load_state_dict(self, state):
        self.rng.bit_generator.state = state['rng']
        self.complete, self.start, self.elapsed = state['complete'], state['start'], state['elapsed']
        self.stats = state['stats'].copy()
