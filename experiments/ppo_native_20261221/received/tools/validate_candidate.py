#!/usr/bin/env python3
"""Validate the handed-off checkpoint and exact runtime identity."""
from pathlib import Path
import hashlib
import sys
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from rl.deployment.v6 import load_candidate, infer, CONTRACT_ID

MODEL = ROOT / 'model' / 'V67_selected_20000.pt'
EXPECTED = '45632f018e58d9872ef5128d7c20c3109397d39f4622b7042b2f924734f75b1d'
actual = hashlib.sha256(MODEL.read_bytes()).hexdigest()
if actual != EXPECTED:
    raise SystemExit(f'checkpoint SHA mismatch: {actual}')
model, payload = load_candidate(MODEL, EXPECTED, deployment=True)
obs = np.zeros(314, dtype=np.float32)
action = infer(model, obs)
assert payload['contract'] == CONTRACT_ID
assert payload['steps'] == 20000
assert action.shape == (2,) and np.isfinite(action).all()
print({'ok': True, 'sha256': actual, 'steps': payload['steps'],
       'contract': payload['contract'], 'action_zero_observation': action.tolist()})
