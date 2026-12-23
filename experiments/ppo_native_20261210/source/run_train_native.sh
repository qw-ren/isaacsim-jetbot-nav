#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
: "${ISAAC_PYTHON:?Set ISAAC_PYTHON to the existing team Isaac Sim 4.5 python.sh}"
[[ -x "$ISAAC_PYTHON" ]] || { echo "ISAAC_PYTHON is not executable" >&2; exit 2; }
cd "$ROOT"
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
"$ISAAC_PYTHON" tools/verify_package.py
"$ISAAC_PYTHON" -m unittest discover -s tests -v
"$ISAAC_PYTHON" -m unittest discover -s rl/deployment -p 'test_*.py' -v
"$ISAAC_PYTHON" isaac/check_isaac_fixture_contract.py
"$ISAAC_PYTHON" isaac/upstream/isaac_sim/warehouse/scripts/check_env.py --copy-robot
mkdir -p runs
exec 9>runs/.native_mask_training.lock
flock -n 9 || { echo "A native-mask training job already owns this package" >&2; exit 2; }
stamp="$(date +%Y%m%d_%H%M%S)"
smoke_output="$ROOT/runs/native_smoke_${stamp}"
train_output="$ROOT/runs/native_ppo_${stamp}"
echo "PPO_NATIVE_SMOKE_OUTPUT=$smoke_output"
echo "PPO_NATIVE_TRAIN_OUTPUT=$train_output"
"$ISAAC_PYTHON" isaac/train_native_ppo.py --headless --smoke-only --output "$smoke_output" 2>&1 | tee "$ROOT/runs/native_smoke_${stamp}.log"
[[ -s "$smoke_output/SMOKE.json" ]] || { echo "Isaac smoke failed" >&2; exit 1; }
"$ISAAC_PYTHON" isaac/train_native_ppo.py --headless --seed 71 \
  --steps "${PPO_NATIVE_STEPS:-4096}" --rollout-steps 256 \
  --mask-bank data/native/train_candidate_scans.npz --complete-probability 0.5 --output "$train_output" 2>&1 | tee "$ROOT/runs/native_ppo_${stamp}.log"
echo "PPO_NATIVE_TRAIN_OUTPUT=$train_output"
