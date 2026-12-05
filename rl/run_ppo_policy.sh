#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CHECKPOINT="${PPO_CHECKPOINT:-$ROOT/rl/checkpoints/jetbot_ppo_best_policy.pt}"
CASE_PATH="${PPO_CASE:?Set PPO_CASE to the active simulation case's CASE.json}"
PYTHON_BIN="${PPO_PYTHON:-python3}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:?Source the team's ROS setup and set ROS_DOMAIN_ID from CASE.json}"
cd "$ROOT"
exec "$PYTHON_BIN" rl/deploy_ppo_policy.py --ros-args \
  -p use_sim_time:=true \
  -p checkpoint:="$CHECKPOINT" \
  -p case_path:="$CASE_PATH"
