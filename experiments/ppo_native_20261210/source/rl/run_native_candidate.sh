#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PPO_PYTHON="${PPO_PYTHON:-python3}"
: "${PPO_CASE:?Set PPO_CASE to the actual generated simulation CASE.json with source=ppo}"
: "${PPO_CHECKPOINT:?Set PPO_CHECKPOINT to a new V2-trained candidate}"
: "${PPO_CANDIDATE_SHA256:?Pin the exact candidate SHA printed by FINAL.json}"
: "${ROS_DOMAIN_ID:?Use the active CASE domain after sourcing the existing ROS environment}"
exec "$PPO_PYTHON" "$ROOT/rl/deploy_native_candidate.py" --ros-args \
  -p use_sim_time:=true -p case_path:="$PPO_CASE" \
  -p checkpoint:="$PPO_CHECKPOINT" -p candidate_sha256:="$PPO_CANDIDATE_SHA256"
