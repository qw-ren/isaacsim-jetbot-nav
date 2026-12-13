#!/usr/bin/env bash
set -eo pipefail
source /home/admin/go2-warehouse/nav_stage2/cloud/warehouse_stage2/nav_env.sh
export ROS_DOMAIN_ID=51
exec /home/admin/venvs/atongmu_ros/bin/python /home/admin/datasets/stack_smoke_20261213/capture_route.py --case /home/admin/jetbot-warehouse/artifacts/warehouse_visual_stack_20261213_01 --interval 2. --timeout 1700 --raw-depth
