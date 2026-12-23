#!/usr/bin/env bash
set -eo pipefail
source /home/admin/go2-warehouse/nav_stage2/cloud/warehouse_stage2/nav_env.sh
export ROS_DOMAIN_ID=51
source /home/admin/atongmu_deploy_20261120/vision/ros2_ws/install/setup.bash
exec /home/admin/venvs/atongmu_ros/bin/python /home/admin/datasets/stack_smoke_20261213/probe_vision_topics.py --output /home/admin/datasets/stack_smoke_20261213/TOPIC_PROBE.json --timeout 90
