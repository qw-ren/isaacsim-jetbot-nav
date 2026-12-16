#!/usr/bin/env bash
set -eo pipefail
source /home/admin/go2-warehouse/nav_stage2/cloud/warehouse_stage2/nav_env.sh
export ROS_DOMAIN_ID=51
export PYTHONPATH=/home/admin/atongmu_deploy_20261120/vision/perception:${PYTHONPATH:-}
source /home/admin/atongmu_deploy_20261120/vision/ros2_ws/install/setup.bash
exec /home/admin/venvs/atongmu_ros/bin/python /opt/ros/humble/bin/ros2 launch atongmu_perception_ros jetbot_planar.launch.py config_file:=/home/admin/datasets/stack_smoke_20261213/perception_ros_candidate.yaml
