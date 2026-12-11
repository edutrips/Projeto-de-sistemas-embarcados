#!/usr/bin/env bash
set -euo pipefail
set +u
source /opt/ros/jazzy/setup.bash
set -u
export FASTRTPS_DEFAULT_PROFILES_FILE="/workspace/configs/q2_fastdds.xml"
exec ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:=/workspace/configs/q2_bridge.yaml
