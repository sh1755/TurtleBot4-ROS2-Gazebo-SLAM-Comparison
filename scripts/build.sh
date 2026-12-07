#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
cd ros2_ws
colcon build --symlink-install --packages-select tb4_slam_lab
