#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
if [[ -n "${CONDA_PREFIX:-}" || -n "${VIRTUAL_ENV:-}" ]]; then echo 'Run conda deactivate and/or deactivate, then retry.'; exit 1; fi
if [[ ! -f /opt/ros/humble/setup.bash ]]; then echo 'Install ROS 2 Humble desktop first: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html'; exit 1; fi
sudo apt update
# Fortress packages may require the Gazebo OSRF apt repository; see README.
sudo apt install -y ros-humble-turtlebot4-simulator ros-humble-irobot-create-nodes ros-humble-turtlebot4-navigation ros-humble-slam-toolbox ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-teleop-twist-keyboard ros-humble-rviz2 ros-humble-rqt-image-view python3-colcon-common-extensions python3-numpy python3-scipy python3-matplotlib python3-pytest python3-yaml ignition-fortress
bash scripts/build.sh
