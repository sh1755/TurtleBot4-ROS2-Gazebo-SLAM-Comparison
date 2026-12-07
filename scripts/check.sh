#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
ros2 pkg prefix turtlebot4_ignition_bringup
ros2 pkg prefix slam_toolbox
ros2 pkg prefix tb4_slam_lab
ros2 topic list -t
printf '\nExpect /clock, /scan, /odom, /tf, /tf_static and /cmd_vel.\n'
printf 'With a mapper or graph-SLAM running, expect /map.\n'
printf 'If /scan is absent, press Play and inspect Gazebo bridge logs.\n'
