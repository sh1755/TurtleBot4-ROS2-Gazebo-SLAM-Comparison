#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
duration="${1:-120}"
[[ "$duration" == *.* ]] || duration="$duration.0"
exec ros2 run tb4_slam_lab explore --ros-args -p use_sim_time:=true -p duration:="$duration"
