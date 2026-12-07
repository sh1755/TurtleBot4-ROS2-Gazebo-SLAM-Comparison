#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
run="${1:-run}"
mkdir -p "results/$run"
exec ros2 run tb4_slam_lab record --ros-args -p use_sim_time:=true -p output_dir:="$ROOT/results/$run"
