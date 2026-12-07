#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
method="${1:-icp}"; run="${2:-$method}"
[[ "$method" == odom || "$method" == icp ]] || { echo 'Use odom or icp'; exit 2; }
mkdir -p "results/$run"
exec ros2 launch tb4_slam_lab mapper.launch.py method:="$method" output_dir:="$ROOT/results/$run"
