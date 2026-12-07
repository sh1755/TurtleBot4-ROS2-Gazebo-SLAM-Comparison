#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
run="${1:-graph}"
mkdir -p "results/$run" maps
ros2 run nav2_map_server map_saver_cli -f "$ROOT/results/$run/map" --ros-args -p save_map_timeout:=15.0 -p map_subscribe_transient_local:=true
# The YAML references map.pgm (relative); copy the pair under a run folder.
mkdir -p "maps/$run"
cp "$ROOT/results/$run/map.yaml" "$ROOT/results/$run/map.pgm" "maps/$run/"
echo "Saved maps/$run/map.yaml"
