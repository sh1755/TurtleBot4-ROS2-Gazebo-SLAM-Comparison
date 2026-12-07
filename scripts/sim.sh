#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
mode="${1:-graph}"; world="${2:-depot}"; map="${3:-}"
case "$mode" in graph|odom|icp|amcl) ;; *) echo 'Usage: sim.sh graph|odom|icp|amcl [world] [absolute map.yaml for amcl]'; exit 2;; esac
prefix=$(ros2 pkg prefix --share turtlebot4_ignition_bringup)
if [[ -f "$prefix/launch/turtlebot4_ignition.launch.py" ]]; then
  launch=turtlebot4_ignition.launch.py; on=true; off=false
elif [[ -f "$prefix/launch/ignition.launch.py" ]]; then
  launch=ignition.launch.py; on=sync; off=off
else echo 'No supported TurtleBot4 Humble launch file found'; exit 1; fi
args=(model:=standard world:="$world")
case "$mode" in
 graph) args+=(slam:="$on" nav2:=false rviz:=true localization:=false);;
 odom|icp) args+=(slam:="$off" nav2:=false rviz:=false localization:=false);;
 amcl) if [[ -z "$map" || ! -f "$map" ]]; then echo 'Provide a map YAML from this world (absolute path or path relative to project root)'; exit 2; fi
       args+=(slam:="$off" nav2:=true rviz:=true localization:=true map:="$(realpath "$map")");;
esac
# Pass only declared optional arguments, accommodating older Humble releases.
shown=$(ros2 launch turtlebot4_ignition_bringup "$launch" --show-args)
filtered=()
for arg in "${args[@]}"; do
 name=${arg%%:=*}
 if grep -Eq "['\"]${name}['\"]" <<< "$shown"; then filtered+=("$arg")
 elif [[ "$name" == localization && "$mode" != amcl ]]; then :
 else echo "Launch argument $name not found in installed version. Inspect --show-args output:"; echo "$shown"; exit 1; fi
done
# Optional per-process graphics workaround; does not modify drivers.
if [[ "${TB4_SOFTWARE_GL:-0}" == 1 ]]; then
 export LIBGL_ALWAYS_SOFTWARE=1 LIBGL_DRIVERS_PATH=/usr/lib/x86_64-linux-gnu/dri
 export LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libstdc++.so.6
fi
printf 'Launching %s: %s\n' "$mode" "${filtered[*]}"
exec ros2 launch turtlebot4_ignition_bringup "$launch" "${filtered[@]}"
