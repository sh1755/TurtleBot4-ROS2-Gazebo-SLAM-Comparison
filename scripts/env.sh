# Source in Bash. Keep all lab terminals in the same isolated ROS domain.
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -n "${CONDA_PREFIX:-}" || -n "${VIRTUAL_ENV:-}" ]]; then
  echo 'Deactivate Conda and Python virtual environments before using ROS 2.' >&2
  return 1
fi
if [[ ! -f /opt/ros/humble/setup.bash ]]; then echo 'ROS 2 Humble is missing.' >&2; return 1; fi
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID="${TB4_LAB_DOMAIN_ID:-73}"
export ROS_LOCALHOST_ONLY=1
unset ROS_DISCOVERY_SERVER
if [[ -f "$ROOT/ros2_ws/install/local_setup.bash" ]]; then source "$ROOT/ros2_ws/install/local_setup.bash"; fi
cd "$ROOT"
