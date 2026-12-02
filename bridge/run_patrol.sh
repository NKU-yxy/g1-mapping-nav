#!/usr/bin/env bash
# Start the patrol node (ROS1 Noetic) on the frozen bundle ~/wk_maps/active.
#   ./run_patrol.sh                               # bundle = ~/wk_maps/active
#   ./run_patrol.sh _bundle:=$HOME/wk_maps/my_room
# It only publishes goals to the bridge; Hiking moves only in AUTO_NAV (operator L1).
set -euo pipefail
if [[ -f "$HOME/.g1_nav.env" ]]; then source "$HOME/.g1_nav.env"; fi   # see config/robot.env.example
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ws="${WK_WS:-$here/../upstream_WK/G1Nav2D}"
unset RMW_IMPLEMENTATION CYCLONEDDS_URI ROS_DOMAIN_ID AMENT_PREFIX_PATH COLCON_PREFIX_PATH \
      ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_LOCALHOST_ONLY 2>/dev/null || true
export PYTHONPATH= LD_LIBRARY_PATH= CMAKE_PREFIX_PATH= PKG_CONFIG_PATH=
set +u
source /opt/ros/noetic/setup.bash
source "$ws/devel/setup.bash"   # fastlio.srv for /slam_reloc
set -u
cd "$here"
exec nice -n "${G1_PATROL_NICE:-10}" python3 -u "$here/patrol_runner.py" __name:=hiking_patrol "$@"
