#!/usr/bin/env bash
# Headless WK room mapping on PC2. Does not start any motion controller.
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -f "$HOME/.g1_nav.env" ]]; then source "$HOME/.g1_nav.env"; fi   # see config/robot.env.example
lidar_config="$here/config/${G1_LIDAR_MODEL:-MID360s}_config_pc2.json"
[[ -f "$lidar_config" ]] || { echo "G1_LIDAR_MODEL must be MID360 or MID360s; missing $lidar_config" >&2; exit 2; }
ws="${WK_WS:-$here/../upstream_WK/G1Nav2D}"
unset RMW_IMPLEMENTATION CYCLONEDDS_URI ROS_DOMAIN_ID AMENT_PREFIX_PATH COLCON_PREFIX_PATH \
    ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_LOCALHOST_ONLY
export PYTHONPATH= LD_LIBRARY_PATH= CMAKE_PREFIX_PATH= PKG_CONFIG_PATH=
source /opt/ros/noetic/setup.bash
source "$ws/devel/setup.bash"
exec nice -n "${G1_WK_NICE:-10}" roslaunch "$here/launch/wk_room_mapping.launch" bridge_dir:="$here" lidar_config:="$lidar_config" "$@"
