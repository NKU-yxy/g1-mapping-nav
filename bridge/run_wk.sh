#!/usr/bin/env bash
# Start WK localization + planning (ROS1 Noetic) without the Foxy environment.
#   ./run_wk.sh /path/map.pcd /path/site_v1.yaml [extra roslaunch args, e.g. start_lidar:=false]
#   env: G1_WK_NICE (default 10), G1_WK_CPUS (taskset core list, default unset)
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -f "$HOME/.g1_nav.env" ]]; then source "$HOME/.g1_nav.env"; fi   # see config/robot.env.example
lidar_config="$here/config/${G1_LIDAR_MODEL:-MID360s}_config_pc2.json"
[[ -f "$lidar_config" ]] || { echo "G1_LIDAR_MODEL must be MID360 or MID360s; missing $lidar_config" >&2; exit 2; }
ws="${WK_WS:-$here/../upstream_WK/G1Nav2D}"
if (( $# < 2 )); then
    echo "usage: $0 MAP_PCD MAP_YAML [roslaunch args...]"; exit 2
fi
pcd="$1" yaml="$2"; shift 2
[[ -f "$pcd" ]] || { echo "missing $pcd"; exit 2; }
[[ -f "$yaml" ]] || { echo "missing $yaml"; exit 2; }
unset RMW_IMPLEMENTATION CYCLONEDDS_URI ROS_DOMAIN_ID AMENT_PREFIX_PATH COLCON_PREFIX_PATH \
      ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_LOCALHOST_ONLY 2>/dev/null || true
export PYTHONPATH= LD_LIBRARY_PATH= CMAKE_PREFIX_PATH= PKG_CONFIG_PATH=
set +u
source /opt/ros/noetic/setup.bash
source "$ws/devel/setup.bash"
set -u
# Lower priority than the Hiking author (nice 0): WK must never steal its 20 ms
# ticks. G1_WK_CPUS (e.g. "4-7") additionally pins WK to those cores; pick them
# after N2 shows which cores the author runs on (ps -o psr / top).
prefix=(nice -n "${G1_WK_NICE:-10}")
[[ -n "${G1_WK_CPUS:-}" ]] && prefix+=(taskset -c "$G1_WK_CPUS")
exec "${prefix[@]}" roslaunch "$here/launch/wk_hiking_nav.launch" bridge_dir:="$here" lidar_config:="$lidar_config" pcd_path:="$pcd" map_yaml:="$yaml" "$@"
