#!/usr/bin/env bash
# Start the WK -> Hiking bridge (ROS1 Noetic). Shadow by default.
#   ./run_bridge.sh                 # shadow: compute + log, send nothing
#   ./run_bridge.sh --send          # send to the author on 127.0.0.1:47321
#   ./run_bridge.sh --mode cmd_vel  # reshape TEB /cmd_vel instead of following the path
#   ./run_bridge.sh --passages ~/wk_maps/passages.yaml   # stairs/steps that may be crossed
# Extra ROS params: G1_BRIDGE_EXTRA='_heading_offset_deg:=0.0 _require_reloc:=true'
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ws="${WK_WS:-$here/../upstream_WK/G1Nav2D}"
send=false mode=path port="${G1_NAV_UDP_PORT:-47321}" passages="${G1_PASSAGES:-}"
while (( $# )); do
    case "$1" in
        --send) send=true ;;
        --mode) mode="$2"; shift ;;
        --port) port="$2"; shift ;;
        --passages) passages="$2"; shift ;;
        *) echo "unknown argument $1"; exit 2 ;;
    esac
    shift
done
if [[ -n "$passages" ]]; then
    [[ -f "$passages" ]] || { echo "missing $passages"; exit 2; }
    passages="$(cd -- "$(dirname -- "$passages")" && pwd)/$(basename -- "$passages")"
fi   # resolved before cd "$here"
# Never mix the Foxy environment into this shell: both ship a python tf2_ros.
unset RMW_IMPLEMENTATION CYCLONEDDS_URI ROS_DOMAIN_ID AMENT_PREFIX_PATH COLCON_PREFIX_PATH \
      ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_LOCALHOST_ONLY 2>/dev/null || true
export PYTHONPATH= LD_LIBRARY_PATH= CMAKE_PREFIX_PATH= PKG_CONFIG_PATH=
set +u
source /opt/ros/noetic/setup.bash
source "$ws/devel/setup.bash"   # fastlio.srv for /slam_reloc_check
set -u
cd "$here"
extra=()
[[ -n "$passages" ]] && extra+=(_passages_file:="$passages")
prefix=(nice -n "${G1_BRIDGE_NICE:-5}")
[[ -n "${G1_WK_CPUS:-}" ]] && prefix+=(taskset -c "$G1_WK_CPUS")
# shellcheck disable=SC2086
exec "${prefix[@]}" python3 -u "$here/wk_hiking_bridge.py" __name:=wk_hiking_bridge \
    _mode:="$mode" _send:="$send" _udp_port:="$port" ${extra[@]+"${extra[@]}"} ${G1_BRIDGE_EXTRA:-}
