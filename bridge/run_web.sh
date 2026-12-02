#!/usr/bin/env bash
# Goal page for the WK -> Hiking bridge: open http://<PC2>:8000/ in a browser on your laptop.
#   ./run_web.sh /path/site_v1.yaml          # the same 2D map yaml given to run_wk.sh
#   env: G1_WEB_HTTP_PORT (8000), G1_WEB_WS_PORT (9090), G1_WEB_NICE (15), G1_WK_CPUS (taskset, optional)
#
# Two processes, both at low priority (the Hiking author is nice 0 and faults
# on a 100 ms tick gap):
#   * python3 http.server: the page + a copy of the map yaml/pgm (static files;
#     the map does not go through rosbridge, so no multi-MB JSON encoding on PC2)
#   * rosbridge_websocket (launch/hiking_web.launch): only /hiking_nav/* topics.
# The page only sends goals/cancel to the bridge. Whether the robot moves is
# still decided by the bridge (--send) and the author (AUTO_NAV via L1).
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ws="${WK_WS:-$here/../upstream_WK/G1Nav2D}"
http_port="${G1_WEB_HTTP_PORT:-8000}" ws_port="${G1_WEB_WS_PORT:-9090}"
(( $# == 1 )) || { echo "usage: $0 MAP_YAML"; exit 2; }
yaml="$1"
[[ -f "$yaml" ]] || { echo "missing $yaml"; exit 2; }
image="$(sed -n 's/^[[:space:]]*image:[[:space:]]*//p' "$yaml" | head -1 | tr -d "\"'\r")"
[[ -n "$image" ]] || { echo "no image: line in $yaml"; exit 2; }
[[ "$image" = /* ]] || image="$(cd -- "$(dirname -- "$yaml")" && pwd)/$image"
[[ -f "$image" ]] || { echo "map image not found: $image"; exit 2; }
case "$image" in *.pgm|*.PGM) ;; *) echo "only .pgm map images are supported by the page: $image"; exit 2 ;; esac

serve="$HOME/wk_hiking_web_serve"
rm -rf "$serve" && mkdir -p "$serve"
cp "$here/web/index.html" "$serve/"
# The page reads map.yaml and then the image named in it (basename only).
sed "s|^\([[:space:]]*image:[[:space:]]*\).*|\1$(basename -- "$image")|" "$yaml" > "$serve/map.yaml"
cp "$image" "$serve/$(basename -- "$image")"

unset RMW_IMPLEMENTATION CYCLONEDDS_URI ROS_DOMAIN_ID AMENT_PREFIX_PATH COLCON_PREFIX_PATH \
      ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_LOCALHOST_ONLY 2>/dev/null || true
export PYTHONPATH= LD_LIBRARY_PATH= CMAKE_PREFIX_PATH= PKG_CONFIG_PATH=
set +u
source /opt/ros/noetic/setup.bash
[[ -f "$ws/devel/setup.bash" ]] && source "$ws/devel/setup.bash"
set -u
# rosbridge_server is not installed on this image; web/ws_ros.py speaks the same
# v2 JSON subset for /hiking_nav/* only. Use rosbridge when it is available.
if rospack find rosbridge_server >/dev/null 2>&1; then
    ws_cmd=(roslaunch "$here/launch/hiking_web.launch" port:="$ws_port")
else
    ws_cmd=(python3 "$here/web/ws_ros.py" --port "$ws_port" --allow /hiking_nav)
fi

prefix=(nice -n "${G1_WEB_NICE:-15}")
[[ -n "${G1_WK_CPUS:-}" ]] && prefix+=(taskset -c "$G1_WK_CPUS")
"${prefix[@]}" python3 -m http.server "$http_port" --bind 0.0.0.0 --directory "$serve" &
http_pid=$!
trap 'kill "$http_pid" 2>/dev/null || true' EXIT INT TERM
echo "goal page: http://$(hostname -I 2>/dev/null | awk '{print $1}'):$http_port/   (ws port $ws_port)"
"${prefix[@]}" "${ws_cmd[@]}"
