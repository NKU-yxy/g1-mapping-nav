#!/usr/bin/env bash
# Serve the goal page detached (no supervising shell, nothing dies on logout).
#   ./run_web_daemon.sh /path/map.yaml [restart]
# Same page/map staging as run_web.sh, but the HTTP server and the websocket run
# as independent background processes: killing one never takes the other down.
#   http://<PC2>:8000/   page + map files
#   ws://<PC2>:9090/     /hiking_nav/* only (rosbridge if installed, else ws_ros.py)
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ws="${WK_WS:-$here/../upstream_WK/G1Nav2D}"
http_port="${G1_WEB_HTTP_PORT:-8000}"
ws_port="${G1_WEB_WS_PORT:-9090}"
(( $# >= 1 )) || { echo "usage: $0 MAP_YAML [restart]"; exit 2; }
yaml="$1"
[[ -f "$yaml" ]] || { echo "missing $yaml"; exit 2; }
image="$(sed -n 's/^[[:space:]]*image:[[:space:]]*//p' "$yaml" | head -1 | tr -d "\"'\r")"
[[ -n "$image" ]] || { echo "no image: line in $yaml"; exit 2; }
[[ "$image" = /* ]] || image="$(cd -- "$(dirname -- "$yaml")" && pwd)/$image"
[[ -f "$image" ]] || { echo "map image not found: $image"; exit 2; }

if [[ "${2:-}" == restart ]]; then
    fuser -k "$http_port/tcp" "$ws_port/tcp" 2>/dev/null || true
    sleep 1
fi

serve="$HOME/wk_hiking_web_serve"
rm -rf "$serve" && mkdir -p "$serve"
cp "$here/web/index.html" "$serve/"
sed "s|^\([[:space:]]*image:[[:space:]]*\).*|\1$(basename -- "$image")|" "$yaml" > "$serve/map.yaml"
cp "$image" "$serve/$(basename -- "$image")"

export ROS_MASTER_URI="${ROS_MASTER_URI:-http://127.0.0.1:11311}"
unset RMW_IMPLEMENTATION CYCLONEDDS_URI ROS_DOMAIN_ID AMENT_PREFIX_PATH COLCON_PREFIX_PATH \
      ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_LOCALHOST_ONLY 2>/dev/null || true
export PYTHONPATH= LD_LIBRARY_PATH= CMAKE_PREFIX_PATH= PKG_CONFIG_PATH=
set +u
source /opt/ros/noetic/setup.bash
[[ -f "$ws/devel/setup.bash" ]] && source "$ws/devel/setup.bash"
set -u

set -m
nice -n "${G1_WEB_NICE:-15}" setsid python3 -m http.server "$http_port" --bind 0.0.0.0 \
    --directory "$serve" >/tmp/wk_web_http.log 2>&1 &
if rospack find rosbridge_server >/dev/null 2>&1; then
    nice -n "${G1_WEB_NICE:-15}" setsid roslaunch "$here/launch/hiking_web.launch" port:="$ws_port" \
        >/tmp/wk_web_ws.log 2>&1 &
else
    nice -n "${G1_WEB_NICE:-15}" setsid python3 "$here/web/ws_ros.py" --port "$ws_port" --allow /hiking_nav \
        >/tmp/wk_web_ws.log 2>&1 &
fi
sleep 3
ss -ltn | grep -E ":$http_port|:$ws_port" || { echo "nothing listening, see /tmp/wk_web_*.log"; exit 1; }
echo "page: http://$(hostname -I 2>/dev/null | awk '{print $1}'):$http_port/"
