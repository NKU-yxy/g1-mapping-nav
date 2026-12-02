#!/usr/bin/env bash
# Read-only PC2 check before building/running WK + the bridge. Changes nothing.
#   bash pc2_preflight.sh > preflight_$(date +%Y%m%dT%H%M%S).txt 2>&1
set -u
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ws="${WK_WS:-$here/../upstream_WK/G1Nav2D}"
say() { printf '\n== %s\n' "$*"; }

say "host"
uname -a; cat /etc/os-release | grep -E '^(NAME|VERSION)='; nproc; free -h | head -2
say "thermal zones (C)"
for z in /sys/class/thermal/thermal_zone*/temp; do printf '%s %s\n' "$(cat "${z%/temp}/type")" "$(( $(cat "$z") / 1000 ))"; done 2>/dev/null
say "load"
uptime; top -bn1 | head -15

say "ROS1 Noetic"
[[ -f /opt/ros/noetic/setup.bash ]] && echo "noetic: present" || echo "noetic: MISSING"
for p in move-base global-planner teb-local-planner map-server pcl-ros tf2-sensor-msgs \
         costmap-2d navfn clear-costmap-recovery pcl-conversions tf2-ros pointcloud-to-laserscan; do
    dpkg -s "ros-noetic-$p" >/dev/null 2>&1 && echo "ros-noetic-$p: ok" || echo "ros-noetic-$p: MISSING"
done
say "native libs"
ls /usr/local/lib/liblivox_lidar_sdk_* 2>/dev/null || echo "Livox-SDK2: MISSING (/usr/local/lib/liblivox_lidar_sdk_*)"
ls -d /usr/local/include/gtsam 2>/dev/null || ls -d /usr/include/gtsam 2>/dev/null || echo "GTSAM headers: MISSING"
dpkg -s libpcl-dev >/dev/null 2>&1 && echo "libpcl-dev: ok" || echo "libpcl-dev: MISSING"
dpkg -s libeigen3-dev >/dev/null 2>&1 && echo "libeigen3-dev: ok" || echo "libeigen3-dev: MISSING"

say "WK workspace"
echo "ws=$ws"
[[ -d "$ws/src" ]] && ls "$ws/src" || echo "workspace src MISSING"
for f in "$ws"/devel/lib/*.so; do [[ -e "$f" ]] && file "$f"; done 2>/dev/null | head
echo "(x86-64 .so files above = the repository's own build output; remove build/ devel/ before catkin_make)"

say "lidar"
ping -c 2 -W 1 192.168.123.120 | tail -2
echo "UDP sockets on livox host ports 56101 56201 56301 56401 (who already listens):"
ss -uanp 2>/dev/null | grep -E ':(56101|56201|56301|56401)\b' || echo "  none"
echo "official lidar_driver / unitree_slam processes:"
pgrep -af 'lidar_driver|unitree_slam|livox' || echo "  none"

say "CPU use per core and where the Hiking author runs (psr = core)"
ps -eo pid,psr,ni,pcpu,comm --sort=-pcpu | head -12
pgrep -f g1_persistent >/dev/null && ps -o pid,psr,ni,pcpu,args -p "$(pgrep -f g1_persistent | head -1)"

say "bridge UDP port ${G1_NAV_UDP_PORT:-47321}"
ss -uanp 2>/dev/null | grep -E ":${G1_NAV_UDP_PORT:-47321}\b" || echo "  free"

say "goal page (run_web.sh)"
dpkg -s ros-noetic-rosbridge-server >/dev/null 2>&1 && echo "ros-noetic-rosbridge-server: ok" \
    || echo "ros-noetic-rosbridge-server: MISSING (sudo apt install ros-noetic-rosbridge-server)"
echo "TCP ports ${G1_WEB_HTTP_PORT:-8000} (page) and ${G1_WEB_WS_PORT:-9090} (rosbridge):"
ss -ltnp 2>/dev/null | grep -E ":(${G1_WEB_HTTP_PORT:-8000}|${G1_WEB_WS_PORT:-9090})\b" || echo "  free"
echo "PC2 addresses a laptop could open the page on:"
ip -4 -o addr show 2>/dev/null | awk '{print "  " $2 " " $4}'
command -v ufw >/dev/null && sudo -n ufw status 2>/dev/null | head -3

say "Hiking service"
systemctl --user is-enabled g1-hiking-v1-direct.service 2>&1
systemctl --user is-active g1-hiking-v1-direct.service 2>&1
pgrep -af 'g1_persistent|persistent_supervisor|service_v1' || echo "  no Hiking process"
say "done (nothing was changed)"
