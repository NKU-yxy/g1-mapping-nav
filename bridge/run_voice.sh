#!/usr/bin/env bash
# Voice relay (UDP 127.0.0.1:47910 -> TtsMaker) in the stock Unitree venv, same DDS
# environment as start_direct.sh. Voice only: it never touches motion.
set -euo pipefail
if [[ -f "$HOME/.g1_nav.env" ]]; then source "$HOME/.g1_nav.env"; fi   # see config/robot.env.example
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
py="${G1_STOCK_PY:-$HOME/g1_runtime/venv/bin/python}"
set +u
source /opt/ros/foxy/setup.bash
source $HOME/cyclonedds_ws/install/local_setup.bash
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=$HOME/cyclonedds_ws/cyclonedds.xml
export ROS_DOMAIN_ID=0
exec nice -n 15 "$py" -B -u "$here/tools/voice_udp.py" --iface "${G1_VOICE_IFACE:-eth0}" "$@"
