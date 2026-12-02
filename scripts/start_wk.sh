#!/usr/bin/env bash
# 起 L1（雷达 + FAST-LIO 定位 + map_server + move_base + 静态规划器）。
#   ./scripts/start_wk.sh MAP_PCD MAP_YAML [exact_map_body_seed:=true] [更多 roslaunch 参数]
set -euo pipefail
repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
(( $# >= 2 )) || { echo "用法：$0 MAP_PCD MAP_YAML [roslaunch 参数...]" >&2; exit 2; }
exec "$repo/bridge/run_wk.sh" "$@"
