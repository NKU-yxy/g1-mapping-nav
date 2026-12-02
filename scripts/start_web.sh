#!/usr/bin/env bash
# 起网页（目标点 + 巡检顺序），独立后台进程，杀一个不牵连另一个。
#   ./scripts/start_web.sh MAP_YAML [restart]
# 页面：http://<PC2>:8000/   websocket：ws://<PC2>:9090/（仅 /hiking_nav/*）
set -euo pipefail
repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
(( $# >= 1 )) || { echo "用法：$0 MAP_YAML [restart]" >&2; exit 2; }
exec "$repo/bridge/run_web_daemon.sh" "$@"
