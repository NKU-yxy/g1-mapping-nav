#!/usr/bin/env bash
# 起导航桥，规划器接法与实机验证时一致：标称路线也用 /move_base/make_plan。
# （默认的独立静态规划器会拒绝一部分可达目标，见 docs/field-notes.md 第 4 节。）
#   ./scripts/start_bridge.sh           # 影子模式：只计算和记录，不发速度
#   ./scripts/start_bridge.sh --send    # 把速度发给运控，机器人进入 AUTO_NAV 后会走
set -euo pipefail
repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export G1_BRIDGE_EXTRA="${G1_BRIDGE_EXTRA:-_static_plan_service:=/move_base/make_plan _static_plan_type:=getplan}"
exec "$repo/bridge/run_bridge.sh" "$@"
