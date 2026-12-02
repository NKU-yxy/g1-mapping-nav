#!/usr/bin/env bash
# 把 wk_ws/patches/*.patch 打到 WK 工作区（catkin_make 之前）。
# 幂等：已打过的补丁会跳过；打不上的补丁立即报错并停止（不留下半套改动）。
#   ./wk_ws/apply.sh            # WK_WS=/别的/工作区 可覆盖
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ws="${WK_WS:-$here/../upstream_WK/G1Nav2D}"
[[ -d "$ws/src/fastlio2" ]] || { echo "找不到 WK 工作区：$ws（先跑 scripts/install_pc2.sh）" >&2; exit 2; }
cd "$ws/src"
for p in "$here"/patches/*.patch; do
    name="$(basename "$p")"
    if patch -p1 -R --dry-run --silent < "$p" >/dev/null 2>&1; then
        echo "已应用：$name"
    elif patch -p1 --dry-run --silent < "$p" >/dev/null 2>&1; then
        patch -p1 --silent < "$p"
        echo "应用：$name"
    else
        echo "打不上：$name（WK 版本与补丁不匹配，见 docs/field-notes.md）" >&2
        exit 1
    fi
done
echo "补丁已就绪。编译见 scripts/install_pc2.sh"
