#!/usr/bin/env bash
# 只读自检：ROS 栈 / 定位 / 地图 / 规划 / 桥接 / 网页 逐项打勾。
# 不发布任何速度、不动机器人。可以在机器人使能时跑（负载很轻）。
#   ./scripts/verify.sh [MAP_ID]      # MAP_ID 用于核对控制台地图，可省略
set +e
export ROS_MASTER_URI="${ROS_MASTER_URI:-http://127.0.0.1:11311}"
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash 2>/dev/null
repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
ws="${WK_WS:-$repo/upstream_WK/G1Nav2D}"
[[ -f "$ws/devel/setup.bash" ]] && source "$ws/devel/setup.bash" 2>/dev/null
pass=0; fail=0; warn=0
ok(){ printf '  \033[32m✓\033[0m %s\n' "$*"; pass=$((pass+1)); }
ng(){ printf '  \033[31m✗\033[0m %s\n' "$*"; fail=$((fail+1)); }
wn(){ printf '  \033[33m!\033[0m %s\n' "$*"; warn=$((warn+1)); }

echo "== ROS 主节点：$ROS_MASTER_URI"
rosnode list >/dev/null 2>&1 || { ng "连不上 ROS master（roslaunch 没起？ROS_MASTER_URI 不对？）"; exit 1; }
nodes="$(rosnode list 2>/dev/null)"
for n in /livox_lidar_publisher2 /localizer_node /map_server; do
    grep -Fxq "$n" <<<"$nodes" && ok "$n 在跑" || ng "$n 不在（雷达/定位/地图缺一不可）"
done
grep -Fxq /move_base <<<"$nodes" && ok "/move_base 在跑" || wn "/move_base 不在（只差规划时会出现）"

echo "== 传感器"
hz="$(timeout 5 rostopic hz /scan 2>/dev/null | awk '/average rate/{print $3; exit}')"
[[ -n "$hz" ]] && ok "/scan ${hz} Hz" || ng "/scan 没有数据（雷达被别的进程占用？）"
st="$(timeout 3 rostopic echo -n1 /obstacle_filter/status 2>/dev/null | sed -n 's/.*data: "\(.*\)"/\1/p')"
case "$st" in
    *'floor\": \"fit'*) ok "障碍筛选正常：$st" ;;
    "") wn "障碍筛选没起（height_filter:=false 时正常）" ;;
    *) wn "障碍筛选没有拟合出地面：$st" ;;
esac
timeout 3 rostopic echo -n1 /map_2d >/dev/null 2>&1 && ok "/map_2d 有地图" || ng "/map_2d 没有地图"

echo "== 定位"
tf="$(timeout 4 rosrun tf tf_echo map body 2>/dev/null | tail -1)"
[[ -n "$tf" ]] && ok "TF map→body 存在：$tf" || ng "TF map→body 不存在（还没重定位）"
st="$(timeout 4 rostopic echo -n1 /localizer/icp_status 2>/dev/null | sed -n 's/.*data: "\(.*\)"/\1/p')"
if [[ -n "$st" ]]; then
    python3 - "$st" <<'PY' && pass=$((pass+1)) || { echo "     原始：$st"; fail=$((fail+1)); }
import json,sys
d=json.loads(sys.argv[1].replace('\\"','"'))
good = d.get("ok") and d.get("kind")=="track" and d.get("corr_m",1)<=0.10
print('  \033[32m✓\033[0m ICP %s ok=%s score=%.4f corr=%.1f mm' % (d.get("kind"), d.get("ok"), d.get("score",-1), 1000*d.get("corr_m",-1)) if good else '  \033[31m✗\033[0m ICP 未跟踪：%s' % d)
sys.exit(0 if good else 1)
PY
else
    ng "/localizer/icp_status 没有消息（定位补丁没打？见 wk_ws/patches/）"
fi

echo "== 规划"
for s in /static_planner/planner/make_plan /move_base/make_plan; do
    t="$(rosservice type "$s" 2>/dev/null)"
    [[ -n "$t" ]] && ok "$s（$t）" || wn "$s 不存在"
done
echo "== 桥接 / 网页"
grep -Fxq /wk_hiking_bridge <<<"$nodes" && ok "/wk_hiking_bridge 在跑" || wn "桥接没起（只看定位可以忽略）"
curl -sf -m 4 -o /dev/null "http://127.0.0.1:8000/" && ok "网页 8000 可访问" || wn "网页 8000 没起"

echo
printf '总计：%d 通过，%d 失败，%d 警告\n' "$pass" "$fail" "$warn"
(( fail == 0 )) || exit 1
