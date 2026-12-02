#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
# 本机路径都从这里来；示例见仓库 config/robot.env.example
if [[ -f "$HOME/.g1_nav.env" ]]; then source "$HOME/.g1_nav.env"; fi
export G1_ROOT="${G1_ROOT:-$HOME/g1-mapping-nav}"
export ROS_MASTER_URI=http://127.0.0.1:11396 ROS_IP=127.0.0.1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
source /opt/ros/noetic/setup.bash
source "${WK_WS:-$G1_ROOT/upstream_WK/G1Nav2D}/devel/setup.bash"
mode=${1:-preview}
# 停止必须始终可用：不依赖地图编号，也不检查地图文件。
if [[ "$mode" == stop ]]; then exec /usr/bin/python3 stop.py; fi
export G1_MAP_ID=${2:-}
[[ "$G1_MAP_ID" =~ ^[a-f0-9]{64}$ ]] || { echo '地图标识无效' >&2; exit 1; }
maproot="$HOME/wk_maps/operator_maps/$G1_MAP_ID"
for file in map.json map.pcd nav_occupancy.yaml map.png map3d.bin; do
    [[ -s "$maproot/$file" ]] || { echo "地图尚未完整安装：$file" >&2; exit 1; }
done
grid_yaml="$maproot/nav_occupancy.yaml"
assert_current_map(){
    local active
    if ! active=$(rosparam get /g1_operator/map_id 2>/dev/null); then
        if ! rosnode list >/dev/null 2>&1; then
            echo '机载预览 ROS 服务已退出，请重新点击「连接机器人预览」' >&2; exit 1
        fi
        active=''
    fi
    [[ "$active" == "$G1_MAP_ID" ]] || { echo '当前规划器属于另一张地图，请关闭旧预览和导航桥' >&2; exit 1; }
}
case "$mode" in
origin)
    assert_current_map
    exec 9>"/tmp/g1-operator-bridge-$UID.lock"
    flock -n 9 || { echo '请先关闭导航桥，再进行定位'; exit 1; }
    if (( $# < 5 || $# > 6 )); then
        echo '请在地图中指定当前机身 X、Y、朝向（弧度），可附地面 Z'; exit 1
    fi
    if rosnode list | grep -Fxq /wk_hiking_bridge; then echo '请在打开导航桥前执行起点定位'; exit 1; fi
    rosnode list | grep -Fxq /corridor_operator_preview || { echo '请先打开该地图的预览'; exit 1; }
    rosparam set /g1_operator/localized_map pending
    rosparam set /g1_operator/origin_epoch "$(cat /proc/sys/kernel/random/uuid)"
    /usr/bin/python3 fit_origin.py "${@:3}"
    exec /usr/bin/python3 locate.py ;;
bridge)
    assert_current_map
    [[ "$(rosparam get /g1_operator/localized_map 2>/dev/null)" == "$G1_MAP_ID" ]] || { echo '请先在选中的地图上定位'; exit 1; }
    exec 9>"/tmp/g1-operator-bridge-$UID.lock"
    flock -n 9 || { echo '导航桥窗口已打开'; exit 1; }
    if rosnode list | grep -Fxq /wk_hiking_bridge; then echo '已有导航桥，本窗口不重复启动'; exit 1; fi
    rosservice type /move_base/make_plan | grep -Fxq nav_msgs/GetPlan || { echo '请先打开预览'; exit 1; }
    export G1_BRIDGE_EXTRA='/scan:=/corridor_navigation/scan /scan_high:=/corridor_navigation/scan_high _static_plan_service:=/static_planner/planner/make_plan _static_plan_type:=getplan _heading_offset_deg:=0 _localization_check:=icp'
    exec bash "$G1_ROOT/bridge/run_bridge.sh" --send ;;
preview) exec 3>&1 1>&2 4<&0 ;;
*) exit 2 ;;
esac
exec 8>"/tmp/g1-operator-preview-$UID.lock"
flock -n 8 || { echo '控制台已在运行'; exit 1; }
children=()
cleanup(){
    trap - EXIT HUP INT TERM
    for child in "${children[@]}"; do kill -TERM "$child" 2>/dev/null || true; done
    wait || true
}
trap cleanup EXIT
trap 'exit 0' HUP INT TERM
nodes=$(rosnode list 2>/dev/null || true)
if grep -Eq '^/(localizer_node|map_server|move_base|static_planner|wk_hiking_bridge)$' <<<"$nodes"; then
    assert_current_map
    echo '旧地图节点仍在运行。关闭旧预览和导航桥，待其退出后再连接导入的地图。'; exit 1
fi
if ! grep -Fxq /localizer_node <<<"$nodes"; then
    lidar_config="$G1_ROOT/bridge/config/${G1_LIDAR_MODEL:-MID360s}_config_pc2.json"
    [[ -f "$lidar_config" ]] || { echo "G1_LIDAR_MODEL 只能是 MID360 或 MID360s，找不到 $lidar_config" >&2; exit 1; }
    if pgrep -f '[l]ivox_ros_driver2_node' >/dev/null; then
        echo '检测到机载已有其他 ROS 会话正在占用 Mid-360 雷达（如 wk_hiking_nav），请先停止旧进程再连接预览' >&2
        exit 1
    fi
    roslaunch -p 11396 "$PWD/preview.launch" "grid_yaml:=$grid_yaml" "map_id:=$G1_MAP_ID" "lidar_config:=$lidar_config" >preview.log 2>&1 & children+=($!)
fi
for i in {1..45}; do rosservice type /static_planner/planner/make_plan >/dev/null 2>&1 && break; sleep .35; done
if ! rosservice type /move_base/make_plan >/dev/null 2>&1; then
    roslaunch -p 11396 "$PWD/planning.launch" >planning.log 2>&1 & children+=($!)
fi
if ! pgrep -f '[p]ython3 .*rgb_uvc_preview.py' >/dev/null; then
    /usr/bin/python3 rgb_uvc_preview.py >rgb.log 2>&1 & children+=($!)
fi
# 深度画面只用于显示；没有配置相机序列号就跳过，其余功能不受影响。
if [[ -n "${G1_DEPTH_SERIAL:-}" ]]; then
    "${G1_STOCK_PY:-$HOME/g1_runtime/venv/bin/python}" -B -u depth_preview.py >depth.log 2>&1 & children+=($!)
fi
G1_OPERATOR_STDIO=1 /usr/bin/python3 -u sensors.py <&4 >console.log 2>&1 & server=$!
children+=($server)
echo '预览 http://127.0.0.1:18768  关闭前请先按停止导航'
wait "$server"
