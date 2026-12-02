#!/usr/bin/env bash
# 在 PC2 上准备 L1：取 WK 上游 → 打补丁 → 编译雷达驱动、定位和规划相关的包。
# 只写本仓库目录，不装系统包、不改 /usr/local。机器人电机关闭时运行（编译会占满 CPU）。
#   ./scripts/install_pc2.sh
set -euo pipefail
repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
wk="$repo/upstream_WK" ws="$repo/upstream_WK/G1Nav2D"
wk_ref=1e88d434bfa2481242e540dbed10f95521f525b3      # 补丁基于这个提交
sdk="$repo/upstream_WK/Livox-SDK2-1.3.1"             # 支持 MID-360S 的版本
jobs="${JOBS:-2}"

[[ -f /opt/ros/noetic/setup.bash ]] || { echo "先安装 ROS Noetic" >&2; exit 2; }
# 不要混入 ROS 2 环境
unset RMW_IMPLEMENTATION AMENT_PREFIX_PATH COLCON_PREFIX_PATH ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION || true
export PYTHONPATH= LD_LIBRARY_PATH= CMAKE_PREFIX_PATH=

if [[ ! -d "$wk/.git" ]]; then
    echo "== 取 WK 上游 ${wk_ref:0:7}"
    git clone https://github.com/Dailywatero/WK.git "$wk"
    git -C "$wk" checkout --quiet "$wk_ref"
    rm -rf "$ws/build" "$ws/devel"                   # 上游自带的 x86 产物，ARM 上不能用
fi
[[ -d "$sdk" ]] || git clone --depth 1 --branch v1.3.1 https://github.com/Livox-SDK/Livox-SDK2.git "$sdk"
manifest="$ws/src/livox_ros_driver2/package.xml"     # 上游缺 ROS 1 清单，从官方同版本取
[[ -s "$manifest" ]] || curl -fsSL -o "$manifest" \
    https://raw.githubusercontent.com/Livox-SDK/livox_ros_driver2/1.2.4/package_ROS1.xml

echo "== 打补丁"
WK_WS="$ws" bash "$repo/wk_ws/apply.sh"

echo "== 编译 Livox SDK（静态库，只给本项目用）"
cmake -S "$sdk" -B "$sdk/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$sdk/build" --target livox_lidar_sdk_static -j "$jobs"

echo "== 编译 ROS 工作区"
set +u; source /opt/ros/noetic/setup.bash; set -u
cd "$ws"
args=(-DROS_EDITION=ROS1 -DCATKIN_ENABLE_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
      "-DLIVOX_LIDAR_SDK_INCLUDE_DIR=$sdk/include"
      "-DLIVOX_LIDAR_SDK_LIBRARY=$sdk/build/sdk_core/liblivox_lidar_sdk_static.a")
catkin_make "${args[@]}" -DCATKIN_WHITELIST_PACKAGES=livox_ros_driver2 -j"$jobs"
# 逐个目标编译：xju_pnc 等包里还有本项目用不到、也不一定能编过的目标
for target in fastlio_generate_messages_cpp fastlio_generate_messages_py map_builder_node localizer_node \
              costmap_clear pointcloud_to_laserscan_node body2any_pointcloud; do
    catkin_make "${args[@]}" '-DCATKIN_WHITELIST_PACKAGES=livox_ros_driver2;fastlio;pointcloud_to_laserscan;tool;xju_pnc' \
        "$target" -j"$jobs"
done
[[ -x devel/lib/fastlio/localizer_node ]] || { echo "localizer_node 没有生成" >&2; exit 1; }

echo
echo "完成。下一步：cp config/robot.env.example ~/.g1_nav.env 并按需修改，然后建图（见 README）。"
