# 第三方代码说明

根目录的 [MIT 许可](../LICENSE)只适用于本项目作者自己写的代码。下面这些内容属于各自的作者，遵循各自的许可。

## 仓库里改编自他人代码的文件

| 文件 | 来源 | 原许可 |
|---|---|---|
| `wk_ws/patches/0001`、`0002` | 修改的是 [liangheming/FASTLIO2_SAM_LC](https://github.com/liangheming/FASTLIO2_SAM_LC)（取自 [WK](https://github.com/Dailywatero/WK)）。补丁中的原有代码归原作者，新增的改动是我们写的 | MIT，见 [licenses/fastlio2-MIT.txt](licenses/fastlio2-MIT.txt) |
| `wk_ws/patches/0003` | 修改的是 [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) 的编译文件 | 见 [licenses/livox_ros_driver2.txt](licenses/livox_ros_driver2.txt) |
| `bridge/config/MID360*.json`、`bridge/launch/pc2_mid360.launch` | 参考 livox_ros_driver2 的示例配置和启动文件 | 同上 |
| `bridge/launch/wk_hiking_nav.launch`、`wk_room_mapping.launch`，`console/pc2/preview.launch`、`planning.launch` | 参考 [WK](https://github.com/Dailywatero/WK) 的启动流程 | WK 仓库根目录没有许可文件，其 README 写明“本项目仅供学习交流，请遵守相关开源协议” |
| `bridge/config/static_planner.yaml`、`move_base_overrides.yaml` | 部分参数（如机器人轮廓）取自 WK 的 `movebase/param/costmap_params.yaml` | 同上 |
| `console/pc2/high.launch`，以及 `wk_hiking_nav.launch` 中对应的一段 | 参考 [pointcloud_to_laserscan](https://github.com/ros-perception/pointcloud_to_laserscan) 的启动参数（经由 WK） | BSD，见 [licenses/pointcloud_to_laserscan-BSD.txt](licenses/pointcloud_to_laserscan-BSD.txt) |

## 只使用、没有包含在仓库里的项目

| 项目 | 用途 |
|---|---|
| [WK](https://github.com/Dailywatero/WK) | 定位、建图、规划的 ROS 工作区，由安装脚本从原仓库下载。没有整体许可，各子目录许可不同 |
| [FAST_LIO](https://github.com/hku-mars/FAST_LIO) | WK 中 fastlio2 所基于的算法。GPL-2.0 |
| [ikd-Tree](https://github.com/hku-mars/ikd-Tree)、[IKFoM](https://github.com/hku-mars/IKFoM) | 源码包含在 WK 的 fastlio2 目录里，编译时会用到。两者的官方仓库都是 GPL-2.0 |
| [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) | 雷达 SDK，由安装脚本下载 |
| [InstinctLab](https://github.com/project-instinct/InstinctLab)、[instinct_onboard](https://github.com/project-instinct/instinct_onboard) | Hiking in the Wild 运控，实机测试时接入。InstinctLab 采用 CC BY-NC 4.0，不允许商用；instinct_onboard 没有许可文件，使用前请向作者确认 |
| [unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python) | 语音播报时调用 |
| ROS Noetic、NumPy、SciPy、Pillow、PyYAML、Tornado、OpenCV、GStreamer、librealsense | 运行依赖 |

> **分发编译产物前请注意。** 本仓库只包含补丁，WK 源码由使用者自己下载和编译。fastlio2 目录虽然附了 MIT 许可，但里面带有上述 GPL-2.0 项目的代码。如果你要分发编译好的程序或机器人系统镜像，请自行确认并遵守 GPL-2.0 的要求。

本项目与上述项目的作者、宇树科技和 Livox 没有隶属关系。如果署名有遗漏或错误，欢迎提 issue，我们会尽快更正。
