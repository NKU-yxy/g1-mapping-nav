# 第三方代码说明

根目录的 [MIT 许可](../LICENSE)只适用于本项目作者自己写的代码。下面这些内容属于各自的作者，遵循各自的许可。

## 仓库里改编自他人代码的文件

| 文件 | 来源 | 原许可 |
|---|---|---|
| `wk_ws/patches/0001`、`0002` | 修改的是 [liangheming/FASTLIO2_SAM_LC](https://github.com/liangheming/FASTLIO2_SAM_LC)（取自 [WK](https://github.com/Dailywatero/WK)）。补丁中的原有代码归原作者，新增的改动是我们写的 | MIT，见 [licenses/fastlio2-MIT.txt](licenses/fastlio2-MIT.txt) |
| `wk_ws/patches/0003` | 修改的是 [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) 的编译文件 | 见 [licenses/livox_ros_driver2.txt](licenses/livox_ros_driver2.txt) |
| `bridge/config/MID360*.json`、`bridge/launch/pc2_mid360.launch` | 参考 livox_ros_driver2 的示例配置和启动文件 | 同上 |
| `bridge/launch/wk_hiking_nav.launch`、`wk_room_mapping.launch`，`console/pc2/preview.launch`、`planning.launch` | 参考 [WK](https://github.com/Dailywatero/WK) 的启动流程 | WK 仓库根目录没有许可文件 |
| `console/pc2/high.launch`，以及 `wk_hiking_nav.launch` 中对应的一段 | 参考 [pointcloud_to_laserscan](https://github.com/ros-perception/pointcloud_to_laserscan) 的启动参数（经由 WK） | BSD |

## 只使用、没有包含在仓库里的项目

| 项目 | 用途 |
|---|---|
| [WK](https://github.com/Dailywatero/WK) | 定位、建图、规划的 ROS 工作区，由安装脚本从原仓库下载 |
| [FAST_LIO](https://github.com/hku-mars/FAST_LIO) | WK 中 fastlio2 所基于的算法 |
| [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) | 雷达 SDK，由安装脚本下载 |
| [InstinctLab](https://github.com/project-instinct/InstinctLab)、[instinct_onboard](https://github.com/project-instinct/instinct_onboard) | Hiking in the Wild 运控，实机测试时接入。InstinctLab 采用 CC BY-NC 4.0，不允许商用 |
| [unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python) | 语音播报时调用 |
| ROS Noetic、NumPy、SciPy、Pillow、PyYAML、Tornado、OpenCV、GStreamer、librealsense | 运行依赖 |

本项目与上述项目的作者、宇树科技和 Livox 没有隶属关系。如果署名有遗漏或错误，欢迎提 issue，我们会尽快更正。
