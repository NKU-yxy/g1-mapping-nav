# 第三方组件

本仓库自己的代码使用 MIT 许可。以下组件**没有**打包进来，由安装脚本从原处获取，各自遵守自己的许可。

| 组件 | 用途 | 本仓库里有什么 |
|---|---|---|
| [WK / G1Nav2D](https://github.com/Dailywatero/WK) | 定位、建图、规划的 ROS 工作区 | 只有补丁。上游仓库根目录没有许可文件，使用或再分发它的源码前请自行确认 |
| fastlio2（在 WK 内，MIT，© 2024 liangheming） | 激光惯性定位 | `wk_ws/patches/0001`、`0002`，含少量上下文代码，许可见 `licenses/fastlio2-MIT.txt` |
| [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) | 雷达驱动 | `wk_ws/patches/0003` 和按官方格式写的雷达配置，许可见 `licenses/livox_ros_driver2.txt` |
| [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) | 雷达 SDK | 无 |
| ROS Noetic、move_base、global_planner、NumPy、SciPy、Pillow、PyYAML、Tornado、OpenCV、GStreamer | 运行依赖 | 无 |
| Unitree SDK | 语音播报 | 只有调用，没有 SDK 代码 |

运动控制器及其策略权重不包含在本仓库内。实机测试使用的是开源的
[Hiking in the Wild](https://project-instinct.github.io/hiking-in-the-wild)，其训练代码
[InstinctLab](https://github.com/project-instinct/InstinctLab) 采用 CC BY-NC 4.0（不允许商用）。
