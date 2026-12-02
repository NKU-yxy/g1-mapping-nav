# g1-mapping-nav

**让宇树 G1 在建好的地图里自己走到你点的位置。**

定位与规划基于开源项目 [WK](https://github.com/Dailywatero/WK)，实机测试时接入的运控是开源的 [Hiking in the Wild](https://project-instinct.github.io/hiking-in-the-wild)。

机器人用 Livox MID-360 雷达建图和定位。你在电脑上打开地图点一个目标，它规划路线、避开障碍、走过去。控制台支持 Windows 和 macOS。

**硬件开箱即用，不需要任何改装。** 我们用的是 Unitree G1 EDU（29 自由度），雷达、相机、机载电脑、关节和遥控器全部是原厂配置，没有加装、更换或改动任何硬件。同款机器人只需按[安装步骤](#在机器人上安装)装好软件，并接入一个[运控](#接入运控)。

![地图控制台，图中是随仓库附带的 301 办公室实测地图](docs/images/console.png)

> [!WARNING]
> 这是会让 35 kg 级人形机器人移动的代码。首次上机请使用保护架，旁边必须有人拿着遥控器随时可以断电。软件里的“停止”只是请求零速，**不是急停**。

> [!IMPORTANT]
> 仓库**不包含运动控制器**（让机器人站稳和迈步的程序）。导航输出的是速度指令，需要一个运控来执行。我们实测用的是 Hiking in the Wild，你也可以换成自己的，见[配套项目](#配套项目)和[接入运控](#接入运控)。没有它也能建图、定位、规划和仿真，只是机器人不会走。

## 先在电脑上试一下（不需要机器人）

需要 Python 3.10 以上。仿真用的是机器人上同一份导航逻辑，雷达、规划器和机器人是模拟的：

```bash
git clone https://github.com/NKU-yxy/g1-mapping-nav.git
cd g1-mapping-nav/bridge/tools
python3 mock_rosbridge.py --map ../../maps/room_301/map.yaml        # Windows 把 python3 换成 py
```

这里用的是我们实测建的 [301 办公室地图](maps/room_301/)。打开 <http://localhost:8000>，在地图上点一下，再点“发送目标”。走长路时会有一个模拟的人挡在路上，可以看到它停下、等待，然后继续。

![网页端和仿真](docs/images/web.png)

地图控制台也可以离线打开，见[控制台](#控制台windows--macos)。

## 它是怎么工作的

```mermaid
flowchart TB
    subgraph PC["你的电脑（Windows / macOS）"]
        UI["地图控制台 console/desktop<br/>或浏览器网页 bridge/web"]
    end
    subgraph PC2["机器人机载电脑 PC2（Ubuntu 20.04 + ROS Noetic）"]
        LIDAR["雷达 MID-360"] --> LOC["L1 定位 FAST-LIO + ICP<br/>我在地图的哪里？"]
        LOC --> PLAN["L1 规划 move_base<br/>走哪条路？"]
        PLAN --> BRIDGE["L2 导航桥 bridge/<br/>现在该转、该走还是该停？"]
        LIDAR -->|实时扫描，避障| BRIDGE
        CONSOLE["L3 机载控制台 console/pc2<br/>去地面、起点定位、开始前检查"] --> BRIDGE
        BRIDGE -->|"UDP 每秒 20 次：前进速度、转向速度、是否健康"| CTRL["运动控制器（不在本仓库）<br/>实测使用 Hiking in the Wild"]
    end
    UI -->|"目标点、取消"| CONSOLE
    UI -->|"目标点、取消"| BRIDGE
    REMOTE["遥控器"] -->|"按 L1 才允许自动行走"| CTRL
```

| 层 | 目录 | 回答的问题 |
|---|---|---|
| **L1 定位与规划** | `wk_ws/` | 我在哪？走哪条路？使用开源项目 [WK](https://github.com/Dailywatero/WK)，这里只有我们的 3 个补丁 |
| **L2 导航桥** | `bridge/` | 这一刻该转身、直走还是停下？ |
| **L3 控制台** | `console/` | 操作员怎么选地图、定起点、下目标？ |

三条设计原则，改代码时请保持：

1. **目标、建议、执行分开。** 控制台只提交目标，导航桥只给出速度建议，运控只有在操作员按下 L1 之后才采信。
2. **拿不准就停。** 定位丢失、雷达数据过期、程序退出，结果都是零速。
3. **动作简单。** 只有原地转和直走两种，不边走边转。好预测，也好调试。

更详细的说明在 [docs/architecture.md](docs/architecture.md)。

## 配套项目

完整跑起来需要三部分，本仓库是其中的导航：

| 项目 | 负责什么 |
|---|---|
| [g1-remote-switch](https://github.com/NKU-yxy/g1-remote-switch) | **切换运控。** 我们之前开源的工具。只用官方遥控器就能自动释放原厂运控，并启动你自己的运控，不需要 SSH |
| [Hiking in the Wild](https://project-instinct.github.io/hiking-in-the-wild) | **站立和行走。** 我们实机测试接入的开源运控，代码见 [InstinctLab](https://github.com/project-instinct/InstinctLab)（训练）和 [instinct_onboard](https://github.com/project-instinct/instinct_onboard)（机载部署） |
| **g1-mapping-nav**（本仓库） | **去哪里、怎么走。** 建图、定位、规划、避障和控制台 |

```mermaid
flowchart LR
    F["原厂运控"] -->|"g1-remote-switch<br/>自动释放并切换"| C["自己的运控<br/>例如 Hiking in the Wild"]
    N["g1-mapping-nav<br/>导航"] -->|"UDP 速度指令"| C
    C --> M["电机"]
```

三者相互独立，可以单独替换。运控需要加一小段接收速度指令的代码，见[接入运控](#接入运控)。

## 在机器人上安装

**硬件**：原厂 Unitree G1 EDU（29 自由度），不需要改装或加装传感器。使用机器人自带的 Livox 雷达（MID-360 或 MID-360S）和机载电脑 PC2。

**软件**：PC2 为 Ubuntu 20.04 + ROS Noetic，已安装 PCL、Eigen 和 GTSAM。

在 PC2 上，电机关闭时执行：

```bash
sudo apt install ros-noetic-move-base ros-noetic-global-planner ros-noetic-teb-local-planner \
  ros-noetic-map-server ros-noetic-octomap-server ros-noetic-tf2-sensor-msgs python3-scipy python3-tornado

git clone https://github.com/NKU-yxy/g1-mapping-nav.git ~/g1-mapping-nav
cd ~/g1-mapping-nav
bash bridge/pc2_preflight.sh                     # 只读检查，看看缺什么
./scripts/install_pc2.sh                         # 下载上游、打补丁、编译
cp config/robot.env.example ~/.g1_nav.env        # 本机路径、雷达型号和相机序列号，按注释修改
```

默认雷达型号是 MID-360S。如果你的是 MID-360，把 `~/.g1_nav.env` 里的 `G1_LIDAR_MODEL` 改成 `MID360`，建图、定位和桌面控制台都会使用它。实机测试用的是 MID-360S，MID-360 的配置没有上机验证。

## 第一次跑通

以下命令都在 PC2 的 `~/g1-mapping-nav` 里执行，每个长期运行的程序占一个终端。

**1. 建图。** 启动后带机器人慢慢走一圈，停稳再保存。`--capture-pose` 会记下停下时的位置，下一步定位要用。

```bash
bash bridge/run_mapping.sh
```

```bash
source /opt/ros/noetic/setup.bash && source upstream_WK/G1Nav2D/devel/setup.bash
python3 bridge/tools/save_room_map.py ~/wk_maps/my_room --capture-pose
```

打开 `map.pgm` 检查，把**台阶、楼梯口、平台边缘涂黑**。雷达看不到低矮台阶和向下的落差，只能靠地图禁行。

**2. 定位。** 机器人保持原地不动，关掉建图，然后：

```bash
./scripts/start_wk.sh ~/wk_maps/my_room/map.pcd ~/wk_maps/my_room/map.yaml exact_map_body_seed:=true
```

```bash
python3 bridge/tools/relocalize_saved_pose.py ~/wk_maps/my_room
```

**3. 影子模式。** 只计算，不发速度。先确认方向和路线都对：

```bash
./scripts/start_bridge.sh
```

```bash
./scripts/start_web.sh ~/wk_maps/my_room/map.yaml
./scripts/verify.sh
```

浏览器打开 `http://<PC2 地址>:8000`，点目标，看路线是否合理。

**4. 真正行走。** 确认无误、保护措施到位后，停掉影子模式，改用 `./scripts/start_bridge.sh --send`，再由操作员在遥控器上进入自动导航。

> 网页和 WebSocket 没有登录验证，同一网络里的人都能下发目标。只在机器人专用网络里使用，不要暴露到公网。

## 控制台（Windows / macOS）

控制台多了 3D 点云、地图库、点选起点和开始前的安全检查。代码两个系统共用，只是启动方式不同：

| | Windows：双击 `console/desktop/windows/` | macOS：双击 `console/desktop/mac/` |
|---|---|---|
| 首次安装依赖 | `00_安装依赖.cmd` | `00_安装依赖.command` |
| 打开地图 | `01_打开预览.cmd` | `01_打开预览.command` |
| 允许导航 | `02_打开导航桥.cmd` | `02_打开导航桥.command` |
| 停止 | `03_停止导航.cmd` | `03_停止导航.command` |

不连机器人也能打开预览、导入和查看地图。第一次打开显示的是 301 办公室地图，它只适用于那个房间，**在你自己的场地导航要先重新建图并导入**。连接机器人前要配置一次 SSH 密钥，步骤在 [console/README.md](console/README.md)。

> 控制台和上一节的 `start_wk.sh` 都要独占雷达，**二选一，不要同时运行**。

## 我想改……

| 想改什么 | 看哪里 | 怎么验证 |
|---|---|---|
| 行走速度、转向、到点精度 | `bridge/hiking_nav_core.py` 的 `FORWARD_MPS`、`MAX_WZ`、`FollowerParams` | `test_bridge_core.py`、`test_final_approach.py` |
| 停障距离、绕行规则 | 同文件的 `Clearance`、`NavParams` | `test_navigator.py`、`test_near_wall.py`、`test_detour_semantics.py` |
| 什么情况算定位不可信 | 同文件的 `HealthMonitor` | `test_loc_suspect.py` |
| 巡检顺序、停留、播报 | `bridge/patrol_core.py`，路线示例在 `bridge/config/` | `test_patrol_core.py` |
| 规划器参数、安全边距 | `bridge/config/*.yaml` | 影子模式 |
| 多高、多大才算障碍 | `bridge/obstacle_filter.py` 的 `FilterParams` | `test_obstacle_filter.py` |
| 控制台里地面和障碍的区分 | `console/pc2/ground_filter.py` | 控制台里对比两种雷达图层 |
| 控制台界面 | `console/pc2/index.html`、`cloud3d.js` | 离线打开预览，刷新即可 |
| 地图导入、SSH 连接 | `console/desktop/` | `console/tests/test_desktop.py` |
| 雷达安装方式、机器人 IP | `bridge/config/MID360*.json`、`bridge/launch/` | `scripts/verify.sh` |

核心逻辑不依赖 ROS，在笔记本上就能改和测：

```bash
python3 -m pip install -r console/desktop/requirements.txt
cd bridge && python3 tests/test_navigator.py
cd .. && python3 console/tests/test_desktop.py
```

`console/pc2/` 改完不用手动上传。控制台连接时会按内容生成版本号，自动装到机器人的新目录，旧版本保留。

## 接入运控

无论用 Hiking in the Wild 还是自己的策略，对接方式都一样：在运控程序里接收导航桥的速度，当作行走指令使用。

导航桥每秒向 `127.0.0.1:47321` 发 20 个 JSON 包：

```json
{"v":1,"session":"ab12cd34","seq":19794,"t":3121.87,"vx":0.5,"wz":0.0,"health":true,"why":"straight"}
```

`vx` 是前进速度（0 到 0.5 m/s），`wz` 是转向速度（±0.6 rad/s），两者不会同时非零。超过 0.3 秒没收到新包，或 `health` 为 `false`，就必须按零速处理。

[bridge/reference/nav_input.py](bridge/reference/nav_input.py) 是可以直接参考的接收端，完整约定在 [docs/interfaces.md](docs/interfaces.md)。桌面控制台的“开始导航”还会读取运控的状态文件，格式也在那里。

**配合 g1-remote-switch 使用：**

1. 按它的说明安装，在 `config/switch.json` 的 `policy.command` 里填运控的启动命令。
2. 在运控的主循环里加入 `nav_input.py` 的 `poll()` 和 `command()`。
3. 用遥控器按键事件切换“手动”和“自动导航”。例如已经在行走时，再次收到 `walk`（默认短按 `L1`）就进入自动导航。只有在自动导航状态下才采用导航桥的速度。
4. 现场流程：`L2+R2` 进入调试模式，长按 `A` 切换到自己的运控，站稳行走后进入自动导航，然后在地图上点目标。

运控启动后，`L2` 或 `R2` 是 g1-remote-switch 的急停，会断开力矩，机器人会软倒，请始终使用保护架。

## 验证到什么程度

2026 年 12 月，使用未改装的原厂 G1 EDU（29 自由度），接入 Hiking in the Wild 运控，在室内平地实测，连续 25 分钟、23 个目标点：

| 项目 | 结果 |
|---|---|
| 到达 | 11 个，到点误差中位数 0.15 m，最大 0.33 m |
| 规划失败 | 9 个，很可能是 A* 规划器回溯路径失败（后一次实跑的 36 次失败都是它），已改用 Dijkstra |
| 其他 | 3 个：转身反复超时、中途换了目标、走近后定位被标为可疑，各 1 个 |
| 定位 | 没有单次超过 0.3 m 的跳变，ICP 修正量平均 7 mm。有 1 次在速度指令为零时位姿移动了约 0.3 m，触发“定位可疑”保护，机器人保持停止，原因未确认 |
| 总行走距离 | 11.14 m |

请注意：

- 本仓库由那次的机载代码整理而来，去掉了场地数据，路径改为可配置。离线测试通过，但**整理后的版本和安装脚本还没有重新上机**，首次使用请从影子模式开始。
- 那次测试之后又改了规划器、障碍判断和终点对准（[踩坑记录](docs/field-notes.md)第 4 节），**只做过离线测试和仿真，还没有上机**。
- 没有系统测试过：楼梯、无人值守巡检、重复到点精度、拥挤环境。

遇到问题先看[现场踩坑记录](docs/field-notes.md)。

## 参考与致谢

本项目参考并使用了下面这些开源项目。它们的成果属于各自的作者，我们在此表示感谢。

| 项目 | 我们怎么用 |
|---|---|
| **[Dailywatero/WK](https://github.com/Dailywatero/WK)** | **本项目的基础。** 定位、建图和规划使用 WK 的 G1Nav2D 工作区，启动流程和系统设计也参考了它。特别感谢 |
| **Hiking in the Wild**：[项目页](https://project-instinct.github.io/hiking-in-the-wild)、[论文](https://arxiv.org/abs/2601.07718)、[InstinctLab](https://github.com/project-instinct/InstinctLab)、[instinct_onboard](https://github.com/project-instinct/instinct_onboard) | 实机测试接入的运控，由 Project Instinct 团队开发 |
| [hku-mars/FAST_LIO](https://github.com/hku-mars/FAST_LIO)、[ikd-Tree](https://github.com/hku-mars/ikd-Tree)、[IKFoM](https://github.com/hku-mars/IKFoM)、[liangheming/FASTLIO2_SAM_LC](https://github.com/liangheming/FASTLIO2_SAM_LC) | 激光惯性定位，包含在 WK 中，我们对它打了补丁 |
| [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2)、[livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) | 雷达 SDK 和驱动 |
| [pointcloud_to_laserscan](https://github.com/ros-perception/pointcloud_to_laserscan)、[ROS navigation](https://github.com/ros-planning/navigation) | 点云转激光扫描、路径规划 |

**我们自己写的部分**是导航桥（`bridge/`）、控制台（`console/`）、安装与启动脚本，以及对上游定位代码的修改。定位算法、规划算法、雷达驱动和运控都不是我们的工作。

## 许可

[MIT](LICENSE) 只适用于我们自己写的代码。上面列出的项目归原作者所有，遵循各自的许可。哪些文件改编自他人代码，见 [third_party/NOTICE.md](third_party/NOTICE.md)。
