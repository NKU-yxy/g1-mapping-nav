# g1-mapping-nav

**让宇树 G1 在建好的地图里自己走到你点的位置。**

机器人用 Livox MID-360 雷达建图和定位。你在电脑上打开地图点一个目标，它规划路线、避开障碍、走过去。控制台支持 Windows 和 macOS。

![地图控制台，图中是随仓库附带的虚构示例地图](docs/images/console.png)

> [!WARNING]
> 这是会让 35 kg 级人形机器人移动的代码。首次上机请使用保护架，旁边必须有人拿着遥控器随时可以断电。软件里的“停止”只是请求零速，**不是急停**。

> [!IMPORTANT]
> 仓库**不包含运动控制器**（让机器人站稳和迈步的程序）。导航输出的是速度指令，你需要自己的控制器来执行，接口和参考代码见[接入你自己的运控](#接入你自己的运控)。没有它也能建图、定位、规划和仿真，只是机器人不会走。

## 先在电脑上试一下（不需要机器人）

需要 Python 3.10 以上。仿真用的是机器人上同一份导航逻辑，雷达、规划器和机器人是模拟的：

```bash
git clone https://github.com/<你的用户名>/g1-mapping-nav.git
cd g1-mapping-nav/bridge/tools
python3 mock_rosbridge.py        # Windows 用 py mock_rosbridge.py
```

打开 <http://localhost:8000>，在地图上点一下，再点“发送目标”。走长路时会有一个模拟的人挡在路上，可以看到它停下、等待，然后继续。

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
        BRIDGE -->|"UDP 每秒 20 次：前进速度、转向速度、是否健康"| CTRL["运动控制器（不在本仓库）"]
    end
    UI -->|"目标点、取消"| CONSOLE
    UI -->|"目标点、取消"| BRIDGE
    REMOTE["遥控器"] -->|"按 L1 才允许自动行走"| CTRL
```

| 层 | 目录 | 回答的问题 |
|---|---|---|
| **L1 定位与规划** | `wk_ws/` | 我在哪？走哪条路？上游项目加 3 个补丁 |
| **L2 导航桥** | `bridge/` | 这一刻该转身、直走还是停下？ |
| **L3 控制台** | `console/` | 操作员怎么选地图、定起点、下目标？ |

三条设计原则，改代码时请保持：

1. **目标、建议、执行分开。** 控制台只提交目标，导航桥只给出速度建议，运控只有在操作员按下 L1 之后才采信。
2. **拿不准就停。** 定位丢失、雷达数据过期、程序退出，结果都是零速。
3. **动作简单。** 只有原地转和直走两种，不边走边转。好预测，也好调试。

更详细的说明在 [docs/architecture.md](docs/architecture.md)。

## 在机器人上安装

**需要**：G1 EDU（29 自由度）、Livox MID-360 或 MID-360S、PC2 为 Ubuntu 20.04 + ROS Noetic、已安装 PCL、Eigen 和 GTSAM。

在 PC2 上，电机关闭时执行：

```bash
sudo apt install ros-noetic-move-base ros-noetic-global-planner ros-noetic-teb-local-planner \
  ros-noetic-map-server ros-noetic-octomap-server ros-noetic-tf2-sensor-msgs python3-scipy python3-tornado

git clone https://github.com/<你的用户名>/g1-mapping-nav.git ~/g1-mapping-nav
cd ~/g1-mapping-nav
bash bridge/pc2_preflight.sh                     # 只读检查，看看缺什么
./scripts/install_pc2.sh                         # 下载上游、打补丁、编译
cp config/robot.env.example ~/.g1_nav.env        # 本机路径和相机序列号，按注释修改
```

MID-360（非 S 型号）在启动建图和定位时要加 `lidar_config:=$HOME/g1-mapping-nav/bridge/config/MID360_config_pc2.json`。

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

不连机器人也能打开预览、导入和查看地图。连接机器人前要配置一次 SSH 密钥，步骤在 [console/README.md](console/README.md)。

> 控制台和上一节的 `start_wk.sh` 都要独占雷达，**二选一，不要同时运行**。

## 我想改……

| 想改什么 | 看哪里 | 怎么验证 |
|---|---|---|
| 行走速度、转向、到点精度 | `bridge/hiking_nav_core.py` 的 `FORWARD_MPS`、`MAX_WZ`、`FollowerParams` | `test_bridge_core.py` |
| 停障距离、绕行规则 | 同文件的 `Clearance`、`NavParams` | `test_navigator.py`、`test_detour_semantics.py` |
| 什么情况算定位不可信 | 同文件的 `HealthMonitor` | `test_loc_suspect.py` |
| 巡检顺序、停留、播报 | `bridge/patrol_core.py`，路线示例在 `bridge/config/` | `test_patrol_core.py` |
| 规划器参数、安全边距 | `bridge/config/*.yaml` | 影子模式 |
| 地面和障碍的区分 | `console/pc2/ground_filter.py` | 控制台里对比两种雷达图层 |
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

## 接入你自己的运控

导航桥每秒向 `127.0.0.1:47321` 发 20 个 JSON 包：

```json
{"v":1,"session":"ab12cd34","seq":19794,"t":3121.87,"vx":0.5,"wz":0.0,"health":true,"why":"straight"}
```

`vx` 是前进速度（0 到 0.5 m/s），`wz` 是转向速度（±0.6 rad/s），两者不会同时非零。超过 0.3 秒没收到新包，或 `health` 为 `false`，就必须按零速处理。

[bridge/reference/nav_input.py](bridge/reference/nav_input.py) 是可以直接参考的接收端，完整约定在 [docs/interfaces.md](docs/interfaces.md)。桌面控制台的“开始导航”还会读取运控的状态文件，格式也在那里。

## 验证到什么程度

2026 年 12 月，一次室内平地实测，连续 25 分钟、23 个目标点：

| 项目 | 结果 |
|---|---|
| 到达 | 11 个，到点误差中位数 0.15 m，最大 0.33 m |
| 规划失败 | 6 个，多因机器人贴近障碍，起点被判为不可通行 |
| 其他 | 6 个，重复尝试或中途打断 |
| 定位 | 全程无跳变，ICP 修正量平均 7 mm |
| 总行走距离 | 11.14 m |

请注意：

- 那次使用的是**网页端加导航桥**。桌面控制台只用到了起点定位，它的“开始导航”流程不在这次测试范围内。
- 本仓库由那次的机载代码整理而来，去掉了场地数据，路径改为可配置。离线测试通过，但**整理后的版本和安装脚本还没有重新上机**，首次使用请从影子模式开始。
- 没有系统测试过：楼梯、无人值守巡检、重复到点精度、拥挤环境。

遇到问题先看[现场踩坑记录](docs/field-notes.md)。

## 许可

[MIT](LICENSE)。第三方组件见 [third_party/NOTICE.md](third_party/NOTICE.md)。本项目与宇树科技、Livox 没有隶属关系。
