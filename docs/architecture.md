# 架构

先读 [README 的架构图](../README.md#它是怎么工作的)。这里说明每一层内部怎么工作。

## 一个目标点的完整过程

1. 操作员点目标，`/hiking_nav/goal` 收到地图坐标。
2. 导航桥请求一条**标称路线**，作为判断绕行远近的基准。
3. 之后每秒向 `/move_base/make_plan` 请求一条**实时路线**，其中包含雷达刚看到的障碍。
4. `Navigator` 每 50 ms 决定一个动作：

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> SETTLE: 收到路线，先站稳 1 秒
    SETTLE --> TURN: 朝向偏差超过 12°
    SETTLE --> STRAIGHT: 朝向合格且前方畅通
    TURN --> SETTLE: 转到位
    STRAIGHT --> SETTLE: 偏航、受阻、走满 6 秒或接近终点
    SETTLE --> STRAIGHT: 终点前短促走一小步，最多 2 次
    SETTLE --> DONE: 已在目标容差内
```

   每次换动作前都停稳，所以不会边走边转。准确条件见 `PathFollower.step`。

   **终点前的处理。** 停下后机器人还会滑行约 0.3 m（实测 117 次停车）。所以距终点 0.42 m 时先停，对准终点（5° 以内），再按实测滑行量走一小步。速度仍是 0.5 m/s 一档，一小步最短约 0.21 m，这是目前精度的上限。参数在 `FollowerParams`。

5. 发送前，`Clearance` 检查前方和四周，`HealthMonitor` 检查定位和数据是否新鲜。任何一项不过就发零速，并在 `why` 字段写明原因。
6. 速度通过 UDP 交给运控。

## L1：定位与规划（`wk_ws/`）

这一层**不是我们写的**，用的是开源项目 [WK](https://github.com/Dailywatero/WK) 的 ROS 工作区，其中的定位来自 [liangheming/FASTLIO2_SAM_LC](https://github.com/liangheming/FASTLIO2_SAM_LC)。本仓库只保存我们对它的三个补丁：

| 补丁 | 改了什么 | 为什么需要 |
|---|---|---|
| `0001-fastlio-bounded-mse-alignment` | 判分只看合理距离内的匹配点，并统计匹配比例 | 原判分会被远处的错误匹配主导，分不清好坏 |
| `0002-fastlio-icp-status-and-absolute-seed` | 发布 `/localizer/icp_status`；支持把初始位姿当作绝对值；修正超过 0.35 m 或 15° 就拒绝 | 原版把初始位姿当作增量，也不报告后续匹配是否成功 |
| `0003-livox-driver2-include-dir` | 给编译补上头文件路径 | 使用项目内的 Livox SDK 时编译不过 |

前两个补丁是定位能工作的前提，不是可选项。`wk_ws/apply.sh` 可以重复执行。

坐标系：雷达倒装，`body` 是雷达本体，`base_link` 是绕 x 轴翻转后 z 朝上的坐标系。地图坐标系叫 `map`。

## L2：导航桥（`bridge/`）

| 文件 | 职责 |
|---|---|
| `hiking_nav_core.py` | 全部决策逻辑，**不依赖 ROS** |
| `wk_hiking_bridge.py` | ROS 外壳：读位姿和扫描，调用核心，发 UDP |
| `obstacle_filter.py` / `obstacle_filter_node.py` | 按离地高度挑出障碍，发布 `/scan`；同样分成逻辑和外壳 |
| `patrol_core.py` / `patrol_runner.py` | 按 `route.yaml` 巡检，同样分成逻辑和外壳 |
| `web/index.html`、`web/ws_ros.py` | 网页端，以及只放行 `/hiking_nav/*` 的 WebSocket 服务 |
| `reference/nav_input.py` | UDP 接收端参考实现 |
| `tools/nav_sim.py`、`mock_rosbridge.py` | 仿真和网页演示 |
| `tools/save_room_map.py`、`route_lint.py` | 保存地图，检查并冻结巡检路线 |
| `systemd/` | 可选的开机自启 |

避障分两级，数值在 `Clearance` 和 `NavParams`：

- 正前方 0.6 m 内有东西，一律停下。
- 0.6 到 1.5 m 内有东西，并且就在将要走的路线上，停下。路线在终点结束，终点后面的墙不算。
- 周围 0.4 m 内有东西，不转身；转身途中连续约 0.15 秒（两帧扫描）都看到才中断，单帧噪声不算。所以目标点离墙至少留 0.4 m，建议 0.5 m 以上；**到点后还要转到指定朝向的，建议 0.7 m 以上**，因为转身本身会让机器人平移（约 0.22 m/100°）。仿真里最后转 90°、200 次中卡在 `blocked_turn` 的次数：离墙 0.5 m 73 次，0.6 m 23 次，0.7 m 1 次。
- 停下 3 秒后仍被挡住，才考虑绕行，且绕行不能偏离标称路线超过 1 m。

障碍来自实时雷达，地图上没画的人和椅子也会挡住它。`obstacle_filter.py` 先用定位把点云摆正、拟合地面，再按**离地高度**判断：

| 离地高度 | 处理 |
|---|---|
| 低于 0.10 m | 忽略：地面花纹、网线、线槽、门槛 |
| 0.10–0.30 m | 有体积才算：长宽都不小于约 0.15 m，或是一块立着的板 |
| 0.30–1.40 m | 一律算障碍：人、椅子、桌子、墙 |

- 3 帧里出现 2 帧才算，比原来晚约 0.1 秒。两帧之间允许移动 2–4 格（按帧间隔算），相对速度 2.5 m/s 以内的人不会漏（帧间隔 0.2 秒以内）。
- 矮东西走近后会落到雷达视野下方，所以见过的矮障碍会记住，重新看到地面就清除。离机器人 1.3 m 以外、15 秒没再看到也清除；**1.3 m 以内不按时间清除**，因为那里看不到不等于已经搬走。箱子在视野下方被搬走时，机器人会一直停着，确认后发 `rostopic pub -1 /obstacle_filter/forget std_msgs/Empty`。
- 6 m 内不足 500 个点的点云直接丢弃，不发布 `/scan`，桥接 0.5 秒后保持零速。
- 超过 5 秒拟合不出地面，规划段上桥接保持零速（`floor_lost`）。楼梯通道内不检查。
- 数值在 `FilterParams`，可用 ROS 参数 `/obstacle_filter/filter` 修改。
- `start_wk.sh ... height_filter:=false` 换回 WK 的固定高度带，下限从 −1.0 m 提到了 −0.80 m（离地约 0.37 m）。

**它看不到 10 cm 以下的台阶和向下的落差，这些必须在地图上涂黑。**

## L3：控制台（`console/`）

`desktop/` 在电脑上运行，`pc2/` 在机器人上运行，两者之间只有 SSH，机载端口不对外开放。

| 机载文件 | 职责 |
|---|---|
| `start.sh` | 四种模式：`preview` `origin` `bridge` `stop` |
| `sensors.py` | 主进程：汇总状态、规划请求 |
| `ground_filter.py`、`ground_scan_shadow.py` | 用点云拟合地面，把地面点从障碍里去掉 |
| `planning_scan.py` | `PlanningGate`：确认规划器和导航桥用的是同一份去地面扫描 |
| `fit_origin.py`、`locate.py` | 从点选的大致位置搜索准确位姿，再确认跟踪稳定 |
| `control.py`、`guarded_final.py`、`lease.py` | 开始前检查、行走中监护、1.8 秒心跳授权 |

`/corridor_*` 是沿用下来的话题和节点名，没有场地含义。多个文件按名字互相核对，要改就一起改。

## 两种启动方式

| | 网页端 | 桌面控制台 |
|---|---|---|
| 启动 | `scripts/start_wk.sh` + `start_bridge.sh` + `start_web.sh` | `g1.py preview` + `g1.py bridge` |
| ROS master 端口 | 11311 | 11396 |
| 导航桥用的扫描 | `/scan` 按离地高度筛选 | `/corridor_navigation/scan` 去地面扫描 |
| 标称路线来自 | `/move_base/make_plan` | `/static_planner/planner/make_plan` |

两者都要独占雷达，不能同时运行。

控制台的去地面扫描只去掉贴着地面约 1.6 cm 的点，**还没有上面的高度规则**，所以网线仍可能被当成障碍。
