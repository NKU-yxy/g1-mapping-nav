# 接口约定

改接口前先看这里。字段和限制以代码为准。

## 1. ROS 话题 / 服务（网页端的 master 在 11311，桌面控制台在 11396）

### 定位

| 名称 | 类型 | 说明 |
|---|---|---|
| `/slam_reloc` | `fastlio/SlamReLoc` | 请求：`pcd_path, x, y, z, roll, pitch, yaw`。**精确模式**下 `x,y,z,roll,pitch,yaw` 是绝对的 `map→body`（不是增量） |
| `/slam_reloc_check` | `fastlio/SlamRelocCheck` | 首次重定位成功后**锁存** `status: true` |
| `/localizer/icp_status` | `std_msgs/String` (JSON) | 每次 ICP 的结果，见下 |
| `/map_convert` | `fastlio/MapConvert` | 点云转地图（建图用） |
| `/save_map` | `fastlio/SaveMap` | 存地图 |
| TF `map→body` / `map→base_link` | — | `body` 是雷达系；`base_link = body` 绕 x 转 π（倒装 MID-360） |

`/localizer/icp_status` 的 JSON：

```json
{"v":1,"kind":"track|reloc","ok":true,"score":0.0084,"attempts":1234,
 "fails_in_row":0,"corr_m":0.0023,"corr_deg":-0.011}
```

- `kind`: `reloc` = 一次 `/slam_reloc` 的结果；`track` = 持续跟踪
- `ok`: bounded-MSE 与 inlier 判分是否通过（不是裸 fitness）
- `corr_m` / `corr_deg`: ICP 相对种子的修正量；**判"定位是否可信"就看 `kind=track && ok && corr_m<=0.10`**

### 规划 / 感知

| 名称 | 类型 | 说明 |
|---|---|---|
| `/map_2d` | `nav_msgs/OccupancyGrid` | `map_server` 的栅格（0.05 m/格） |
| `/body_cloud` | `sensor_msgs/PointCloud2` | 定位节点发布的去运动畸变点云（每 3 点取 1），与同一时间戳的 TF 对应 |
| `/scan` | `sensor_msgs/LaserScan` | 障碍扫描，`base_link`，已按离地高度筛选（见[架构](architecture.md#l2导航桥bridge)）；`height_filter:=false` 时是固定高度带 |
| `/obstacle_filter/status` | `std_msgs/String` (JSON, 1 Hz) | `floor`：`fit` 正常、`held` 沿用上次、`default` 还没拟合出；`floor_age_s`：距上次拟合成功的秒数；实测雷达离地高度、障碍格数、耗时 |
| `/obstacle_filter/forget` | `std_msgs/Empty` | 清除记住的矮障碍。**先看过现场确认已搬走再发** |
| `/scan_high` | `sensor_msgs/LaserScan` | 只取 0.85–1.35 m 高度带（人、桌面，不含台阶） |
| `/static_planner/planner/make_plan` | `nav_msgs/GetPlan` | 静态地图 + 膨胀，不含实时障碍 |
| `/move_base/make_plan` | `nav_msgs/GetPlan` | move_base 的全局规划（腿级） |
| `/move_base_simple/goal` | `geometry_msgs/PoseStamped` | 给 move_base 用；**不要用它代替桥接的目标点** |
| `/corridor_navigation/{scan,scan_high,observed_rays,filter_status}` | — | 桌面控制台发布的去地面扫描、清空射线和状态 |

## 2. 桥接接口

### 2.1 ROS 侧（`/hiking_nav/*`）

| 名称 | 类型 | 说明 |
|---|---|---|
| `/hiking_nav/goal` | `geometry_msgs/PoseStamped` | 目标点，`frame_id=map`；四元数**全零 = 不指定末朝向** |
| `/hiking_nav/cancel` | `std_msgs/Empty` | 取消当前目标 |
| `/hiking_nav/state` | `std_msgs/String` (JSON, 20 Hz) | 位姿、速度、状态机、避障、定位质量，见下 |
| `/hiking_nav/plan` | `nav_msgs/Path` (latched) | 当前规划路径，给页面画线 |
| `/hiking_nav/loc_reset` | `std_msgs/Empty` | 解除 `loc_suspect` 锁存（不重定位） |

`state` 关键字段：

```json
{"pose":[x,y,yaw],"state":"IDLE|SETTLE|TURN|STRAIGHT|DONE","why":"...",
 "vx":0.5,"wz":0.0,"health":true,"sent":true,"goal":[x,y,yaw?],"path_len":49,
 "err_deg":-7.2,"fwd_clear":true,"nearest_m":0.51,
 "loc_ok":true,"icp":{...},"loc_suspect":false,"reloc_ok":true,
 "nav":{"goal_id":3,"leg":1,"detour":false,"dev_m":0.28,"route_error":null}}
```

`why` 的常见值：`no_goal` `routing` `waiting_plan` `no_route` `settle` `turn`
`straight` `approach_stop` `run_in_stop` `arrived` `blocked_forward` `blocked_turn` `loc_suspect` `loc_suspect_idle` `floor_lost`。

桥接日志 `~/wk_hiking_bridge_logs/*.jsonl` 除了每拍的 `state`，还有 `event: "scan"`：3 m 内的障碍点 `xy_cm`（机器人坐标，厘米，`[x0,y0,x1,y1,...]`）。有目标时每秒 2 次，刚被挡住时立刻记一次。误停时看它。

### 2.2 给运控的 UDP 包（`127.0.0.1:47321`，20 Hz，单行 JSON）

```json
{"v":1,"session":"ab12cd34","seq":19794,"t":3121.87,
 "vx":0.5,"wz":0.0,"health":true,"why":"straight"}
```

接收端应遵守（可运行的参考实现：`bridge/reference/nav_input.py`）：

- 必须是 JSON 对象，键**恰好**是这 8 个；`v==1`
- 发送方 IP 必须是 `127.0.0.1`
- `vx ∈ [0, 0.5]`（**不允许倒车**），`|wz| ≤ 0.6`；`vx` 与 `wz` **不能同时非零**
- `t` 是同一台机器的单调时钟（秒）。超过 0.3 s 的包丢弃，连续收不到新包就按零速处理；超前的包也丢弃
- `session` 变化 = 桥接重启，`seq` 重新计数；同一 `session` 内 `seq` 必须递增
- `health=false` → 速度清零，保持站立，不当作故障
- 包长不超过 512 字节

### 2.3 网页接口

| 端口 | 协议 | 说明 |
|---|---|---|
| 8000 | HTTP | 页面 + `map.yaml` + `map.pgm`（静态文件，走 `http.server`） |
| 9090 | WebSocket | rosbridge v2 JSON 子集；**只放行 `/hiking_nav/*`**，`/tf` 被拒 |

页面只做两件事：订阅 `state`/`plan`，发布 `goal`/`cancel`。动不动的决定权在桥接（`--send`）和运控的 AUTO_NAV（遥控器 L1）。

`bridge/web/ws_ros.py` 是 rosbridge 的替代品（机器人镜像里通常没装它），
实现了 `set_level / advertise / publish / subscribe / unsubscribe` 五个 op。

## 3. 运控状态文件

桌面控制台的“开始导航”和巡检程序会读取运控写出的状态，只读。目录由 `G1_HIKING_RUNS` 指定：

```
$G1_HIKING_RUNS/direct_live_r<序号>/
  launch.json            {"boot_id": "<本次开机的 /proc/sys/kernel/random/boot_id>"}
  session/status.json    运行中持续更新，应原子替换
  session/result.json    会话结束时才出现
```

`status.json` 用到的字段：

```json
{"reason": null,
 "last_author_status": {"received_at": 3121.87, "phase": "AUTO_NAV",
   "depth": {"ok": true}, "nav": {"ok": true, "vx": 0.0, "wz": 0.0}}}
```

`received_at` 是单调时钟，超过约 2.4 s 视为失联。`phase` 只有等于 `AUTO_NAV` 才允许开始。
只用网页端时不需要这些文件。接自己的运控而想用桌面控制台，就写出同样的文件，或者修改
`console/pc2/control.py` 的 `session()` 和 `guarded_final.py` 的 `sample()`。

## 4. 地图包

网页端和巡检（`~/wk_maps/<名字>/`，由 `save_room_map.py` 生成）：

```
map.pcd              点云，定位用
map.pgm, map.yaml    二维栅格，0.05 m/格
map_body_seed.json   {"frame":"map","child_frame":"body","position":[x,y,z],"quaternion":[x,y,z,w]}
route.yaml           可选，巡检路线，格式见 bridge/config/route_example.yaml
MANIFEST.sha256      route_lint.py --freeze 生成，冻结后不可改
```

桌面控制台（`~/wk_maps/operator_maps/<64 位编号>/`，由 `map_import.py` 生成）：

```
map.json             名称、尺寸、各文件校验值
map.pcd              点云，定位用
nav_occupancy.yaml   规划用栅格，已转成与坐标轴对齐
occupancy.yaml       导入时的原始栅格
map.png, map3d.bin   界面用的底图和 3D 预览点云
```

编号是地图包内容的 SHA-256，机载程序用它确认电脑和机器人用的是同一张图。

## 5. 运控应满足的安全约定

1. **不按 L1 不走。** 只有操作员进入 `AUTO_NAV` 后才采信 UDP 速度。
2. **容易退出。** 动摇杆或再按 L1 就退出自动导航，零速站住。
3. **急停独立。** 遥控器断力矩不经过本仓库的任何程序。
4. **别抢 CPU。** 机器人使能时，不要在 PC2 上跑编译、批量规划或日志分析。
