# 地图控制台

```
desktop/   在你的电脑上运行（Windows / macOS / Linux）
  g1.py              统一入口：setup / preview / check / bridge / stop / install
  desktop.py         本机网页服务，只监听 127.0.0.1:18768
  map_import.py      点云 + 栅格 → 地图包
  map_library.py     地图库
  pc2_connection.py  SSH 连接、安装程序和地图
  payload.py         把 pc2/ 打包，内容相同则版本号相同
  settings.py        读取 config.ini
  windows/  mac/     双击启动的快捷方式
pc2/       自动安装到机器人上运行，网页界面 index.html 也在这里
tests/     不需要机器人的测试
```

## 第一次使用

1. 安装 [Python 3.10 以上](https://www.python.org/downloads/)。
2. 运行 `00_安装依赖`（需要联网）。依赖装在 `desktop/.venv`，不影响系统。
3. 运行 `01_打开预览`。浏览器会打开 <http://127.0.0.1:18768>，里面有一张我们实测建的 301 办公室地图。想练习导入，可以用 [`maps/room_301/`](../maps/room_301/) 里的三个原始文件。它只适用于那个房间，在你自己的场地请先导入自己的地图。

macOS 如果提示“无法验证开发者”，按住 Control 点击文件再选“打开”，或者在终端运行 `python3 console/desktop/g1.py preview`。首次连接机器人时，系统可能询问是否允许终端访问本地网络，请选允许。

## 连接机器人（只需配置一次）

电脑和机器人用网线连接，电脑的有线网卡设为 `192.168.123.x` 网段内未占用的地址，例如 `192.168.123.99`，掩码 `255.255.255.0`。

**macOS / Linux：**

```bash
ssh-keygen -t ed25519 -f ~/.ssh/g1_pc2_console_ed25519 -N ""
ssh-copy-id -i ~/.ssh/g1_pc2_console_ed25519.pub unitree@192.168.123.164
```

**Windows（PowerShell）：**

```powershell
ssh-keygen -t ed25519 -f "$env:USERPROFILE\.ssh\g1_pc2_console_ed25519"
Get-Content "$env:USERPROFILE\.ssh\g1_pc2_console_ed25519.pub" | ssh unitree@192.168.123.164 "mkdir -p ~/.ssh && cat >> ~/.ssh/authorized_keys && chmod 700 ~/.ssh && chmod 600 ~/.ssh/authorized_keys"
```

Windows 提示设置密码短语时直接按回车留空。第一次连接会显示机器人的指纹，核对后输入 `yes`。控制台只连接已确认过指纹的机器人。

地址、用户名或密钥不同，就把 `desktop/config.example.ini` 复制为 `config.ini` 修改。然后检查：

```bash
python3 console/desktop/g1.py check      # Windows 用 py
```

机器人那一侧要先按[主 README](../README.md#在机器人上安装) 安装好。

## 导航流程

1. **导入地图。** 需要同一坐标系（米）下的三个文件：点云 `.pcd` 或 `.ply`，ROS 栅格 `.yaml`，以及它引用的 `.pgm` 或 `.png`。点云要保留地面，定位和去地面都要用。
2. **连接机器人预览。** 自动安装机载程序和这张地图，启动雷达、定位和规划。
3. **设置初始位姿。** 切到二维视图，先点机器人所在位置，再点它面朝的方向，确认。看到实时雷达与墙体重合才算定位成功。
4. **点目标。** 点击只计算路线，不会让机器人动。
5. **打开导航桥。** 需要行走时运行 `02_打开导航桥`，保持窗口打开，并由操作员在遥控器上进入 AUTO_NAV。
6. **开始导航。** 程序先确认机器人静止满 8 秒、传感器正常、两次规划一致，才会出发。路线需短于 8.5 m，中心净空不小于 0.40 m。

随时可以点红色“停止导航”。网页无响应时运行 `03_停止导航`，它走独立的 SSH 连接。网页切到后台、关闭或断线 1.8 秒以上，也会自动请求停止。**仍在运动时，用遥控器急停。**

## 地图存在哪里

| 系统 | 位置 |
|---|---|
| Windows | `%LOCALAPPDATA%\G1现场导航控制台` |
| macOS | `~/Library/Application Support/G1现场导航控制台` |
| Linux | `~/.local/share/G1现场导航控制台` |

导入的地图不会进入 git 仓库。机器人上的副本在 `~/wk_maps/operator_maps/<地图编号>/`，编号是地图内容的哈希，用来防止电脑和机器人用错图。

## 出问题时

| 提示 | 处理 |
|---|---|
| 缺少依赖 | 运行 `00_安装依赖` |
| 找不到 SSH 私钥 / Permission denied | 重做上面的密钥配置 |
| Host key verification failed | 先手动 `ssh unitree@192.168.123.164` 一次，确认指纹 |
| 连接超时 | 检查网线和网段；电脑有多块网卡时在 `config.ini` 填 `bind_address` |
| 其他 ROS 会话正在占用雷达 | 停掉机器人上的 `start_wk.sh` 或建图程序 |
| 雷达没有数据 | 检查机器人 `~/.g1_nav.env` 里的 `G1_LIDAR_MODEL` 是否与雷达型号一致 |
| 没有深度画面 | 在机器人的 `~/.g1_nav.env` 设置 `G1_DEPTH_SERIAL`，不影响导航 |
| 某个 .sh 是 Windows 换行 | 用 `git clone` 重新获取仓库，不要用编辑器转换换行符 |
