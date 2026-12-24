# ROSMASTER-M3 多车控制台 (`m3-ros-console`)

面向 Yahboom **ROSMASTER-M3** 麦轮底盘的多机 Web 控制台，采用 **FastAPI 轻量中转网关 + Vue 3 / TypeScript 一屏驾驶舱** 架构，支持同局域网下 **4~5 辆小车** 同时监测、单车聚焦遥控、多车编组同步控制与「车队一起出发」任务编排。

## 核心特性

- **多车管理与同屏 2D 地图**：
  - 网页内自由增删改小车配置（名称、颜色、IP、端口、接入模式、初始摆放偏移 `X/Y/Yaw°` 与速度微调系数 `speedScale`），持久化至后端 `server/fleet_config.json`；
  - 2D Canvas 实时同屏绘制全部在线小车（按颜色区分机身与渐变尾迹、车号标签、当前车同心距离环与速度矢量、动态比例尺 HUD）。
- **麦轮全向遥控与同步编队**：
  - 支持 **2D 全向虚拟摇杆** 与 **3×3 键盘格（`W/S` 前后、`Q/E` 横移、`A/D` 旋转）** 切换；
  - 支持 **单车控制 / 多车同步编组** 与 **「一起出发」同步任务**（按速度、时长或目标里程整齐起步并自动停稳）；
  - 安全保护：必须解锁（`ESC` 快捷锁定）、服务端独立 **20 / 50 / 100 Hz** 平滑斜坡下发、500ms 死手超时自动零速、顶部零弹窗 **全车急停（ALL STOP）**。
- **双模式激光雷达避障导航**：
  - **工作台无图避障（VFH+）**：无需提前建图，仅依赖里程计 + `/scan` 实时进行极坐标安全间隙搜索与麦轮全向绕障（Mock 模式内置虚拟路障与射线雷达仿真）；
  - **车端 Nav2 导航**：直接向车端 `/goal_pose` 下发目标点，实时绘制 `/plan` 全局规划路径虚线，自动避让 `/cmd_vel` 并支持一键取消 / 急停联动；
  - 顶部车队栏实时显示绿色 **`Nav2`** 就绪徽章，精准识别 `/cmd_vel` 与 `/odom` 多发布者串台冲突，并在「车队管理」支持 `poseSource`（`auto` 5s 抗抖动 / 锁定 `/odom` / 锁定 `/odom_raw`）。
- **双通道车端接入 + 无车 Mock**：
  - **rosbridge 代理**：连接车端 `rosbridge_server (:9090)`，启用 `TCP_NODELAY`、无压缩与 16MB 接收上限；支持按需开关相机画中画（优先 `CompressedImage`，无压缩流如 DaBai DCW2 时自动将彩色 `Image` 实时转码 JPEG）；
  - **UDP 双向桥接**：通过 `car_bridge/car_bridge.py` 多车共享电脑 `UDP 9000` 端口（按 `--car-id` 分流），内置车端 500ms 看门狗与 `/scan`、`/plan` 降采样回传；
  - **Mock 模拟器**：内置 20 Hz 麦轮运动学与 2D 射线雷达模拟器，无实体车即可完整测试多车轨迹、遥控与避障导航。
- **三套可扩展工作台主题**：暗黑调试台（默认）、浅色实验室、航电高对比，同步刷新 Element Plus、ECharts 速度曲线与 2D 地图配色。

---

## 目录结构

| 路径 | 说明 |
|---|---|
| `src/` | Vue 3 + TypeScript + Vite 前端驾驶舱 |
| `server/` | FastAPI 多车中转后端（`FleetManager`、VFH+ 避障导航、共享 UDP 复用、Pytest 测试） |
| `car_bridge/` | 车端 ROS 2 (`rclpy`) 双向 UDP 桥接节点与启动脚本 |
| `docker-compose.yml` | 一键部署前后端容器 |

---

## 完整启动方法

### 1. 电脑端启动（后端 + 前端）

**终端 1 — 启动本地后端：**
```powershell
cd server
pip install -r requirements.txt
python -m uvicorn app.main:app --host 127.0.0.1 --port 8000
```

**终端 2 — 启动前端页面：**
```powershell
npm install
npm run dev
```
浏览器打开 `http://localhost:5173`，点击顶部 **「车队管理」** 即可添加/编辑多辆小车（配置持久化在 `server/fleet_config.json`）。

> 如需 Docker 一键部署：
> ```powershell
> docker compose up -d --build
> ```
> 浏览器访问 `http://localhost:8080`。

---

### 2. 车端启动（ROSMASTER-M3 / Jetson Orin NX / ROS 2 Humble）

#### 开机与底盘代理检查
1. 打开小车电源，系统默认会自启底盘 `micro_ros_agent`（**不要随意 kill `micro_ros_agent`**）。
2. 若工作台连上后没有电量或里程计数据，按一下底盘扩展板上的 **`RESET` 复位键** 恢复 STM32 串口握手；若确实未自启再运行 `start_agent`。

#### 方式 A（推荐）：一键启动完整避障导航栈（`rosbridge` 模式）
在车端 SSH / VS Code 远程终端中直接运行（以 `M3-03` 已部署的一键脚本为例）：
```bash
bash ~/start_m3_nav2.sh
```
脚本会自动：
- 保留 `micro_ros_agent` 不动，清理残留/重复的 `rosbridge_websocket`、旧 Nav2/SLAM 进程；
- 启动 `~/fix_scan_stamp.py` 时间戳校准中继（仅在 STM32 与 Jetson 时钟偏差 `> 5s` 时将 `/scan`、`/odom_raw`、`/imu/data_raw` 校准并重发为 `/scan_sync`、`/odom_raw_sync`、`/imu_raw_sync`）；
- 启动 EKF 融合里程计（`~/robot_localization_fixed.yaml`）、双雷达（`bringup_laser.launch.py`）、DaBai DCW2 摄像头（`bringup_camera.launch.py`）、`async_slam_toolbox`（显式 `-r __node:=async_slam_toolbox -r /scan:=/scan_sync`）、`nav2_bringup`（`~/M3_nav2_params_fixed.yaml`，已修复 `global_costmap` 中 `use_sim_time: False`）；
- 保持**单个** `rosbridge_websocket` 实例在 `:9090`。

常用排查与停止命令：
```bash
# 查看各模块实时日志
tail -f /tmp/m3_nav2.log     # 其他日志：/tmp/m3_slam.log /tmp/m3_scan_fix.log /tmp/m3_ekf.log /tmp/m3_camera.log /tmp/m3_rosbridge.log

# 停止上述后台节点（保留底盘 micro_ros_agent）
pkill -f "ekf_node|fix_scan_stamp|async_slam_toolbox|navigation_launch|controller_server|planner_server|bt_navigator|behavior_server|smoother_server|waypoint_follower|velocity_smoother|lifecycle_manager_navigation|rosbridge_websocket"
```

#### 方式 B：原厂标准分步 / 快捷启动（`rosbridge` 模式）
```bash
# 1. 边建图边导航（自动包含双雷达 + EKF + SLAM + M3 麦轮 Nav2，关闭车端 RViz 省资源）
ros2 launch m3_bringup nav2.launch.py slam:=True gui:=False
#   （若 ~/map/ 下已有建好的地图，直接加载地图导航：ros2 launch m3_bringup nav2.launch.py gui:=False）

# 2. 新终端：启动工作台通信 rosbridge (:9090)
ros2 launch rosbridge_server rosbridge_websocket_launch.xml

# 3. 新终端（可选）：启动 DaBai DCW2 摄像头
ros2 launch m3_bringup bringup_camera.launch.py
```

#### 方式 C：UDP 双向桥接（`car_bridge` 模式）
将 `car_bridge/` 拷贝至小车 `~/car_bridge/`，并在 Windows 管理员 PowerShell 放行入站 UDP `9000` 端口后，在车端运行（多车共用电脑 `9000` 端口，按 `--car-id` 自动分流）：
```bash
# 小车 1
bash ~/car_bridge/start_bridge.sh <电脑IP> m3-01 9000 9001 20 auto
# 小车 2
bash ~/car_bridge/start_bridge.sh <电脑IP> m3-02 9000 9001 20 auto
# 推荐：搭配 ~/fix_scan_stamp.py 与 Nav2 时直启（超低延迟、自动回传 nav2_ready / 到达状态，绕过 rosbridge 单线程瓶颈）
python3 ~/car_bridge.py --car-id m3-03 --host <电脑IP> --port 9000 --cmd-port 9001 --rate 20 --pose odom --scan-topic /scan_sync --plan-topic /plan
```
> 若小车使用 CycloneDDS（如 ROSMASTER-M3 Orin NX），请先设 `ISOLATE_DDS=0` 避免 `ROS_LOCALHOST_ONLY=1` 引起 `rmw handle is invalid`；如需多车隔离，按下方官方 `config_robot.py` 方案修改 `ROS_DOMAIN_ID`。

---

### 3. 工作台避障导航与多车排坑指南

#### 避障导航使用步骤
1. 打开网页确认顶部车队状态为 **在线**、电量正常、地图出现小车与实时雷达点云；点顶部 **「相机」** 可查看实时彩色画面。
2. 在右侧 **「雷达避障自主导航」** 面板选择模式：
   - **工作台无图避障**：无需启动 SLAM / Nav2，仅靠底盘 + `/scan` 即可在空旷场地选点绕障（首次实车测试建议巡航速度 `0.20 m/s`、安全距 `0.45 m`）；
   - **车端 Nav2**：确认顶部车牌显示绿色 **`Nav2`** 且面板提示 **`● 车端 Nav2 就绪`**，坐标系保持 `map`。
3. 点击地图工具栏 **「点击选点」** → 点击空旷地面上的目标位置（也可手动填 `X / Y / 可选朝向`）→ 点击下发目标；行驶中可随时点 **「取消导航并刹停」** 或顶部红色 **「全车急停」**。

#### 常见排坑
- **多车同局域网防串台（官方正解）**：
  - 多台 M3 出厂默认 `ROS_DOMAIN_ID=30`，同时开机且未隔离会互相广播导致位姿横跳/串台（工作台会显示红色 `冲突` 徽章）。
  - 不要只改 `~/.bashrc` 或盲开 `ROS_LOCALHOST_ONLY=1`（CycloneDDS 下会报 `rmw handle is invalid`，且连不上写死 Domain 30 的 STM32）。
  - **正确做法**：停掉 `micro_ros_agent`，编辑小车 `~/config_robot.py` 取消注释并设置唯一 ID（如 `robot.set_ros_domain_id(31)`），运行 `python3 ~/config_robot.py` 写入 STM32 控制板，再将 `~/.bashrc` 中 `ROS_DOMAIN_ID` 改为相同数值并 `source ~/.bashrc`。
- **位姿源锁定（防 `/odom` 与 `/odom_raw` 抖动切换）**：
  - 在「车队管理」→ 编辑小车中可将 `位姿源锁定 (poseSource)` 设为 **`odom`**（锁定 EKF 融合）、**`odom_raw`**（锁定底盘原始）或 **`auto`**（默认优先 `/odom`，含 `5.0s` 抗抖动保持窗口）。
- **Jetson 开机时钟偏移导致 Nav2 `dropping message`**：
  - Orin Nano/NX 无 RTC 电池，开机若 `micro_ros_agent` 早于 NTP 校时启动，STM32 会用上次关机时的旧时间戳发布 `/scan`、`/odom_raw`、`/imu/data_raw`。
  - 解决办法：使用 **`bash ~/start_m3_nav2.sh`**（内置 `~/fix_scan_stamp.py` 自动校准），或在联网校时后按一下底盘扩展板 `RESET` 复位键让 STM32 重新同步时钟。
- **雷达点云方向与实际相反**：
  - 在「车队管理」→ 编辑小车中调整 **「雷达安装偏角 (°)」**（如 `180` / `90` / `-90`）保存即可。
- **遥控或 Nav2 行驶一卡一卡 / 速度很慢（`/joy_ctrl` 18 Hz 零速抢占）**：
  - Yahboom 默认开机自启的 `joy_node` + `joy_ctrl`（`Joy_active=True`）即使完全不碰手柄，也会持续以约 **18 Hz** 向 `/cmd_vel` 广播 `Twist(0, 0, 0)`，每隔 ~54 ms 强行覆盖前端与 Nav2 的速度指令（工作台会显示红色 **`冲突`** 徽章）。
  - 停掉手柄节点即可立刻恢复丝滑：`pkill -f "joy_ctrl|joy_node|joy_contoller_launch"`（已内置到 `~/start_m3_nav2.sh`）；如需恢复实体手柄，运行 `ros2 launch m3_bringup joy_contoller_launch.py` 或按手柄 `R1` 切换 `Joy_active`。
- **Nav2 DWB 局部规划卡顿 / 麦轮侧移受限**：
  - 确保 `M3_nav2_params.yaml` 中补齐 `velocity_smoother`（允许麦轮 `vy` 非 0），并将 `FollowPath` 采样数由 `20×20×40` 精简为 **`10×5×15`**、关闭 `debug_trajectory_details: False`、`controller_frequency: 15.0`、`min_y_velocity_threshold: 0.001`。

---

## 自动化测试

```powershell
# 前端类型检查、Vitest 单元测试与构建
npm run typecheck
npm run test
npm run build

# 后端 Pytest 单元测试
cd server
python -m pytest tests/ -v
```
