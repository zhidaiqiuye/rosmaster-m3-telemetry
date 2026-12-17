# ROSMASTER-M3 多车控制台 (`m3-ros-console`)

面向 Yahboom **ROSMASTER-M3** 麦轮底盘的多机 Web 控制台，采用 **FastAPI 轻量中转网关 + Vue 3 / TypeScript 一屏驾驶舱** 架构，支持同局域网下 **4~5 辆小车** 同时监测、单车聚焦遥控、多车编组同步控制与「车队一起出发」任务编排。

## 地图选点和上传统计

选择在线单车，锁定手动遥控，点击「地图选点」，在地图上依次点击最多 64 个点，可撤销上一点。绿色编号为终点，按「开始导航」执行整条路线。坐标单位为米，包含车队配置里的位置与角度偏移。运行中可以点击「取消导航」、按 Esc 或全车急停。请保持控制页在前台。

**只适用于路径畅通的场地。** 小车直接向目标平移，导航角速度指令始终为零，可横移、斜行或倒行。进入途经点 5 cm 范围后直接切换到下一点，终点 5 cm 内下发零速并确认低速持续 250 ms。每段最长 10 m、限时 90 秒，平移速度上限 0.25 m/s。导航心跳超时 500 ms、里程计接收超时 350 ms、定位跳变超过 20 cm 或连续 3 秒未接近目标 1 cm 时中止。实车使用前确认每辆车的 /cmd_vel 独立，先在空旷区域短距离测试。

实车测量前同步车机和网关系统时钟（例如使用 NTP）。时间差包含两端时钟偏移，负值或大于 60 秒的差值会触发提示。均值取最近 100 个有效样本。统计按车辆独立维护，重启网关会清空。

- UDP 模式请同步更新车端 `car_bridge/car_bridge.py`，让网关能识别过期位姿。车端 `--car-id` 必须与平台车辆 ID 一致。上传时延为网关收到数据报的时间减去车端打包时间 `t`。丢帧率为缺失序号数除以首帧到最高序号间的应收帧数，允许最近 256 帧内的迟到补帧，重复帧不重复计数。统计对象为上传的状态包，未覆盖打包前的传感器丢帧和末尾尚未观察到的缺包。
- rosbridge 模式按当前里程计消息的 `header.stamp` 计算时延，包含车端处理和转发时间。没有序号时丢帧率显示为不可用。模拟车没有真实上传链路。

## 核心特性

- **多车管理与同屏 2D 地图**：
  - 网页内自由增删改小车配置（名称、颜色、IP、端口、接入模式、初始摆放偏移 `X/Y/Yaw°` 与速度微调系数 `speedScale`），持久化至后端 `server/fleet_config.json`；
  - 2D Canvas 实时同屏绘制全部在线小车（按颜色区分机身与渐变尾迹、车号标签、当前车同心距离环与速度矢量、动态比例尺 HUD）。
- **麦轮全向遥控与同步编队**：
  - 支持 **2D 全向虚拟摇杆** 与 **3×3 键盘格（`W/S` 前后、`Q/E` 横移、`A/D` 旋转）** 切换；
  - 支持 **单车控制 / 多车同步编组** 与 **「一起出发」同步任务**（按速度、时长或目标里程整齐起步并自动停稳）；
  - 安全保护：必须解锁（`ESC` 快捷锁定）、服务端独立 **20 / 50 / 100 Hz** 平滑斜坡下发、500ms 死手超时自动零速、顶部零弹窗 **全车急停（ALL STOP）**。
- **双通道车端接入 + 无车 Mock**：
  - **rosbridge 代理**：零车端脚本，连接车端 `rosbridge_server (:9090)`，启用 `TCP_NODELAY` 与无压缩模式、按需开关相机画中画、每 5 秒自动检测 `/cmd_vel` 串台冲突；
  - **UDP 双向桥接**：通过 `car_bridge/car_bridge.py` 多车共享电脑 `UDP 9000` 端口（按 `--car-id` 分流），内置车端 500ms 看门狗与 `ROS_LOCALHOST_ONLY=1` DDS 隔离；
  - **Mock 模拟器**：内置 20 Hz 麦轮运动学模拟器，无实体车即可完整测试多车轨迹与遥控。
- **三套可扩展工作台主题**：暗黑调试台（默认）、浅色实验室、航电高对比，同步刷新 Element Plus、ECharts 速度曲线与 2D 地图配色。

---

## 目录结构

| 路径 | 说明 |
|---|---|
| `src/` | Vue 3 + TypeScript + Vite 前端驾驶舱 |
| `server/` | FastAPI 多车中转后端（`FleetManager`、共享 UDP 复用、平滑控制循环、Pytest 测试） |
| `car_bridge/` | 车端 ROS 2 (`rclpy`) 双向 UDP 桥接节点与启动脚本 |
| `docker-compose.yml` | 一键部署前后端容器 |

---

## 快速开始

### 1. 本地开发启动（默认内置 Mock 模式）

**终端 1 — 启动本地后端：**
```powershell
cd server
pip install -r requirements.txt
python -m uvicorn app.main:app --host 0.0.0.0 --port 8000
```

**终端 2 — 启动前端页面：**
```powershell
npm install
npm run dev
```
浏览器打开 `http://localhost:5173`，点击顶部 **「车队管理」** 即可添加/编辑多辆小车。

### 2. Docker 一键部署
```powershell
docker compose up -d --build
```
浏览器访问 `http://localhost:8080`。

### 3. 车端连接说明（多车同局域网防串台）

> **多车必看**：多台 ROSMASTER-M3 出厂默认 `ROS_DOMAIN_ID=30`，连入同一局域网会产生 DDS 串台导致个别车辆卡顿。建议在每台小车上启用本机 DDS 隔离（`export ROS_LOCALHOST_ONLY=1`），或为每台车分配独立的 `ROS_DOMAIN_ID`。

- **方式 A — `rosbridge` 代理**：
  ```bash
  export ROS_LOCALHOST_ONLY=1
  ros2 launch rosbridge_server rosbridge_websocket_launch.xml
  ```
- **方式 B — UDP 双向桥接**（多车共享电脑 UDP 9000 端口，需在 Windows 防火墙放行入站 UDP 9000）：
  ```bash
  # 小车 1
  bash ~/car_bridge/start_bridge.sh <电脑IP> m3-01 9000 9001 20 auto
  # 小车 2
  bash ~/car_bridge/start_bridge.sh <电脑IP> m3-02 9000 9001 20 auto
  ```

---

## 自动化测试

```powershell
# 前端类型检查、Vitest 单元测试与构建
npm run typecheck
npm run test
npm run build

# 后端 Pytest 单元测试
python -m pytest server/tests/test_server.py -v
```
