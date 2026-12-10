# ROSMASTER-M3 实时数据监控

```
小车 (192.168.8.88)                          电脑 (192.168.8.200)
ROS2 话题 ──> car_bridge.py ──UDP:9000──> [docker] backend (FastAPI)
                                                   │ WebSocket /ws
                                          [docker] frontend (nginx :8080) ──> 浏览器
```

## 目录

| 路径 | 说明 |
|---|---|
| `car_bridge/car_bridge.py` | 小车端桥接节点（ROS2 / rclpy） |
| `car_bridge/start_bridge.sh` | 小车端启动脚本 |
| `car_bridge/fake_car.py` | 模拟小车，无需真车即可测试网站 |
| `backend/` | 后端：UDP 接收 + WebSocket 推送 + REST 接口 |
| `frontend/` | 前端：地图 + 数据表，nginx 托管并反向代理后端 |
| `docker-compose.yml` | 一键启动前后端 |

## 桥接程序读取的话题

来自亚博文档《底盘控制 / 01-ROS控制》《04-机器人状态估计》：

| 话题 | 类型 | 用途 |
|---|---|---|
| `/odom` | nav_msgs/Odometry | EKF 融合里程计（轮式+IMU），需启动 `car_base.launch.py` |
| `/odom_raw` | nav_msgs/Odometry | 轮式里程计，底层 `/YB_Node` 开机即发布 |
| `/imu/data_raw` | sensor_msgs/Imu | IMU 加速度、角速度 |
| `/battery` | std_msgs/Float32 | 电池电压 |
| `/cmd_vel` | geometry_msgs/Twist | 当前速度指令 |

有 `/odom` 时用它，1 秒内没收到就自动改用 `/odom_raw`。位置是相对开机点的里程计坐标，不是 GPS。

## 1. 电脑端（Docker）

```powershell
cd C:\Users\25174\Desktop\小车数据上传
```
```powershell
docker compose up -d --build
```
浏览器打开 http://localhost:8080 。

Windows 防火墙需放行 UDP 9000 入站（管理员 PowerShell）：
```powershell
New-NetFirewallRule -DisplayName "car-telemetry UDP 9000" -Direction Inbound -Protocol UDP -LocalPort 9000 -Action Allow
```

没有小车时可以用模拟数据测试：
```powershell
python car_bridge\fake_car.py --host 127.0.0.1
```

## 2. 小车端

1. 电脑连上小车热点（文档默认热点 `ROSMASTER-M3`，密码 `12345678`），确认电脑 IP 是 `192.168.8.200`、能 ping 通 `192.168.8.88`。
2. 把 `car_bridge` 文件夹拷到小车（用户名：树莓派5 `pi`，Orin `jetson`，RDK X5 `sunrise`；密码均为 `yahboom`）：
   ```powershell
   scp -r car_bridge jetson@192.168.8.88:~/
   ```
3. SSH 登录小车：
   ```powershell
   ssh jetson@192.168.8.88
   ```
   - 树莓派5 主板：ROS2 在 Docker 里。先在宿主机执行 `bringup_m3`，再 `exec_m3` 进入容器。容器需要能访问 `~/car_bridge`（挂载目录或用 `docker cp` 拷进去）。
   - Orin / RDK X5：直接在终端运行。
4. 确认底层代理已启动（开机默认启动，否则执行 `start_agent`），`ros2 topic list` 能看到 `/odom_raw`。
5. 启动桥接：
   ```bash
   bash ~/car_bridge/start_bridge.sh 192.168.8.200 9000 20
   ```
   需要 EKF 融合里程计时，在前面加 `WITH_EKF=1`（会同时启动 `car_base.launch.py`）。

### 开机自启（可选，Orin / RDK X5）

```bash
sudo tee /etc/systemd/system/car_bridge.service >/dev/null <<'EOF'
[Unit]
Description=ROSMASTER-M3 telemetry bridge
After=network-online.target

[Service]
User=jetson
ExecStart=/bin/bash -lc 'bash /home/jetson/car_bridge/start_bridge.sh 192.168.8.200 9000 20'
Restart=always
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF
sudo systemctl daemon-reload && sudo systemctl enable --now car_bridge
```
用户名不是 `jetson` 时修改 `User` 和路径。树莓派5 需要把启动命令放进 ROS 容器内执行。

## 后端接口

| 接口 | 说明 |
|---|---|
| `GET /api/health` | 是否在线、来源 IP、收包数 |
| `GET /api/state` | 最新一帧数据 |
| `GET /api/trail` | 历史轨迹点 |
| `POST /api/trail/clear` | 清除轨迹 |
| `WS /ws` | 实时推送 |

## 排查

- 页面显示"等待小车数据"：在电脑上执行 `docker compose logs backend`，再检查防火墙和小车端是否报 `send failed`。
- 小车端没有数据：`ros2 topic hz /odom_raw` 确认话题有输出。
