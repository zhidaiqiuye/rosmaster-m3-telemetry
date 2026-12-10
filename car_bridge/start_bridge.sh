#!/bin/bash
# 在小车的 ROS2 环境里启动桥接节点。
# 树莓派5 主板：先在宿主机执行 bringup_m3 启动容器，再 exec_m3 进入容器后运行本脚本。
# Jetson Orin / RDK X5 主板：直接在终端运行本脚本。
#
# 用法：bash start_bridge.sh [电脑IP] [端口] [频率Hz] [位姿来源 auto|odom|odom_raw|integrate]
HOST=${1:-192.168.8.200}
PORT=${2:-9000}
RATE=${3:-20}
POSE=${4:-auto}

DIR="$(cd "$(dirname "$0")" && pwd)"

# 加载 ROS2 环境（容器内一般已在 .bashrc 中加载，这里兜底）
[ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash
[ -f ~/yahboomM3_ws/user_ws/install/setup.bash ] && source ~/yahboomM3_ws/user_ws/install/setup.bash

# 可选：启动 EKF 融合里程计，提供 /odom（不启动则桥接程序自动使用 /odom_raw）
if [ "$WITH_EKF" = "1" ]; then
  ros2 launch m3_bringup car_base.launch.py &
  sleep 3
fi

exec python3 "$DIR/car_bridge.py" --host "$HOST" --port "$PORT" --rate "$RATE" --pose "$POSE"
