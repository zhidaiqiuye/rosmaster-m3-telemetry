#!/bin/bash
# 在小车的 ROS 2 环境中启动双向桥接节点（支持多车 --car-id 区分）。
# 用法：bash start_bridge.sh [电脑IP] [小车ID] [遥测UDP端口] [车端控制UDP端口] [频率Hz] [位姿模式]
HOST=${1:-192.168.137.1}
CAR_ID=${2:-m3-01}
PORT=${3:-9000}
CMD_PORT=${4:-9001}
RATE=${5:-20}
POSE=${6:-auto}

DIR="$(cd "$(dirname "$0")" && pwd)"

# 多车同局域网默认开启本机 DDS 隔离，避免默认 ROS_DOMAIN_ID=30 互相串台
if [ "${ISOLATE_DDS:-1}" = "1" ]; then
  export ROS_LOCALHOST_ONLY=1
fi

[ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash
[ -f /opt/ros/kilted/setup.bash ] && source /opt/ros/kilted/setup.bash
[ -f ~/yahboomM3_ws/user_ws/install/setup.bash ] && source ~/yahboomM3_ws/user_ws/install/setup.bash

if [ "$WITH_EKF" = "1" ]; then
  ros2 launch m3_bringup car_base.launch.py &
  sleep 3
fi

exec python3 "$DIR/car_bridge.py" --car-id "$CAR_ID" --host "$HOST" --port "$PORT" --cmd-port "$CMD_PORT" --rate "$RATE" --pose "$POSE"
