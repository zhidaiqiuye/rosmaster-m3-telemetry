#!/usr/bin/env python3
"""模拟小车：不依赖 ROS，按 car_bridge.py 相同格式发送 UDP 数据，用于在电脑上测试网站。

用法：python fake_car.py --host 127.0.0.1 --port 9000
"""
import argparse
import json
import math
import random
import socket
import time

ap = argparse.ArgumentParser()
ap.add_argument("--host", default="127.0.0.1")
ap.add_argument("--port", type=int, default=9000)
ap.add_argument("--rate", type=float, default=20.0)
args = ap.parse_args()

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
x = y = yaw = 0.0
battery = 12.1
seq = 0
dt = 1.0 / args.rate
t0 = time.time()
print(f"fake car -> udp://{args.host}:{args.port}")
while True:
    t = time.time() - t0
    vx = 0.3 + 0.1 * math.sin(t / 5)
    vy = 0.05 * math.sin(t / 3)          # 麦轮可横移
    wz = 0.35 * math.sin(t / 8)
    # 车体坐标速度转到 odom 坐标系积分
    x += (vx * math.cos(yaw) - vy * math.sin(yaw)) * dt
    y += (vx * math.sin(yaw) + vy * math.cos(yaw)) * dt
    yaw = math.atan2(math.sin(yaw + wz * dt), math.cos(yaw + wz * dt))
    battery = max(10.0, battery - 0.00002)
    seq += 1
    pose = {"x": x, "y": y, "yaw": yaw, "vx": vx, "vy": vy, "wz": wz}
    pkt = {
        "type": "car_state", "seq": seq, "t": time.time(), "source": "odom",
        "pose": pose, "odom_raw": pose,
        "imu": {"ax": random.gauss(0, 0.05), "ay": random.gauss(0, 0.05), "az": 9.8 + random.gauss(0, 0.05),
                "gx": random.gauss(0, 0.01), "gy": random.gauss(0, 0.01), "gz": wz + random.gauss(0, 0.01)},
        "battery": round(battery, 2),
        "cmd": {"vx": vx, "vy": vy, "wz": wz},
    }
    sock.sendto(json.dumps(pkt).encode(), (args.host, args.port))
    time.sleep(dt)
