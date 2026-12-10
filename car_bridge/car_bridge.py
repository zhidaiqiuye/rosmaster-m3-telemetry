#!/usr/bin/env python3
"""ROSMASTER-M3 数据桥接节点（运行在小车上）。

订阅底盘 ROS2 话题，把位置、速度、航向、IMU、电池电压打包成 JSON，
通过 UDP 发送到电脑上的后端服务。

话题来源（见亚博 ROSMASTER-M3 文档《01-ROS控制》《04-机器人状态估计》）：
  /odom          nav_msgs/Odometry   EKF 融合里程计（需启动 car_base.launch.py）
  /odom_raw      nav_msgs/Odometry   轮式里程计（底层 /YB_Node 发布，开机即有）
  /imu/data_raw  sensor_msgs/Imu     9 轴 IMU 原始数据
  /battery       std_msgs/Float32    电池电压 (V)
  /cmd_vel       geometry_msgs/Twist 当前速度指令

位姿来源（--pose 参数，默认 auto）：
  odom      使用 /odom 的位置
  odom_raw  使用 /odom_raw 的位置
  integrate 本程序用 /odom_raw 的速度自行积分（航向用 IMU 陀螺仪 z 轴）
  auto      /odom 新鲜且位置会变化 -> /odom；否则 /odom_raw 位置会变化 -> /odom_raw；
            都不变化（例如固件只发速度、不发位置）-> integrate

用法：
  python3 car_bridge.py --host 192.168.8.200 --port 9000 --rate 20
"""
import argparse
import json
import math
import socket
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32

# best-effort 订阅：可以同时接收 reliable 和 best-effort 发布者（micro-ROS 常用 best-effort）
QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=10)


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class OdomTrack:
    """记录一个里程计话题的最新值，并判断它的位置是否真的在更新。"""

    def __init__(self):
        self.data = None
        self.time = 0.0
        self.count = 0
        self.first_xy = None
        self.moves = False   # 位置是否曾经变化过

    def update(self, msg):
        p, t = msg.pose.pose.position, msg.twist.twist
        self.data = {"x": p.x, "y": p.y, "yaw": yaw_from_quat(msg.pose.pose.orientation),
                     "vx": t.linear.x, "vy": t.linear.y, "wz": t.angular.z}
        self.time = time.time()
        self.count += 1
        if self.first_xy is None:
            self.first_xy = (p.x, p.y)
        elif abs(p.x - self.first_xy[0]) + abs(p.y - self.first_xy[1]) > 0.002:
            self.moves = True

    def fresh(self, sec=1.0):
        return self.data is not None and time.time() - self.time < sec


class CarBridge(Node):
    def __init__(self, host, port, rate, pose_mode):
        super().__init__("car_bridge")
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.pose_mode = pose_mode
        self.seq = 0

        self.odom = OdomTrack()
        self.odom_raw = OdomTrack()
        self.imu = None
        self.imu_count = 0
        self.imu_gz = None
        self.imu_time = 0.0
        self.battery = None
        self.cmd = None

        # 自行积分的位姿
        self.ix = self.iy = self.iyaw = 0.0
        self.last_int_time = None

        self.create_subscription(Odometry, "/odom", self.odom.update, QOS)
        self.create_subscription(Odometry, "/odom_raw", self.on_odom_raw, QOS)
        self.create_subscription(Imu, "/imu/data_raw", self.on_imu, QOS)
        self.create_subscription(Float32, "/battery", self.on_battery, QOS)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, QOS)

        self.create_timer(1.0 / rate, self.send)
        self.create_timer(2.0, self.report)
        self.get_logger().info(f"car_bridge -> udp://{host}:{port} @ {rate} Hz, pose={pose_mode}")

    def on_odom_raw(self, msg):
        now = time.time()
        self.odom_raw.update(msg)
        d = self.odom_raw.data
        # 用速度积分位姿；航向优先用 IMU 陀螺仪（0.5 秒内有数据时）
        if self.last_int_time is not None:
            dt = now - self.last_int_time
            if 0 < dt < 0.5:
                wz = self.imu_gz if (self.imu_gz is not None and now - self.imu_time < 0.5) else d["wz"]
                self.iyaw = wrap(self.iyaw + wz * dt)
                c, s = math.cos(self.iyaw), math.sin(self.iyaw)
                self.ix += (d["vx"] * c - d["vy"] * s) * dt
                self.iy += (d["vx"] * s + d["vy"] * c) * dt
        self.last_int_time = now

    def on_imu(self, msg):
        a, g = msg.linear_acceleration, msg.angular_velocity
        self.imu = {"ax": a.x, "ay": a.y, "az": a.z, "gx": g.x, "gy": g.y, "gz": g.z}
        self.imu_gz = g.z
        self.imu_time = time.time()
        self.imu_count += 1

    def on_battery(self, msg):
        self.battery = float(msg.data)

    def on_cmd(self, msg):
        self.cmd = {"vx": msg.linear.x, "vy": msg.linear.y, "wz": msg.angular.z}

    def integrated_pose(self):
        d = self.odom_raw.data
        if d is None:
            return None
        return {"x": self.ix, "y": self.iy, "yaw": self.iyaw, "vx": d["vx"], "vy": d["vy"], "wz": d["wz"]}

    def pick_pose(self):
        m = self.pose_mode
        if m == "odom":
            return "odom", self.odom.data
        if m == "odom_raw":
            return "odom_raw", self.odom_raw.data
        if m == "integrate":
            return "integrate", self.integrated_pose()
        # auto
        if self.odom.fresh() and self.odom.moves:
            return "odom", self.odom.data
        if self.odom_raw.fresh() and self.odom_raw.moves:
            return "odom_raw", self.odom_raw.data
        if self.odom_raw.fresh():
            return "integrate", self.integrated_pose()
        if self.odom.fresh():
            return "odom", self.odom.data
        return "none", None

    def send(self):
        source, pose = self.pick_pose()
        if pose is None and self.imu is None and self.battery is None:
            return
        self.seq += 1
        packet = {
            "type": "car_state",
            "seq": self.seq,
            "t": time.time(),
            "source": source,
            "pose": pose,
            "odom_raw": self.odom_raw.data,
            "imu": self.imu,
            "battery": self.battery,
            "cmd": self.cmd,
        }
        try:
            self.sock.sendto(json.dumps(packet).encode("utf-8"), self.addr)
        except OSError as e:
            # 网络暂时不可达时不退出，下个周期重试
            self.get_logger().warn(f"send failed: {e}", throttle_duration_sec=5.0)

    def report(self):
        """每 2 秒打印一次各话题收到的条数和当前位姿，方便排查。"""
        source, pose = self.pick_pose()
        r = self.odom_raw.data
        raw = (f"x={r['x']:.3f} y={r['y']:.3f} vx={r['vx']:.3f} vy={r['vy']:.3f} wz={r['wz']:.3f}"
               if r else "无数据")
        p = f"x={pose['x']:.3f} y={pose['y']:.3f} yaw={math.degrees(pose['yaw']):.1f}" if pose else "无"
        self.get_logger().info(
            f"收到 odom={self.odom.count} odom_raw={self.odom_raw.count} imu={self.imu_count} | "
            f"odom_raw: {raw} | 位置变化 odom={self.odom.moves} odom_raw={self.odom_raw.moves} | "
            f"发送 source={source} {p} seq={self.seq}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="192.168.8.200", help="电脑 IP")
    ap.add_argument("--port", type=int, default=9000, help="后端 UDP 端口")
    ap.add_argument("--rate", type=float, default=20.0, help="发送频率 Hz")
    ap.add_argument("--pose", default="auto", choices=["auto", "odom", "odom_raw", "integrate"],
                    help="位姿来源")
    args, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    node = CarBridge(args.host, args.port, args.rate, args.pose)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
