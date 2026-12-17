#!/usr/bin/env python3
"""ROSMASTER-M3 车端双向轻量桥接节点（ROS 2 / rclpy）。

功能：
  1. 以 BEST_EFFORT QoS 订阅 /odom、/odom_raw、/imu/data_raw、/battery、/cmd_vel，
     支持 odom -> odom_raw -> integrate（速度+IMU 积分）三级位姿降级，以 UDP JSON 推送至电脑端后端；
  2. 监听本地 UDP 控制端口（默认 9001）接收电脑端后端下发的 cmd_vel 指令并发布到 ROS 2 /cmd_vel；
  3. 内置 500ms 车端看门狗：若正在行驶但超过 0.5 秒未收到新的 cmd_vel，自动向底盘补发零速刹停。

用法：
  python3 car_bridge.py --host 192.168.8.200 --port 9000 --cmd-port 9001 --rate 20
"""
import argparse
import json
import math
import socket
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32

QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)
WATCHDOG_TIMEOUT_SEC = 0.5


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class OdomTrack:
    def __init__(self):
        self.data = None
        self.time = 0.0
        self.count = 0
        self.first_xy = None
        self.moves = False

    def update(self, msg):
        p, t = msg.pose.pose.position, msg.twist.twist
        self.data = {
            "x": p.x,
            "y": p.y,
            "yaw": yaw_from_quat(msg.pose.pose.orientation),
            "vx": t.linear.x,
            "vy": t.linear.y,
            "wz": t.angular.z,
        }
        self.time = time.time()
        self.count += 1
        if self.first_xy is None:
            self.first_xy = (p.x, p.y)
        elif abs(p.x - self.first_xy[0]) + abs(p.y - self.first_xy[1]) > 0.002:
            self.moves = True

    def fresh(self, sec=1.0):
        return self.data is not None and time.time() - self.time < sec


class CarBidirectionalBridge(Node):
    def __init__(self, car_id, host, port, cmd_port, rate, pose_mode):
        super().__init__("m3_console_bridge")
        self.car_id = car_id
        self.addr = (host, port)
        self.cmd_port = cmd_port
        self.pose_mode = pose_mode
        self.seq = 0

        self.tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx_sock.bind(("0.0.0.0", cmd_port))
        self.rx_sock.setblocking(False)

        self.odom = OdomTrack()
        self.odom_raw = OdomTrack()
        self.imu = None
        self.imu_gz = None
        self.imu_time = 0.0
        self.battery = None
        self.cmd = None

        self.ix = self.iy = self.iyaw = 0.0
        self.last_int_time = None

        self.last_rx_cmd = (0.0, 0.0, 0.0)
        self.last_rx_cmd_time = 0.0

        self.create_subscription(Odometry, "/odom", self.odom.update, QOS)
        self.create_subscription(Odometry, "/odom_raw", self.on_odom_raw, QOS)
        self.create_subscription(Imu, "/imu/data_raw", self.on_imu, QOS)
        self.create_subscription(Float32, "/battery", self.on_battery, QOS)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, QOS)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        self.create_timer(1.0 / rate, self.send)
        self.create_timer(0.02, self.poll_cmd_udp)
        self.create_timer(2.0, self.report)
        self.get_logger().info(
            f"m3_console_bridge -> udp://{host}:{port} @ {rate} Hz | cmd_port={cmd_port} | pose={pose_mode}"
        )

    def on_odom_raw(self, msg):
        now = time.time()
        self.odom_raw.update(msg)
        d = self.odom_raw.data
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

    def on_battery(self, msg):
        self.battery = float(msg.data)

    def on_cmd(self, msg):
        self.cmd = {"vx": msg.linear.x, "vy": msg.linear.y, "wz": msg.angular.z}

    def publish_twist(self, vx, vy, wz):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)
        self.cmd_pub.publish(msg)

    def poll_cmd_udp(self):
        while True:
            try:
                data, _ = self.rx_sock.recvfrom(4096)
            except BlockingIOError:
                break
            except OSError:
                break
            try:
                pkt = json.loads(data.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue
            if not isinstance(pkt, dict) or pkt.get("type") != "cmd_vel":
                continue
            if pkt.get("car_id") and pkt["car_id"] != self.car_id:
                continue
            vx = float(pkt.get("vx", 0.0))
            vy = float(pkt.get("vy", 0.0))
            wz = float(pkt.get("wz", 0.0))
            self.last_rx_cmd = (vx, vy, wz)
            self.last_rx_cmd_time = time.monotonic()
            self.publish_twist(vx, vy, wz)

        if self.last_rx_cmd != (0.0, 0.0, 0.0):
            if time.monotonic() - self.last_rx_cmd_time > WATCHDOG_TIMEOUT_SEC:
                self.get_logger().warn("cmd_vel watchdog timeout (>0.5s), stopping chassis")
                self.last_rx_cmd = (0.0, 0.0, 0.0)
                self.publish_twist(0.0, 0.0, 0.0)

    def integrated_pose(self):
        d = self.odom_raw.data
        if d is None:
            return None
        return {
            "x": self.ix,
            "y": self.iy,
            "yaw": self.iyaw,
            "vx": d["vx"],
            "vy": d["vy"],
            "wz": d["wz"],
        }

    def pick_pose(self):
        m = self.pose_mode
        if m == "odom":
            return "odom", self.odom.data
        if m == "odom_raw":
            return "odom_raw", self.odom_raw.data
        if m == "integrate":
            return "integrate", self.integrated_pose()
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
            "car_id": self.car_id,
            "seq": self.seq,
            "t": time.time(),
            "cmd_port": self.cmd_port,
            "source": source,
            "pose": pose,
            "pose_age": max(0.0, time.time() - (self.odom if source == "odom" else self.odom_raw).time),
            "imu": self.imu,
            "battery": self.battery,
            "cmd": self.cmd,
        }
        try:
            self.tx_sock.sendto(json.dumps(packet).encode("utf-8"), self.addr)
        except OSError as e:
            self.get_logger().warn(f"send failed: {e}", throttle_duration_sec=5.0)

    def report(self):
        source, pose = self.pick_pose()
        p = f"x={pose['x']:.3f} y={pose['y']:.3f} yaw={math.degrees(pose['yaw']):.1f}" if pose else "无"
        self.get_logger().info(
            f"odom={self.odom.count} odom_raw={self.odom_raw.count} | source={source} {p} | seq={self.seq}"
        )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--car-id", default="m3-01", help="小车编号（多车复用同一 UDP 端口时用于区分）")
    ap.add_argument("--host", default="192.168.8.200", help="电脑端 IP")
    ap.add_argument("--port", type=int, default=9000, help="电脑端遥测 UDP 端口")
    ap.add_argument("--cmd-port", type=int, default=9001, help="车端接收控制 UDP 端口")
    ap.add_argument("--rate", type=float, default=20.0, help="遥测上报频率 Hz")
    ap.add_argument("--pose", default="auto", choices=["auto", "odom", "odom_raw", "integrate"])
    args, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    node = CarBidirectionalBridge(
        args.car_id, args.host, args.port, args.cmd_port, args.rate, args.pose
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_twist(0.0, 0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
