"""ROS 2 Humble entry point. Run from the extracted vehicle bundle."""
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from app.onboard import Controller, ZERO


class Vehicle(Node):
    def __init__(self, robot):
        super().__init__('m3_onboard')
        self.core = Controller(robot)
        self.zero_tail = 0
        self.drive = self.create_publisher(Twist, '/cmd_vel', 1)
        self.status = self.create_publisher(String, '/m3_nav/status', 1)
        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        static = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, '/odom_raw', self.odom, sensor)
        self.create_subscription(LaserScan, '/scan', self.scan, sensor)
        self.create_subscription(TFMessage, '/tf_static', self.tf, static)
        self.create_subscription(String, '/m3_nav/command', self.command, 10)
        self.create_timer(.02, self.control)
        self.create_timer(.1, self.report)

    def tf(self, msg):
        self.core.laser.static_tf(message_to_ordereddict(msg))

    def scan(self, msg):
        data = message_to_ordereddict(msg)
        data['ranges'] = [r if math.isfinite(r) else None for r in msg.ranges]
        self.core.scan(data, time.monotonic())

    def odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if abs(math.hypot(q.x,q.y,q.z,q.w)-1) > .01:
            return
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        stamp = msg.header.stamp
        self.core.odometry(dict(x=p.x, y=p.y, yaw=yaw, vx=v.x, vy=v.y, wz=w.z),
                           stamp.sec + stamp.nanosec/1e9, time.monotonic())

    def publish(self, velocity):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = map(float, velocity)
        self.drive.publish(msg)
        if velocity != ZERO:
            self.zero_tail = 3
        elif self.zero_tail:
            self.zero_tail -= 1

    def command(self, msg):
        try:
            if self.core.command(json.loads(msg.data), time.monotonic()) == ZERO:
                self.publish(ZERO)
        except (ValueError, TypeError, KeyError, AttributeError, OverflowError):
            self.publish(self.core.stop('控制消息无效'))

    def report(self):
        self.core.conflict = (self.count_publishers('/cmd_vel') != 1 or
                              self.drive.get_subscription_count() == 0)
        data = json.dumps(self.core.report(time.monotonic()), allow_nan=False)
        self.status.publish(String(data=data))

    def control(self):
        now = time.monotonic()
        velocity = self.core.tick(now)
        end = time.monotonic()
        if velocity != ZERO and end >= self.core.deadline:
            velocity = self.core.expire_lease(end)
        elif velocity != ZERO and self.core.active and self.core.problem(end):
            velocity = self.core.stop('车端控制超时')
        if velocity != ZERO or self.zero_tail:
            self.publish(velocity)


if __name__ == '__main__':
    if len(sys.argv) != 2:
        raise SystemExit('python3 jetson_nav.py m3-03')
    import signal
    from rclpy.signals import SignalHandlerOptions
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Vehicle(sys.argv[1])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish(ZERO)
            rclpy.shutdown()
        node.destroy_node()
