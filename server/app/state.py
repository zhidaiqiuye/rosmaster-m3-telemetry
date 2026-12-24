"""遥测状态缓存、轨迹记录与多端控制权死手保护。"""
from __future__ import annotations

import math
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Callable, Optional

TRAIL_MAX_POINTS = 3000
SPEED_HISTORY_LIMIT = 120
TRAIL_MIN_DELTA_M = 0.01
OFFLINE_TIMEOUT_SEC = 2.0
DEADMAN_TIMEOUT_SEC = 0.5


def now_ms() -> int:
    return int(time.time() * 1000)


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny, cosy)


@dataclass
class TopicState:
    key: str
    label: str
    name: str
    messageType: str
    available: Optional[bool] = None
    lastMessageAt: Optional[int] = None
    messageCount: int = 0
    error: Optional[str] = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "key": self.key,
            "label": self.label,
            "name": self.name,
            "messageType": self.messageType,
            "available": self.available,
            "lastMessageAt": self.lastMessageAt,
            "messageCount": self.messageCount,
            "error": self.error,
        }


DEFAULT_TOPICS = (
    ("battery", "电池电压", "/battery", "std_msgs/msg/Float32"),
    ("odom", "里程计", "/odom_raw", "nav_msgs/msg/Odometry"),
    ("imu", "IMU 惯导", "/imu/data_raw", "sensor_msgs/msg/Imu"),
    ("lidar", "激光雷达", "/scan", "sensor_msgs/msg/LaserScan"),
    ("plan", "Nav2 规划路径", "/plan", "nav_msgs/msg/Path"),
    ("camera", "摄像头", "/camera/rgb/image_raw/compressed", "sensor_msgs/msg/CompressedImage"),
)


class TelemetryStore:
    """线程/协程内共享的最新遥测状态与历史轨迹缓存。"""

    def __init__(
        self,
        clock: Callable[[], float] = time.monotonic,
        wall_ms: Callable[[], int] = now_ms,
        trail_maxlen: int = TRAIL_MAX_POINTS,
        speed_maxlen: int = SPEED_HISTORY_LIMIT,
    ) -> None:
        self._clock = clock
        self._wall_ms = wall_ms
        self.trail: deque[list[float]] = deque(maxlen=trail_maxlen)
        self.speed_history: deque[dict[str, Any]] = deque(maxlen=speed_maxlen)
        self._rx_times: deque[float] = deque()

        self.version: int = 0
        self.rx_count: int = 0
        self.last_rx_monotonic: float = 0.0
        self.sender: Optional[str] = None
        self.distance: float = 0.0
        self._last_xy: Optional[tuple[float, float]] = None

        self.odom: dict[str, Any] = {
            "x": None,
            "y": None,
            "yaw": None,
            "vx": None,
            "vy": None,
            "wz": None,
            "source": "none",
            "receivedAt": None,
        }
        self.battery: dict[str, Any] = {"voltage": None, "receivedAt": None}
        self.imu: dict[str, Any] = {
            "ax": None,
            "ay": None,
            "az": None,
            "gx": None,
            "gy": None,
            "gz": None,
            "receivedAt": None,
        }
        self.camera: dict[str, Any] = {
            "src": None,
            "format": "",
            "fps": 0,
            "receivedAt": None,
        }
        self._camera_stamps: deque[int] = deque(maxlen=10)
        self.cmd_echo: dict[str, Any] = {
            "vx": None,
            "vy": None,
            "wz": None,
            "receivedAt": None,
        }
        self.lidar: dict[str, Any] = {
            "sectors": [],
            "angleMin": -math.pi,
            "angleStep": (2.0 * math.pi) / 72.0,
            "rangeMax": 12.0,
            "minRange": None,
            "receivedAt": None,
        }
        self.lidar_monotonic: float = 0.0
        self.plan: list[list[float]] = []
        self.nav2_action: dict[str, Any] = {
            "goalId": None,
            "status": None,
            "updatedAt": 0.0,
        }
        self.topics: dict[str, TopicState] = {}
        self._init_topics()

    def _init_topics(self) -> None:
        self.topics = {
            key: TopicState(key=key, label=label, name=name, messageType=msg_type)
            for key, label, name, msg_type in DEFAULT_TOPICS
        }

    def reset_for_source_change(self) -> None:
        """切换上游数据源时重置在线态与缓存，避免不同来源的数据混杂。"""
        self.trail.clear()
        self.speed_history.clear()
        self._rx_times.clear()
        self.rx_count = 0
        self.last_rx_monotonic = 0.0
        self.sender = None
        self.distance = 0.0
        self._last_xy = None
        self.odom = {
            "x": None,
            "y": None,
            "yaw": None,
            "vx": None,
            "vy": None,
            "wz": None,
            "source": "none",
            "receivedAt": None,
        }
        self.battery = {"voltage": None, "receivedAt": None}
        self.imu = {
            "ax": None,
            "ay": None,
            "az": None,
            "gx": None,
            "gy": None,
            "gz": None,
            "receivedAt": None,
        }
        self.camera = {"src": None, "format": "", "fps": 0, "receivedAt": None}
        self._camera_stamps.clear()
        self.cmd_echo = {"vx": None, "vy": None, "wz": None, "receivedAt": None}
        self.lidar = {
            "sectors": [],
            "angleMin": -math.pi,
            "angleStep": (2.0 * math.pi) / 72.0,
            "rangeMax": 12.0,
            "minRange": None,
            "receivedAt": None,
        }
        self.lidar_monotonic = 0.0
        self.plan = []
        self.nav2_action = {
            "goalId": None,
            "status": None,
            "updatedAt": 0.0,
        }
        self._init_topics()
        self.version += 1

    def _touch_rx(self, sender: Optional[str] = None) -> None:
        now = self._clock()
        self.last_rx_monotonic = now
        self.rx_count += 1
        self.version += 1
        if sender:
            self.sender = sender
        self._rx_times.append(now)
        while self._rx_times and now - self._rx_times[0] > 1.0:
            self._rx_times.popleft()

    def _mark_topic(
        self,
        key: str,
        *,
        name: Optional[str] = None,
        available: Optional[bool] = True,
        error: Optional[str] = None,
        increment: bool = True,
    ) -> None:
        topic = self.topics.get(key)
        if topic is None:
            return
        if name:
            topic.name = name
        if available is not None:
            topic.available = available
        topic.error = error
        if increment:
            topic.lastMessageAt = self._wall_ms()
            topic.messageCount += 1

    def set_topic_availability(
        self, key: str, available: bool, *, name: Optional[str] = None, error: Optional[str] = None
    ) -> None:
        topic = self.topics.get(key)
        if topic is None:
            return
        if name:
            topic.name = name
        topic.available = available
        topic.error = error
        self.version += 1

    def update_odom(
        self,
        *,
        x: float,
        y: float,
        yaw: float,
        vx: float,
        vy: float,
        wz: float,
        source: str = "odom_raw",
        topic_name: Optional[str] = None,
        sender: Optional[str] = None,
    ) -> None:
        ts = self._wall_ms()
        self.odom = {
            "x": x,
            "y": y,
            "yaw": yaw,
            "vx": vx,
            "vy": vy,
            "wz": wz,
            "source": source,
            "receivedAt": ts,
        }
        if self._last_xy is not None:
            step = math.hypot(x - self._last_xy[0], y - self._last_xy[1])
            if step < 2.0:  # 防止位姿跳变导致异常里程
                self.distance += step
        self._last_xy = (x, y)

        if not self.trail or (
            abs(self.trail[-1][0] - x) + abs(self.trail[-1][1] - y) > TRAIL_MIN_DELTA_M
        ):
            self.trail.append([round(x, 4), round(y, 4)])

        self.speed_history.append({"t": ts, "vx": vx, "vy": vy, "wz": wz})
        self._mark_topic("odom", name=topic_name)
        self._touch_rx(sender)

    def update_battery(self, voltage: float, *, sender: Optional[str] = None) -> None:
        ts = self._wall_ms()
        self.battery = {"voltage": float(voltage), "receivedAt": ts}
        self._mark_topic("battery")
        self._touch_rx(sender)

    def update_imu(
        self,
        *,
        ax: float,
        ay: float,
        az: float,
        gx: float,
        gy: float,
        gz: float,
        sender: Optional[str] = None,
    ) -> None:
        ts = self._wall_ms()
        self.imu = {
            "ax": ax,
            "ay": ay,
            "az": az,
            "gx": gx,
            "gy": gy,
            "gz": gz,
            "receivedAt": ts,
        }
        self._mark_topic("imu")
        self._touch_rx(sender)

    def update_camera(
        self,
        *,
        data_b64: str,
        fmt: str = "jpeg",
        topic_name: Optional[str] = None,
        sender: Optional[str] = None,
    ) -> None:
        ts = self._wall_ms()
        fmt_low = fmt.lower()
        mime = "image/png" if "png" in fmt_low else "image/jpeg"
        self._camera_stamps.append(ts)
        fps = 0
        if len(self._camera_stamps) >= 2:
            span = self._camera_stamps[-1] - self._camera_stamps[0]
            if span > 0:
                fps = round((len(self._camera_stamps) - 1) * 1000 / span)
        self.camera = {
            "src": f"data:{mime};base64,{data_b64}",
            "format": fmt_low,
            "fps": fps,
            "receivedAt": ts,
        }
        self._mark_topic("camera", name=topic_name)
        self._touch_rx(sender)

    def update_cmd_echo(self, vx: float, vy: float, wz: float) -> None:
        self.cmd_echo = {"vx": vx, "vy": vy, "wz": wz, "receivedAt": self._wall_ms()}

    def update_lidar(
        self,
        *,
        sectors: list[Optional[float]],
        angle_min: float = -math.pi,
        angle_step: Optional[float] = None,
        range_max: float = 12.0,
        min_range: Optional[float] = None,
        topic_name: Optional[str] = None,
        sender: Optional[str] = None,
    ) -> None:
        ts = self._wall_ms()
        count = len(sectors)
        step = angle_step if angle_step is not None else ((2.0 * math.pi) / max(1, count))
        computed_min = min_range
        if computed_min is None:
            valid = [float(d) for d in sectors if isinstance(d, (int, float)) and math.isfinite(d)]
            computed_min = round(min(valid), 3) if valid else None
        self.lidar = {
            "sectors": list(sectors),
            "angleMin": float(angle_min),
            "angleStep": float(step),
            "rangeMax": float(range_max),
            "minRange": computed_min,
            "receivedAt": ts,
        }
        self.lidar_monotonic = self._clock()
        self._mark_topic("lidar", name=topic_name)
        self._touch_rx(sender)

    def lidar_age_sec(self) -> float:
        if self.lidar_monotonic <= 0.0:
            return float("inf")
        return max(0.0, self._clock() - self.lidar_monotonic)

    def update_plan(
        self,
        points: list[list[float]],
        *,
        topic_name: Optional[str] = None,
        sender: Optional[str] = None,
    ) -> None:
        self.plan = [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in points if len(p) >= 2][:120]
        if self.plan:
            self._mark_topic("plan", name=topic_name)
        self._touch_rx(sender)

    def clear_plan(self) -> None:
        if self.plan:
            self.plan = []
            self.version += 1

    def set_local_plan(self, points: list[list[float]]) -> None:
        """更新工作台无图避障生成的局部平滑路径（不影响在线判定、rxHz 或 Nav2 /plan 话题状态）。"""
        formatted = [
            [round(float(p[0]), 3), round(float(p[1]), 3)]
            for p in points
            if len(p) >= 2
        ][:120]
        if formatted != self.plan:
            self.plan = formatted
            self.version += 1

    def update_nav2_action(self, goal_id: str, status: int) -> None:
        self.nav2_action = {
            "goalId": str(goal_id),
            "status": int(status),
            "updatedAt": self._clock(),
        }
        self.version += 1

    def clear_trail(self) -> None:
        self.trail.clear()
        self.distance = 0.0
        if self.odom["x"] is not None and self.odom["y"] is not None:
            self._last_xy = (self.odom["x"], self.odom["y"])
            self.trail.append([round(self.odom["x"], 4), round(self.odom["y"], 4)])
        else:
            self._last_xy = None
        self.version += 1

    def is_online(self) -> bool:
        return (
            self.last_rx_monotonic > 0.0
            and (self._clock() - self.last_rx_monotonic) < OFFLINE_TIMEOUT_SEC
        )

    def rx_hz(self) -> int:
        now = self._clock()
        while self._rx_times and now - self._rx_times[0] > 1.0:
            self._rx_times.popleft()
        return len(self._rx_times) if self.is_online() else 0

    def status_dict(self) -> dict[str, Any]:
        return {
            "online": self.is_online(),
            "sender": self.sender,
            "rxCount": self.rx_count,
            "rxHz": self.rx_hz(),
        }

    def state_snapshot(self) -> dict[str, Any]:
        return {
            "odom": dict(self.odom),
            "distance": round(self.distance, 4),
            "battery": dict(self.battery),
            "imu": dict(self.imu),
            "lidar": {
                "sectors": list(self.lidar["sectors"]),
                "angleMin": self.lidar["angleMin"],
                "angleStep": self.lidar["angleStep"],
                "rangeMax": self.lidar["rangeMax"],
                "minRange": self.lidar["minRange"],
                "receivedAt": self.lidar["receivedAt"],
            },
            "plan": list(self.plan),
            "camera": dict(self.camera),
            "cmdEcho": dict(self.cmd_echo),
            "topics": [t.to_dict() for t in self.topics.values()],
        }

    def trail_snapshot(self) -> dict[str, Any]:
        return {
            "points": list(self.trail),
            "distance": round(self.distance, 4),
            "speedHistory": list(self.speed_history),
        }


class ControlGuard:
    """多浏览器共享连接时的单控制权锁 + 服务端死手停机保护。"""

    def __init__(
        self,
        clock: Callable[[], float] = time.monotonic,
        deadman_timeout_sec: float = DEADMAN_TIMEOUT_SEC,
    ) -> None:
        self._clock = clock
        self.deadman_timeout_sec = deadman_timeout_sec
        self.holder_id: Optional[str] = None
        self.last_cmd: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.last_cmd_at: float = 0.0
        self.deadman_triggered: bool = False

    def acquire(self, client_id: str) -> tuple[bool, str]:
        if self.holder_id is None or self.holder_id == client_id:
            self.holder_id = client_id
            self.deadman_triggered = False
            self.last_cmd_at = self._clock()
            return True, "ok"
        return False, "遥控控制权正被另一个浏览器窗口占用"

    def release(self, client_id: str) -> bool:
        if self.holder_id != client_id:
            return False
        self.holder_id = None
        self.last_cmd = (0.0, 0.0, 0.0)
        self.last_cmd_at = self._clock()
        return True

    def on_disconnect(self, client_id: str) -> bool:
        return self.release(client_id)

    def accept_cmd(self, client_id: str, vx: float, vy: float, wz: float) -> tuple[bool, str]:
        if self.holder_id != client_id:
            return False, "当前客户端未持有遥控解锁权"
        self.last_cmd = (float(vx), float(vy), float(wz))
        self.last_cmd_at = self._clock()
        self.deadman_triggered = False
        return True, "ok"

    def force_halt(self) -> None:
        """全局急停：任何客户端随时可触发，强制清除控制权并清零速度。"""
        self.holder_id = None
        self.last_cmd = (0.0, 0.0, 0.0)
        self.last_cmd_at = self._clock()
        self.deadman_triggered = False

    def check_deadman(self) -> bool:
        """若持有者持续输出非零速度但超过阈值未刷新指令，返回 True 触发后端自动刹停。"""
        if self.holder_id is None:
            return False
        vx, vy, wz = self.last_cmd
        if vx == 0.0 and vy == 0.0 and wz == 0.0:
            return False
        if self._clock() - self.last_cmd_at > self.deadman_timeout_sec:
            self.last_cmd = (0.0, 0.0, 0.0)
            self.deadman_triggered = True
            return True
        return False

    def status_for(self, client_id: Optional[str] = None) -> dict[str, Any]:
        return {
            "holderId": self.holder_id,
            "isHolder": client_id is not None and self.holder_id == client_id,
            "lockedByOther": self.holder_id is not None and self.holder_id != client_id,
            "deadmanTriggered": self.deadman_triggered,
        }

    def active_target(self) -> tuple[float, float, float]:
        if self.holder_id is None:
            return (0.0, 0.0, 0.0)
        return self.last_cmd


def _ramp_axis(current: float, target: float, accel: float, decel: float, dt: float) -> float:
    diff = target - current
    if abs(diff) < 1e-6:
        return target
    # 加速（同向且绝对值增大）用较柔和加速度；松手减速或反向制动用更快减速度
    is_accelerating = (current * target >= 0.0) and (abs(target) > abs(current))
    rate = accel if is_accelerating else decel
    max_step = max(0.0, rate * dt)
    if abs(diff) <= max_step:
        return target
    return current + math.copysign(max_step, diff)


class VelocitySmoother:
    """三自由度速度斜坡平滑器：消除阶跃顿挫，急停时支持瞬间归零。"""

    def __init__(
        self,
        linear_accel: float = 1.6,
        linear_decel: float = 2.8,
        angular_accel: float = 3.5,
        angular_decel: float = 5.5,
    ) -> None:
        self.linear_accel = linear_accel
        self.linear_decel = linear_decel
        self.angular_accel = angular_accel
        self.angular_decel = angular_decel
        self.current: tuple[float, float, float] = (0.0, 0.0, 0.0)

    def step(self, target: tuple[float, float, float], dt: float) -> tuple[float, float, float]:
        vx = _ramp_axis(self.current[0], target[0], self.linear_accel, self.linear_decel, dt)
        vy = _ramp_axis(self.current[1], target[1], self.linear_accel, self.linear_decel, dt)
        wz = _ramp_axis(self.current[2], target[2], self.angular_accel, self.angular_decel, dt)
        if target[0] == 0.0 and abs(vx) < 1e-4:
            vx = 0.0
        if target[1] == 0.0 and abs(vy) < 1e-4:
            vy = 0.0
        if target[2] == 0.0 and abs(wz) < 1e-4:
            wz = 0.0
        self.current = (vx, vy, wz)
        return self.current

    def reset_zero(self) -> None:
        self.current = (0.0, 0.0, 0.0)
