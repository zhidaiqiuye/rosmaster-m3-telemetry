"""上游车端通信适配器：Mock 模拟小车 / UDP 双向桥接 / rosbridge 代理。"""
from __future__ import annotations

import asyncio
import base64
import io
import json
import logging
import math
import random
import socket
import time
from abc import ABC, abstractmethod
from typing import Any, Optional

import websockets

try:
    from PIL import Image as PilImage
except Exception:  # pragma: no cover
    PilImage = None  # type: ignore[assignment]

from .models import ConnectionConfig
from .navigator import downsample_laser_ranges
from .state import TelemetryStore, wrap_angle, yaw_from_quaternion

MOCK_ROBOT_RADIUS_M = 0.20
MOCK_LIDAR_SECTORS = 72
MOCK_LIDAR_MAX_RANGE_M = 8.0


def _pick_best_camera_topic(topics: list[str], types: list[str]) -> Optional[tuple[str, str]]:
    """优先挑选彩色 CompressedImage；若车端无压缩流（如奥比中光 DaBai），降级挑选彩色 raw Image。"""
    def _score_name(name: str) -> int:
        low = name.lower()
        score = 0
        if "color" in low or "rgb" in low:
            score += 20
        if "image_raw" in low:
            score += 5
        if "depth" in low or "/ir/" in low or "infra" in low:
            score -= 50
        return score

    compressed = [
        (name, mtype)
        for name, mtype in zip(topics, types)
        if mtype == "sensor_msgs/msg/CompressedImage"
    ]
    if compressed:
        compressed.sort(key=lambda item: _score_name(item[0]), reverse=True)
        return compressed[0]

    raw_imgs = [
        (name, mtype)
        for name, mtype in zip(topics, types)
        if mtype == "sensor_msgs/msg/Image"
        and "depth" not in name.lower()
        and "/ir/" not in name.lower()
        and "infra" not in name.lower()
    ]
    if raw_imgs:
        raw_imgs.sort(key=lambda item: _score_name(item[0]), reverse=True)
        return raw_imgs[0]
    return None


def _encode_raw_ros_image_to_jpeg_b64(msg: dict[str, Any]) -> Optional[str]:
    """将 rosbridge 发来的 sensor_msgs/msg/Image (rgb8/bgr8/mono8) 转为 JPEG base64。"""
    if PilImage is None:
        return None
    width = int(msg.get("width") or 0)
    height = int(msg.get("height") or 0)
    encoding = str(msg.get("encoding") or "").lower()
    raw_data = msg.get("data")
    if width <= 0 or height <= 0 or not raw_data:
        return None
    try:
        if isinstance(raw_data, str):
            buf = base64.b64decode(raw_data)
        elif isinstance(raw_data, list):
            buf = bytes(raw_data)
        else:
            return None

        if encoding == "rgb8":
            img = PilImage.frombytes("RGB", (width, height), buf)
        elif encoding == "bgr8":
            img = PilImage.frombytes("RGB", (width, height), buf, "raw", "BGR")
        elif encoding == "rgba8":
            img = PilImage.frombytes("RGBA", (width, height), buf).convert("RGB")
        elif encoding == "bgra8":
            img = PilImage.frombytes("RGBA", (width, height), buf, "raw", "BGRA").convert("RGB")
        elif encoding in ("mono8", "8uc1"):
            img = PilImage.frombytes("L", (width, height), buf)
        else:
            return None

        out = io.BytesIO()
        img.save(out, format="JPEG", quality=68)
        return base64.b64encode(out.getvalue()).decode("ascii")
    except Exception:
        return None


def _ray_circle_hit(ox: float, oy: float, dx: float, dy: float, cx: float, cy: float, r: float) -> Optional[float]:
    """2D 射线 (ox,oy)+t*(dx,dy) 与圆 (cx,cy,r) 的最近正交点距离 t。"""
    fx = ox - cx
    fy = oy - cy
    b = 2.0 * (fx * dx + fy * dy)
    c = fx * fx + fy * fy - r * r
    disc = b * b - 4.0 * c
    if disc < 0.0:
        return None
    root = math.sqrt(disc)
    t1 = (-b - root) * 0.5
    if t1 >= 0.05:
        return t1
    t2 = (-b + root) * 0.5
    if t2 >= 0.05:
        return t2
    return None

log = logging.getLogger("m3-server.adapters")

# 注意：Yahboom 默认自启的 joy_ctrl 在 Joy_active=True 时会以 ~18Hz 持续向 /cmd_vel 广播零速，
# 必须视为真实冲突并报警提醒停用，不可列入白名单。
BENIGN_CMD_VEL_PUBLISHERS = (
    "rosbridge",
    "m3_console_bridge",
    "velocity_smoother",
    "behavior_server",
    "controller_server",
    "twist_mux",
)
NAV2_PUBLISHER_HINTS = ("velocity_smoother", "controller_server", "behavior_server")


class BaseAdapter(ABC):
    def __init__(self, store: TelemetryStore, config: ConnectionConfig) -> None:
        self.store = store
        self.config = config
        self.connected: bool = False
        self.last_error: Optional[str] = None
        self.cmd_vel_conflict: bool = False
        self.cmd_vel_other_publishers: list[str] = []
        self.nav2_ready: bool = False
        self.odom_conflict: bool = False
        self.odom_publishers: list[str] = []
        self.cmd_send_ms: float = 0.0

    async def set_camera_enabled(self, enabled: bool) -> None:
        return None

    @abstractmethod
    async def start(self) -> None:
        ...

    @abstractmethod
    async def stop(self) -> None:
        ...

    @abstractmethod
    async def send_cmd_vel(self, vx: float, vy: float, wz: float) -> None:
        ...

    async def send_stop_burst(self, count: int = 3, interval_sec: float = 0.05) -> None:
        for idx in range(count):
            await self.send_cmd_vel(0.0, 0.0, 0.0)
            if idx + 1 < count:
                await asyncio.sleep(interval_sec)

    async def send_nav2_goal(
        self, x: float, y: float, yaw_rad: float, frame_id: str = "map"
    ) -> None:
        return None

    async def cancel_nav2_goal(self) -> None:
        await self.send_stop_burst()

    def info(self) -> dict[str, Any]:
        return {
            "upstreamSource": self.config.upstreamSource,
            "upstreamConnected": self.connected,
            "lastError": self.last_error,
            "cmdVelConflict": self.cmd_vel_conflict,
            "cmdVelOtherPublishers": list(self.cmd_vel_other_publishers),
            "nav2Ready": self.nav2_ready,
            "odomConflict": self.odom_conflict,
            "odomPublishers": list(self.odom_publishers),
            "cmdSendMs": round(self.cmd_send_ms, 2),
        }


class MockCarAdapter(BaseAdapter):
    """内置麦轮小车物理运动学模拟器（20 Hz），无需真车即可联调全部前端功能。"""

    def __init__(self, store: TelemetryStore, config: ConnectionConfig, rate_hz: float = 20.0) -> None:
        super().__init__(store, config)
        self.rate_hz = rate_hz
        self._task: Optional[asyncio.Task[None]] = None
        self._running = False

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.target_vx = 0.0
        self.target_vy = 0.0
        self.target_wz = 0.0
        self.battery_v = 11.85
        self._bat_accum = 0.0
        self._obs_seq = 2
        self.obstacles: list[dict[str, Any]] = [
            {"id": "obs-1", "x": 1.4, "y": 0.0, "radius": 0.28},
            {"id": "obs-2", "x": 2.4, "y": 0.65, "radius": 0.26},
        ]

    def list_obstacles(self) -> list[dict[str, Any]]:
        return [dict(o) for o in self.obstacles]

    def add_obstacle(self, x: float, y: float, radius: float = 0.28) -> dict[str, Any]:
        self._obs_seq += 1
        obs = {
            "id": f"obs-{self._obs_seq}",
            "x": round(float(x), 3),
            "y": round(float(y), 3),
            "radius": round(float(radius), 3),
        }
        self.obstacles.append(obs)
        self._emit_lidar()
        return dict(obs)

    def clear_obstacles(self) -> None:
        self.obstacles.clear()
        self._emit_lidar()

    def _emit_lidar(self) -> None:
        step = (2.0 * math.pi) / MOCK_LIDAR_SECTORS
        sectors: list[Optional[float]] = [None] * MOCK_LIDAR_SECTORS
        min_range: Optional[float] = None
        for idx in range(MOCK_LIDAR_SECTORS):
            rel_ang = -math.pi + (idx + 0.5) * step
            world_ang = self.yaw + rel_ang
            dx = math.cos(world_ang)
            dy = math.sin(world_ang)
            best: Optional[float] = None
            for obs in self.obstacles:
                hit = _ray_circle_hit(
                    self.x, self.y, dx, dy, obs["x"], obs["y"], obs["radius"]
                )
                if hit is not None and hit <= MOCK_LIDAR_MAX_RANGE_M:
                    if best is None or hit < best:
                        best = hit
            if best is not None:
                noisy = max(0.06, best + random.gauss(0.0, 0.004))
                sectors[idx] = round(noisy, 3)
                if min_range is None or noisy < min_range:
                    min_range = noisy
        self.store.update_lidar(
            sectors=sectors,
            angle_min=-math.pi,
            angle_step=step,
            range_max=MOCK_LIDAR_MAX_RANGE_M,
            min_range=round(min_range, 3) if min_range is not None else None,
            topic_name="/scan (mock)",
            sender="mock-m3",
        )

    def step(self, dt: float) -> None:
        """执行单步麦轮运动学积分并写入 TelemetryStore（供循环与单元测试调用）。"""
        alpha = min(1.0, 0.45 * (dt / 0.05))
        self.vx += (self.target_vx - self.vx) * alpha
        self.vy += (self.target_vy - self.vy) * alpha
        self.wz += (self.target_wz - self.wz) * alpha

        if abs(self.vx) < 1e-4 and self.target_vx == 0.0:
            self.vx = 0.0
        if abs(self.vy) < 1e-4 and self.target_vy == 0.0:
            self.vy = 0.0
        if abs(self.wz) < 1e-4 and self.target_wz == 0.0:
            self.wz = 0.0

        self.yaw = wrap_angle(self.yaw + self.wz * dt)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        next_x = self.x + (self.vx * c - self.vy * s) * dt
        next_y = self.y + (self.vx * s + self.vy * c) * dt

        # 简单刚体碰撞约束，防止 Mock 小车穿透虚拟障碍物
        collided = False
        for obs in self.obstacles:
            if math.hypot(next_x - obs["x"], next_y - obs["y"]) < (obs["radius"] + MOCK_ROBOT_RADIUS_M):
                collided = True
                break
        if collided:
            self.vx = 0.0
            self.vy = 0.0
        else:
            self.x = next_x
            self.y = next_y

        self.store.update_odom(
            x=self.x,
            y=self.y,
            yaw=self.yaw,
            vx=self.vx,
            vy=self.vy,
            wz=self.wz,
            source="odom",
            topic_name="/odom (mock)",
            sender="mock-m3",
        )
        self._emit_lidar()
        self.store.update_imu(
            ax=round(random.gauss(0.0, 0.02), 4),
            ay=round(random.gauss(0.0, 0.02), 4),
            az=round(9.81 + random.gauss(0.0, 0.02), 4),
            gx=round(random.gauss(0.0, 0.005), 4),
            gy=round(random.gauss(0.0, 0.005), 4),
            gz=round(self.wz + random.gauss(0.0, 0.005), 4),
            sender="mock-m3",
        )
        self.store.update_cmd_echo(self.target_vx, self.target_vy, self.target_wz)

        self._bat_accum += dt
        if self._bat_accum >= 0.5 or self.store.battery["voltage"] is None:
            self._bat_accum = 0.0
            load_drop = 0.0005 * (abs(self.vx) + abs(self.vy) + 0.3 * abs(self.wz))
            self.battery_v = max(10.0, self.battery_v - 0.0001 - load_drop)
            self.store.update_battery(round(self.battery_v, 3), sender="mock-m3")

    async def start(self) -> None:
        self._running = True
        self.connected = True
        self.last_error = None
        self.store.set_topic_availability("camera", False, error="Mock 模式无实体相机")
        self.step(0.05)
        self._task = asyncio.create_task(self._loop())

    async def _loop(self) -> None:
        dt = 1.0 / self.rate_hz
        while self._running:
            await asyncio.sleep(dt)
            self.step(dt)

    async def stop(self) -> None:
        self._running = False
        self.connected = False
        if self._task:
            self._task.cancel()
            try:
                await self._task
            except asyncio.CancelledError:
                pass
            self._task = None

    async def send_cmd_vel(self, vx: float, vy: float, wz: float) -> None:
        self.target_vx = float(vx)
        self.target_vy = float(vy)
        self.target_wz = float(wz)
        self.store.update_cmd_echo(self.target_vx, self.target_vy, self.target_wz)

    async def send_nav2_goal(
        self, x: float, y: float, yaw_rad: float, frame_id: str = "map"
    ) -> None:
        # Mock 模式模拟 Nav2 生成一条平滑预览路径（直线插值并在遇到路障时自动绕偏）
        pts: list[list[float]] = []
        steps = 24
        for i in range(steps + 1):
            t = i / steps
            px = self.x + (x - self.x) * t
            py = self.y + (y - self.y) * t
            for obs in self.obstacles:
                dx = px - obs["x"]
                dy = py - obs["y"]
                d = math.hypot(dx, dy)
                min_r = obs["radius"] + 0.45
                if d < min_r:
                    nx, ny = (0.0, 1.0) if d < 1e-3 else (dx / d, dy / d)
                    px = obs["x"] + nx * min_r
                    py = obs["y"] + ny * min_r
            pts.append([round(px, 3), round(py, 3)])
        self.store.update_plan(pts, topic_name="/plan (mock-nav2)", sender="mock-m3")

    async def cancel_nav2_goal(self) -> None:
        self.store.clear_plan()
        await self.send_stop_burst()


class _UdpProtocol(asyncio.DatagramProtocol):
    def __init__(self, adapter: "UdpBridgeAdapter") -> None:
        self.adapter = adapter

    def datagram_received(self, data: bytes, addr: tuple[str, int]) -> None:
        self.adapter.handle_datagram(data, addr)


class UdpBridgeAdapter(BaseAdapter):
    """UDP 双向桥接：接收 car_bridge.py 的 UDP JSON 遥测，并向车端下发 cmd_vel。"""

    def __init__(self, store: TelemetryStore, config: ConnectionConfig) -> None:
        super().__init__(store, config)
        self._transport: Optional[asyncio.DatagramTransport] = None
        self._send_sock: Optional[socket.socket] = None
        self._last_sender_ip: Optional[str] = None
        self._last_cmd_port: int = config.carCmdPort

    def handle_datagram(self, data: bytes, addr: tuple[str, int]) -> None:
        try:
            pkt = json.loads(data.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            return
        if not isinstance(pkt, dict) or pkt.get("type") != "car_state":
            return

        sender_ip = addr[0]
        self._last_sender_ip = sender_ip
        if isinstance(pkt.get("cmd_port"), int) and 1 <= pkt["cmd_port"] <= 65535:
            self._last_cmd_port = pkt["cmd_port"]

        pose = pkt.get("pose")
        if isinstance(pose, dict) and "x" in pose and "y" in pose:
            source = str(pkt.get("source") or "odom_raw")
            topic_name = "/odom" if source == "odom" else "/odom_raw"
            self.store.update_odom(
                x=float(pose.get("x", 0.0)),
                y=float(pose.get("y", 0.0)),
                yaw=float(pose.get("yaw", 0.0)),
                vx=float(pose.get("vx", 0.0)),
                vy=float(pose.get("vy", 0.0)),
                wz=float(pose.get("wz", 0.0)),
                source=source,
                topic_name=topic_name,
                sender=sender_ip,
            )

        imu = pkt.get("imu")
        if isinstance(imu, dict) and "ax" in imu:
            self.store.update_imu(
                ax=float(imu.get("ax", 0.0)),
                ay=float(imu.get("ay", 0.0)),
                az=float(imu.get("az", 0.0)),
                gx=float(imu.get("gx", 0.0)),
                gy=float(imu.get("gy", 0.0)),
                gz=float(imu.get("gz", 0.0)),
                sender=sender_ip,
            )

        bat = pkt.get("battery")
        if isinstance(bat, (int, float)):
            self.store.update_battery(float(bat), sender=sender_ip)

        cmd = pkt.get("cmd")
        if isinstance(cmd, dict):
            self.store.update_cmd_echo(
                float(cmd.get("vx", 0.0)),
                float(cmd.get("vy", 0.0)),
                float(cmd.get("wz", 0.0)),
            )

        lidar = pkt.get("lidar")
        if isinstance(lidar, dict) and isinstance(lidar.get("sectors"), list):
            self.store.update_lidar(
                sectors=lidar["sectors"],
                angle_min=float(lidar.get("angle_min", -math.pi)),
                angle_step=float(lidar.get("angle_step", (2.0 * math.pi) / max(1, len(lidar["sectors"])))),
                range_max=float(lidar.get("range_max", 12.0)),
                min_range=lidar.get("min_range"),
                topic_name="/scan",
                sender=sender_ip,
            )

        plan = pkt.get("plan")
        if isinstance(plan, list):
            self.store.update_plan(plan, topic_name="/plan", sender=sender_ip)

        if "nav2_ready" in pkt:
            self.nav2_ready = bool(pkt["nav2_ready"])

        nav2_action = pkt.get("nav2_action")
        if isinstance(nav2_action, dict):
            status = nav2_action.get("status")
            if isinstance(status, int) and not isinstance(status, bool):
                goal_id = nav2_action.get("goal_id")
                self.store.update_nav2_action(str(goal_id or ""), status)

    async def start(self) -> None:
        loop = asyncio.get_running_loop()
        self.store.set_topic_availability("camera", False, error="UDP 桥接模式不转发相机图像")
        try:
            transport, _ = await loop.create_datagram_endpoint(
                lambda: _UdpProtocol(self),
                local_addr=("0.0.0.0", self.config.udpPort),
            )
            self._transport = transport
            self._send_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.connected = True
            self.last_error = None
            log.info("UDP bridge listening on 0.0.0.0:%d", self.config.udpPort)
        except OSError as exc:
            self.connected = False
            self.last_error = f"无法监听 UDP 端口 {self.config.udpPort}: {exc}"
            log.warning(self.last_error)

    async def stop(self) -> None:
        self.connected = False
        if self._transport is not None:
            self._transport.close()
            self._transport = None
        if self._send_sock is not None:
            self._send_sock.close()
            self._send_sock = None

    async def send_cmd_vel(self, vx: float, vy: float, wz: float) -> None:
        if self._send_sock is None:
            return
        target_ip = self._last_sender_ip or self.config.carHost
        if not target_ip:
            return
        payload = json.dumps(
            {"type": "cmd_vel", "vx": float(vx), "vy": float(vy), "wz": float(wz), "t": time.time()}
        ).encode("utf-8")
        try:
            self._send_sock.sendto(payload, (target_ip, self._last_cmd_port))
        except OSError as exc:
            self.last_error = f"UDP 下发失败: {exc}"

    async def send_nav2_goal(
        self, x: float, y: float, yaw_rad: float, frame_id: str = "map"
    ) -> None:
        if self._send_sock is None:
            return
        target_ip = self._last_sender_ip or self.config.carHost
        if not target_ip:
            return
        payload = json.dumps(
            {
                "type": "nav2_goal",
                "x": float(x),
                "y": float(y),
                "yaw": float(yaw_rad),
                "frame_id": frame_id,
                "t": time.time(),
            }
        ).encode("utf-8")
        try:
            self._send_sock.sendto(payload, (target_ip, self._last_cmd_port))
        except OSError as exc:
            self.last_error = f"UDP 下发 Nav2 目标失败: {exc}"

    async def cancel_nav2_goal(self) -> None:
        self.store.clear_plan()
        if self._send_sock is not None:
            target_ip = self._last_sender_ip or self.config.carHost
            if target_ip:
                payload = json.dumps({"type": "nav2_cancel", "t": time.time()}).encode("utf-8")
                try:
                    self._send_sock.sendto(payload, (target_ip, self._last_cmd_port))
                except OSError as exc:
                    self.last_error = f"UDP 取消 Nav2 目标失败: {exc}"
        await self.send_stop_burst()


EKF_ODOM_HOLD_SEC = 5.0


class RosbridgeUpstreamAdapter(BaseAdapter):
    """上游代理连接到车端标准 rosbridge_server WebSocket（零车端脚本改动）。"""

    def __init__(self, store: TelemetryStore, config: ConnectionConfig) -> None:
        super().__init__(store, config)
        self._running = False
        self._task: Optional[asyncio.Task[None]] = None
        self._ws: Any = None
        self._send_lock = asyncio.Lock()
        self._advertised_cmd = False
        self._advertised_goal = False
        self._last_cmd_sent_at: float = 0.0
        self._last_ekf_odom = 0.0
        self._camera_topic = "/camera/rgb/image_raw/compressed"
        self._camera_msg_type = "sensor_msgs/msg/CompressedImage"
        self._camera_enabled = False
        self._camera_subscribed = False
        self._probe_task: Optional[asyncio.Task[None]] = None

    @property
    def url(self) -> str:
        return f"ws://{self.config.carHost}:{self.config.rosbridgePort}"

    async def start(self) -> None:
        self._running = True
        self._task = asyncio.create_task(self._run_loop())

    async def stop(self) -> None:
        self._running = False
        self.connected = False
        if self._probe_task is not None:
            self._probe_task.cancel()
            try:
                await self._probe_task
            except asyncio.CancelledError:
                pass
            self._probe_task = None
        if self._ws is not None:
            try:
                await self._ws.close()
            except Exception:
                pass
            self._ws = None
        if self._task is not None:
            self._task.cancel()
            try:
                await self._task
            except asyncio.CancelledError:
                pass
            self._task = None

    async def set_camera_enabled(self, enabled: bool) -> None:
        self._camera_enabled = bool(enabled)
        if not self.connected or self._ws is None:
            return
        if self._camera_enabled:
            # 每次打开相机时若尚未发现可用话题，自动重查一次车端话题列表
            cam_topic_state = self.store.topics.get("camera")
            if cam_topic_state is None or cam_topic_state.available is not True:
                await self._send_json(
                    {
                        "op": "call_service",
                        "id": "discover_topics",
                        "service": "/rosapi/topics",
                        "args": {},
                    }
                )
            if not self._camera_subscribed:
                throttle = 250 if self._camera_msg_type == "sensor_msgs/msg/Image" else 150
                await self._send_json(
                    {
                        "op": "subscribe",
                        "topic": self._camera_topic,
                        "type": self._camera_msg_type,
                        "throttle_rate": throttle,
                        "queue_length": 1,
                    }
                )
                self._camera_subscribed = True
        elif not self._camera_enabled and self._camera_subscribed:
            await self._send_json({"op": "unsubscribe", "topic": self._camera_topic})
            self._camera_subscribed = False

    async def _send_json(self, obj: dict[str, Any]) -> None:
        if self._ws is None:
            return
        async with self._send_lock:
            if self._ws is None:
                return
            await asyncio.wait_for(self._ws.send(json.dumps(obj)), timeout=0.2)

    async def _subscribe_all(self) -> None:
        # 仅订阅核心轻量话题，避免未展示的相机视频流与高频 IMU 挤占 /cmd_vel 通道
        pose_mode = self.config.poseSource
        subs: list[tuple[str, str, int, int]] = [
            ("/battery", "std_msgs/msg/Float32", 1000, 1),
            ("/scan", "sensor_msgs/msg/LaserScan", 150, 1),
            ("/plan", "nav_msgs/msg/Path", 300, 1),
            ("/navigate_to_pose/_action/status", "action_msgs/msg/GoalStatusArray", 250, 1),
        ]
        if pose_mode == "odom":
            subs.append(("/odom", "nav_msgs/msg/Odometry", 66, 1))
        elif pose_mode == "odom_raw":
            subs.append(("/odom_raw", "nav_msgs/msg/Odometry", 66, 1))
        else:
            subs.append(("/odom", "nav_msgs/msg/Odometry", 66, 1))
            subs.append(("/odom_raw", "nav_msgs/msg/Odometry", 250, 1))
        for topic, msg_type, throttle_rate, queue_length in subs:
            await self._send_json(
                {
                    "op": "subscribe",
                    "topic": topic,
                    "type": msg_type,
                    "throttle_rate": throttle_rate,
                    "queue_length": queue_length,
                }
            )
        self._camera_subscribed = False
        if self._camera_enabled:
            await self.set_camera_enabled(True)
        await self._send_json(
            {
                "op": "call_service",
                "id": "discover_topics",
                "service": "/rosapi/topics",
                "args": {},
            }
        )
        await self._send_json(
            {
                "op": "call_service",
                "id": "check_cmd_vel_pubs",
                "service": "/rosapi/publishers",
                "args": {"topic": "/cmd_vel"},
            }
        )
        odom_probe_topic = "/odom_raw" if pose_mode == "odom_raw" else "/odom"
        await self._send_json(
            {
                "op": "call_service",
                "id": "check_odom_pubs",
                "service": "/rosapi/publishers",
                "args": {"topic": odom_probe_topic},
            }
        )

    async def _periodic_conflict_probe(self) -> None:
        """每 5 秒复检一次 /cmd_vel 与 /odom 发布者，及时发现串台冲突及车端 Nav2 就绪状态。"""
        while self._running and self.connected:
            await asyncio.sleep(5.0)
            if not self._running or not self.connected:
                break
            try:
                await self._send_json(
                    {
                        "op": "call_service",
                        "id": "check_cmd_vel_pubs",
                        "service": "/rosapi/publishers",
                        "args": {"topic": "/cmd_vel"},
                    }
                )
                odom_probe_topic = (
                    "/odom_raw" if self.config.poseSource == "odom_raw" else "/odom"
                )
                await self._send_json(
                    {
                        "op": "call_service",
                        "id": "check_odom_pubs",
                        "service": "/rosapi/publishers",
                        "args": {"topic": odom_probe_topic},
                    }
                )
            except Exception:
                break

    def _handle_publish(self, topic: str, msg: dict[str, Any]) -> None:
        sender = self.config.carHost
        if topic == "/battery":
            val = msg.get("data")
            if isinstance(val, (int, float)):
                self.store.update_battery(float(val), sender=sender)
        elif topic in ("/odom", "/odom_raw"):
            pose_mode = self.config.poseSource
            if pose_mode == "odom" and topic != "/odom":
                return
            if pose_mode == "odom_raw" and topic != "/odom_raw":
                return
            now = time.monotonic()
            if topic == "/odom":
                self._last_ekf_odom = now
            elif self._last_ekf_odom > 0.0 and (now - self._last_ekf_odom) < EKF_ODOM_HOLD_SEC:
                return  # /odom 活跃保持窗口（5s）内忽略 /odom_raw，防止抖动回退造成位姿阶跃
            pose = (msg.get("pose") or {}).get("pose") or {}
            pos = pose.get("position") or {}
            ori = pose.get("orientation") or {}
            twist = (msg.get("twist") or {}).get("twist") or {}
            lin = twist.get("linear") or {}
            ang = twist.get("angular") or {}
            yaw = yaw_from_quaternion(
                float(ori.get("x", 0.0)),
                float(ori.get("y", 0.0)),
                float(ori.get("z", 0.0)),
                float(ori.get("w", 1.0)),
            )
            self.store.update_odom(
                x=float(pos.get("x", 0.0)),
                y=float(pos.get("y", 0.0)),
                yaw=yaw,
                vx=float(lin.get("x", 0.0)),
                vy=float(lin.get("y", 0.0)),
                wz=float(ang.get("z", 0.0)),
                source="odom" if topic == "/odom" else "odom_raw",
                topic_name=topic,
                sender=sender,
            )
        elif topic == "/imu/data_raw":
            acc = msg.get("linear_acceleration") or {}
            gyr = msg.get("angular_velocity") or {}
            self.store.update_imu(
                ax=float(acc.get("x", 0.0)),
                ay=float(acc.get("y", 0.0)),
                az=float(acc.get("z", 0.0)),
                gx=float(gyr.get("x", 0.0)),
                gy=float(gyr.get("y", 0.0)),
                gz=float(gyr.get("z", 0.0)),
                sender=sender,
            )
        elif topic == "/scan":
            ranges = msg.get("ranges")
            if isinstance(ranges, list) and ranges:
                sectors, min_range, r_max = downsample_laser_ranges(
                    ranges=ranges,
                    angle_min=float(msg.get("angle_min", -math.pi)),
                    angle_increment=float(msg.get("angle_increment", (2.0 * math.pi) / max(1, len(ranges)))),
                    range_min=float(msg.get("range_min", 0.05)),
                    range_max=float(msg.get("range_max", 12.0)),
                )
                self.store.update_lidar(
                    sectors=sectors,
                    angle_min=-math.pi,
                    angle_step=(2.0 * math.pi) / len(sectors),
                    range_max=r_max,
                    min_range=min_range,
                    topic_name="/scan",
                    sender=sender,
                )
        elif topic == "/plan":
            poses = msg.get("poses")
            if isinstance(poses, list):
                n = len(poses)
                if n <= 60:
                    indices = range(n)
                else:
                    step = (n - 1) / 59.0
                    indices = [int(round(i * step)) for i in range(60)]
                pts = []
                for idx in indices:
                    pos = ((poses[idx] or {}).get("pose") or {}).get("position") or {}
                    if "x" in pos and "y" in pos:
                        pts.append([float(pos["x"]), float(pos["y"])])
                self.store.update_plan(pts, topic_name="/plan", sender=sender)
        elif topic == "/navigate_to_pose/_action/status":
            status_list = msg.get("status_list")
            if isinstance(status_list, list) and status_list:
                latest = status_list[-1] or {}
                uuid_raw = ((latest.get("goal_info") or {}).get("goal_id") or {}).get("uuid")
                if isinstance(uuid_raw, (list, tuple)):
                    goal_id = ",".join(str(x) for x in uuid_raw)
                elif isinstance(uuid_raw, (bytes, bytearray)):
                    goal_id = uuid_raw.hex()
                else:
                    goal_id = str(uuid_raw or "")
                status_code = latest.get("status")
                if isinstance(status_code, int) and not isinstance(status_code, bool):
                    self.store.update_nav2_action(goal_id, status_code)
        elif topic == self._camera_topic:
            if self._camera_msg_type == "sensor_msgs/msg/Image":
                jpeg_b64 = _encode_raw_ros_image_to_jpeg_b64(msg)
                if jpeg_b64:
                    self.store.update_camera(
                        data_b64=jpeg_b64,
                        fmt="jpeg",
                        topic_name=topic,
                        sender=sender,
                    )
            else:
                data = msg.get("data")
                if isinstance(data, str) and data:
                    self.store.update_camera(
                        data_b64=data,
                        fmt=str(msg.get("format") or "jpeg"),
                        topic_name=topic,
                        sender=sender,
                    )

    async def _handle_service_response(self, pkt: dict[str, Any]) -> None:
        if not pkt.get("result"):
            return
        req_id = pkt.get("id")
        if req_id == "check_cmd_vel_pubs":
            values = pkt.get("values") or {}
            pubs = [str(p) for p in (values.get("publishers") or [])]
            self.nav2_ready = any(
                any(hint in p.lower() for hint in NAV2_PUBLISHER_HINTS) for p in pubs
            )
            unexpected = [
                p for p in pubs if not any(b in p.lower() for b in BENIGN_CMD_VEL_PUBLISHERS)
            ]
            self.cmd_vel_other_publishers = unexpected
            self.cmd_vel_conflict = len(unexpected) > 0
            return
        if req_id == "check_odom_pubs":
            values = pkt.get("values") or {}
            pubs = [str(p) for p in (values.get("publishers") or [])]
            self.odom_publishers = pubs
            self.odom_conflict = len(pubs) > 1
            return
        if req_id != "discover_topics":
            return
        values = pkt.get("values") or {}
        topics = values.get("topics") or []
        types = values.get("types") or []
        topic_set = set(topics)

        self.store.set_topic_availability(
            "battery", "/battery" in topic_set, error=None if "/battery" in topic_set else "车端无此话题"
        )
        has_odom = "/odom" in topic_set or "/odom_raw" in topic_set
        self.store.set_topic_availability(
            "odom", has_odom, error=None if has_odom else "车端无此话题"
        )
        self.store.set_topic_availability(
            "imu", "/imu/data_raw" in topic_set, error=None if "/imu/data_raw" in topic_set else "车端无此话题"
        )

        picked_cam: Optional[tuple[str, str]] = _pick_best_camera_topic(topics, types)
        if picked_cam is not None:
            picked_topic, picked_type = picked_cam
            changed = picked_topic != self._camera_topic or picked_type != self._camera_msg_type
            if changed:
                if self._camera_subscribed:
                    await self._send_json({"op": "unsubscribe", "topic": self._camera_topic})
                    self._camera_subscribed = False
                self._camera_topic = picked_topic
                self._camera_msg_type = picked_type
                if self._camera_enabled:
                    await self.set_camera_enabled(True)
            self.store.set_topic_availability("camera", True, name=picked_topic, error=None)
        else:
            self.store.set_topic_availability("camera", False, error="车端未发现彩色图像话题")

    async def _run_loop(self) -> None:
        attempt = 0
        while self._running:
            try:
                async with websockets.connect(
                    self.url,
                    open_timeout=4.0,
                    ping_interval=10.0,
                    compression=None,
                    max_size=16 * 1024 * 1024,
                ) as ws:
                    # 禁用 Nagle 算法，让小包 /cmd_vel 立刻发出而非等待 TCP 合并
                    raw_sock = getattr(ws.transport, "get_extra_info", lambda _k: None)("socket")
                    if raw_sock is not None:
                        try:
                            raw_sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                        except OSError:
                            pass
                    self._ws = ws
                    self._advertised_cmd = False
                    self._advertised_goal = False
                    self.connected = True
                    self.last_error = None
                    attempt = 0
                    log.info("Connected to rosbridge %s (TCP_NODELAY, no-compression)", self.url)
                    await self._subscribe_all()
                    if self._probe_task is not None:
                        self._probe_task.cancel()
                    self._probe_task = asyncio.create_task(self._periodic_conflict_probe())
                    async for raw in ws:
                        try:
                            pkt = json.loads(raw)
                        except json.JSONDecodeError:
                            continue
                        op = pkt.get("op")
                        if op == "publish":
                            self._handle_publish(str(pkt.get("topic", "")), pkt.get("msg") or {})
                        elif op == "service_response":
                            await self._handle_service_response(pkt)
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                self.connected = False
                self._ws = None
                self._advertised_cmd = False
                self._advertised_goal = False
                self._camera_subscribed = False
                if self._probe_task is not None:
                    self._probe_task.cancel()
                    self._probe_task = None
                self.last_error = f"无法连接 {self.url}: {exc}"
                attempt += 1
                delay = min(1.0 * (2 ** (attempt - 1)), 15.0)
                await asyncio.sleep(delay)

    async def send_cmd_vel(self, vx: float, vy: float, wz: float) -> None:
        if self._ws is None or not self.connected:
            return
        is_zero = vx == 0.0 and vy == 0.0 and wz == 0.0
        now = time.monotonic()
        if not is_zero and (now - self._last_cmd_sent_at) < 0.04:
            return
        t0 = now
        try:
            if not self._advertised_cmd:
                await self._send_json(
                    {
                        "op": "advertise",
                        "topic": "/cmd_vel",
                        "type": "geometry_msgs/msg/Twist",
                    }
                )
                self._advertised_cmd = True
            await self._send_json(
                {
                    "op": "publish",
                    "topic": "/cmd_vel",
                    "msg": {
                        "linear": {"x": float(vx), "y": float(vy), "z": 0.0},
                        "angular": {"x": 0.0, "y": 0.0, "z": float(wz)},
                    },
                }
            )
            self._last_cmd_sent_at = time.monotonic()
            self.cmd_send_ms = (self._last_cmd_sent_at - t0) * 1000.0
            self.store.update_cmd_echo(float(vx), float(vy), float(wz))
        except Exception as exc:
            self.last_error = f"下发 /cmd_vel 异常: {exc}"

    async def send_nav2_goal(
        self, x: float, y: float, yaw_rad: float, frame_id: str = "map"
    ) -> None:
        if not self.connected or self._ws is None:
            return
        try:
            if not self._advertised_goal:
                await self._send_json(
                    {
                        "op": "advertise",
                        "topic": "/goal_pose",
                        "type": "geometry_msgs/msg/PoseStamped",
                    }
                )
                self._advertised_goal = True
            half = float(yaw_rad) * 0.5
            await self._send_json(
                {
                    "op": "publish",
                    "topic": "/goal_pose",
                    "msg": {
                        "header": {
                            # 使用 0 时间戳让车端 Nav2 自动取最新 TF，避免电脑与小车时钟差导致丢包
                            "stamp": {"sec": 0, "nanosec": 0},
                            "frame_id": frame_id or "map",
                        },
                        "pose": {
                            "position": {"x": float(x), "y": float(y), "z": 0.0},
                            "orientation": {
                                "x": 0.0,
                                "y": 0.0,
                                "z": math.sin(half),
                                "w": math.cos(half),
                            },
                        },
                    },
                }
            )
        except Exception as exc:
            self.last_error = f"下发 /goal_pose 异常: {exc}"

    async def cancel_nav2_goal(self) -> None:
        self.store.clear_plan()
        if self.connected and self._ws is not None:
            try:
                await self._send_json(
                    {
                        "op": "call_service",
                        "id": f"cancel_nav2_{int(time.time() * 1000)}",
                        "service": "/navigate_to_pose/_action/cancel_goal",
                        "args": {},
                    }
                )
            except Exception as exc:
                self.last_error = f"取消 Nav2 任务异常: {exc}"
        await self.send_stop_burst()


class UpstreamManager:
    """管理当前激活的上游适配器，支持热切换数据源。"""

    def __init__(self, store: TelemetryStore, initial_config: ConnectionConfig) -> None:
        self.store = store
        self.config = initial_config
        self.adapter: BaseAdapter = self._build(initial_config)

    def _build(self, config: ConnectionConfig) -> BaseAdapter:
        if config.upstreamSource == "udp_bridge":
            return UdpBridgeAdapter(self.store, config)
        if config.upstreamSource == "rosbridge":
            return RosbridgeUpstreamAdapter(self.store, config)
        return MockCarAdapter(self.store, config)

    async def start(self) -> None:
        await self.adapter.start()

    async def stop(self) -> None:
        await self.adapter.stop()

    async def switch(self, new_config: ConnectionConfig) -> None:
        await self.adapter.stop()
        self.config = new_config
        self.store.reset_for_source_change()
        self.adapter = self._build(new_config)
        await self.adapter.start()

    async def send_cmd_vel(self, vx: float, vy: float, wz: float) -> None:
        await self.adapter.send_cmd_vel(vx, vy, wz)

    async def send_stop_burst(self) -> None:
        await self.adapter.send_stop_burst()

    def info(self) -> dict[str, Any]:
        return {
            **self.adapter.info(),
            "config": self.config.model_dump(),
        }
