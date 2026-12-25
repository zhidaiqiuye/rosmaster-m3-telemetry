"""上游车端通信适配器：Mock 模拟小车 / UDP 双向桥接 / rosbridge 代理。"""
from __future__ import annotations

import asyncio
import json
import logging
import math
import random
import socket
import time
from abc import ABC, abstractmethod
from typing import Any, Optional

import websockets

from .laser import Laser
from .camera import CameraFeed
from .models import ConnectionConfig
from .state import TelemetryStore, wrap_angle, yaw_from_quaternion

log = logging.getLogger("m3-server.adapters")


class BaseAdapter(ABC):
    def __init__(self, store: TelemetryStore, config: ConnectionConfig) -> None:
        self.store = store
        self.laser = Laser()
        self._waiting_tf = False
        self.config = config
        self.connected: bool = False
        self.last_error: Optional[str] = None
        self.cmd_vel_conflict: bool = False
        self.cmd_vel_other_publishers: list[str] = []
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

    def info(self) -> dict[str, Any]:
        return {
            "upstreamSource": self.config.upstreamSource,
            "upstreamConnected": self.connected,
            "lastError": self.last_error,
            "cmdVelConflict": self.cmd_vel_conflict,
            "cmdVelOtherPublishers": list(self.cmd_vel_other_publishers),
            "cmdSendMs": round(self.cmd_send_ms, 2),
        }


class MockCarAdapter(BaseAdapter):
    """内置麦轮小车物理运动学模拟器（20 Hz），无需真车即可联调全部前端功能。"""

    def __init__(self, store: TelemetryStore, config: ConnectionConfig, rate_hz: float = 20.0) -> None:
        super().__init__(store, config)
        self.rate_hz = rate_hz
        self.demo_fault = None
        self.mock_obstacles = [(1.2, i * .035) for i in range(-6, 7)]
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

        if self.demo_fault == "blocked":
            self.vx = self.vy = self.wz = 0.0
        self.yaw = wrap_angle(self.yaw + self.wz * dt)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (self.vx * c - self.vy * s) * dt
        self.y += (self.vx * s + self.vy * c) * dt

        if self.demo_fault == "stale":
            return
        self.store.update_odom(
            x=self.x + (0.5 if self.demo_fault == "jump" else 0.0),
            y=self.y,
            yaw=self.yaw,
            vx=self.vx,
            vy=self.vy,
            wz=self.wz,
            source="odom",
            topic_name="/odom (mock)",
            sender="mock-m3",
        )
        self.laser.frame = "mock"
        self.laser.update([((x-self.x)*c+(y-self.y)*s, (y-self.y)*c-(x-self.x)*s)
                           for x,y in self.mock_obstacles], time.monotonic())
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

    def handle_datagram(self, data: bytes, addr: tuple[str, int]) -> None:
        received = time.time()
        try:
            pkt = json.loads(data.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            return
        if not isinstance(pkt, dict) or pkt.get("type") != "car_state":
            return

        if not self.store.upload.record(pkt.get("t"), received, pkt.get("seq")):
            return
        sender_ip = addr[0]

        pose = pkt.get("pose")
        if isinstance(pose, dict) and pkt.get("pose_age", 0) < 0.35 and "x" in pose and "y" in pose:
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
        # Docker Desktop may rewrite the source to its gateway. Use the configured endpoint.
        target_ip = self.config.carHost
        if not target_ip:
            return
        payload = json.dumps(
            {"type": "cmd_vel", "vx": float(vx), "vy": float(vy), "wz": float(wz), "t": time.time()}
        ).encode("utf-8")
        try:
            self._send_sock.sendto(payload, (target_ip, self.config.carCmdPort))
        except OSError as exc:
            self.last_error = f"UDP 下发失败: {exc}"


class RosbridgeUpstreamAdapter(BaseAdapter):
    """上游代理连接到车端标准 rosbridge_server WebSocket（零车端脚本改动）。"""

    def __init__(self, store: TelemetryStore, config: ConnectionConfig) -> None:
        super().__init__(store, config)
        self._running = False
        self._task: Optional[asyncio.Task[None]] = None
        self._ws: Any = None
        self._send_lock = asyncio.Lock()
        self._advertised_cmd = False
        self._odom_topic = None if config.odomSource == "auto" else f"/{config.odomSource}"
        self.feed = CameraFeed(f'http://{config.carHost}:8081/stream.mjpg', store)
        self.robot_id = None
        self.remote = {}
        self.remote_at = 0.
        self.sequence = 0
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
        await self.feed.stop()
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

    async def set_camera_enabled(self, enabled: bool, viewer="legacy") -> None:
        await self.feed.toggle(enabled, viewer)

    async def _send_json(self, obj: dict[str, Any]) -> None:
        if self._ws is None:
            return
        async with self._send_lock:
            if self._ws is None:
                return
            await asyncio.wait_for(self._ws.send(json.dumps(obj)), timeout=0.2)

    async def _subscribe_all(self) -> None:
        # 仅订阅核心轻量话题，避免未展示的相机视频流与高频 IMU 挤占 /cmd_vel 通道
        subs = [
            ("/scan", "sensor_msgs/msg/LaserScan", 90, 1),
            ("/battery", "std_msgs/msg/Float32", 1000, 1),
        ]
        for topic in ([self._odom_topic] if self._odom_topic else ["/odom", "/odom_raw"]):
            subs.append((topic, "nav_msgs/msg/Odometry", 50, 1))
        if self.robot_id:
            subs.append(('/m3_nav/status', 'std_msgs/msg/String', 0, 1))
            await self._send_json(dict(op='advertise', topic='/m3_nav/command', type='std_msgs/msg/String'))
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

    async def _request_static_tf(self):
        # A subscription created before robot_state_publisher can miss latched
        # static transforms. Wait for the first non-base scan before requesting.
        self._waiting_tf = True
        await self._send_json(dict(op="subscribe", topic="/tf_static",
                                   type="tf2_msgs/msg/TFMessage", queue_length=1))

    async def _periodic_conflict_probe(self) -> None:
        """每 5 秒复检一次 /cmd_vel 发布者，及时发现新加入车辆引起的 ROS_DOMAIN_ID 串台。"""
        while self._running and self.connected:
            await asyncio.sleep(5.0)
            if not self._running or not self.connected:
                break
            try:
                if self._waiting_tf and self.laser.needs_tf:
                    await self._send_json(dict(op="unsubscribe", topic="/tf_static"))
                    await asyncio.sleep(.25)
                    await self._request_static_tf()
                await self._send_json(
                    {
                        "op": "call_service",
                        "id": "check_cmd_vel_pubs",
                        "service": "/rosapi/publishers",
                        "args": {"topic": "/cmd_vel"},
                    }
                )
            except Exception:
                break

    def _handle_publish(self, topic: str, msg: dict[str, Any], received=None) -> None:
        sender = self.config.carHost
        if topic == '/m3_nav/status' and self.robot_id:
            try:
                data = json.loads(msg['data'])
                if (data['robot'] != self.robot_id or not isinstance(data['epoch'], str)
                        or not math.isfinite(data['issued']) or not isinstance(data.get('nav'), (dict, type(None)))):
                    return
                if (data['epoch'] == self.remote.get('epoch')
                        and data['issued'] <= self.remote['issued']):
                    return  # Duplicates cannot renew the status watchdog.
                self.remote, self.remote_at = data, time.monotonic()
                self.store.version += 1
            except (KeyError, TypeError, ValueError):
                return
        elif topic == "/tf_static":
            self.laser.static_tf(msg)
        elif topic == "/scan":
            self.laser.ingest(msg, time.monotonic())
            self.store.version += 1
        elif topic == "/battery":
            val = msg.get("data")
            if isinstance(val, (int, float)):
                self.store.update_battery(float(val), sender=sender)
        elif topic in ("/odom", "/odom_raw"):
            # Keep a single coordinate frame across stalls and reconnects.
            if self._odom_topic and topic != self._odom_topic:
                return
            header = msg.get("header") or {}
            stamp = header.get("stamp") or {}
            seconds = stamp.get("sec", stamp.get("secs", 0))
            nanos = stamp.get("nanosec", stamp.get("nsecs", 0))
            sent = seconds + nanos / 1e9 if seconds else None
            if not self.store.upload.record(sent, received or time.time(), header.get("seq"), topic):
                return
            pose = (msg.get("pose") or {}).get("pose") or {}
            pos = pose.get("position") or {}
            if "x" not in pos or "y" not in pos:
                return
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
                stamp=sent,
                topic_name=topic,
                sender=sender,
            )
            if self.store.odom["source"] == topic[1:]:
                self._odom_topic = topic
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

    async def _handle_service_response(self, pkt: dict[str, Any]) -> None:
        if not pkt.get("result"):
            return
        req_id = pkt.get("id")
        if req_id == "check_cmd_vel_pubs":
            values = pkt.get("values") or {}
            pubs = values.get("publishers") or []
            others = ([str(p) for p in pubs if str(p).strip('/') != 'm3_onboard'] if self.robot_id
                      else [str(p) for p in pubs if 'rosbridge' not in str(p).lower()])
            self.cmd_vel_other_publishers = others
            self.cmd_vel_conflict = len(others) > 0
            return
        if req_id != "discover_topics":
            return
        values = pkt.get("values") or {}
        topics = values.get("topics") or []
        topic_set = set(topics)

        self.store.set_topic_availability(
            "battery", "/battery" in topic_set, error=None if "/battery" in topic_set else "车端无此话题"
        )
        has_odom = (self._odom_topic in topic_set if self._odom_topic
                    else bool(topic_set & {"/odom", "/odom_raw"}))
        self.store.set_topic_availability(
            "odom", has_odom, error=None if has_odom else "车端无此话题"
        )
        self.store.set_topic_availability(
            "imu", "/imu/data_raw" in topic_set, error=None if "/imu/data_raw" in topic_set else "车端无此话题"
        )

    async def _run_loop(self) -> None:
        attempt = 0
        while self._running:
            try:
                async with websockets.connect(
                    self.url,
                    open_timeout=4.0,
                    ping_interval=10.0,
                    compression=None,
                ) as ws:
                    # 禁用 Nagle 算法，让小包 /cmd_vel 立刻发出而非等待 TCP 合并
                    raw_sock = getattr(ws.transport, "get_extra_info", lambda _k: None)("socket")
                    if raw_sock is not None:
                        try:
                            raw_sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                        except OSError:
                            pass
                    self.laser = Laser()
                    self._waiting_tf = False
                    self._ws = ws
                    self._advertised_cmd = False
                    self.remote = {}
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
                            received = time.time()
                            pkt = json.loads(raw)
                        except json.JSONDecodeError:
                            continue
                        op = pkt.get("op")
                        if op == "publish":
                            self._handle_publish(str(pkt.get("topic", "")), pkt.get("msg") or {}, received)
                            if (pkt.get("topic") == "/scan" and not self._waiting_tf
                                    and self.laser.needs_tf):
                                await self._request_static_tf()
                        elif op == "service_response":
                            await self._handle_service_response(pkt)
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                self.connected = False
                self._ws = None
                self._advertised_cmd = False
                if self._probe_task is not None:
                    self._probe_task.cancel()
                    self._probe_task = None
                self.last_error = f"无法连接 {self.url}: {exc}"
                attempt += 1
                delay = min(1.0 * (2 ** (attempt - 1)), 15.0)
                await asyncio.sleep(delay)

    def drive_error(self, now):
        if not self.connected or not self.remote or now-self.remote_at >= .5:
            return '车端导航节点离线'
        if self.cmd_vel_conflict or self.remote.get('conflict', True):
            return '请检查车端速度发布者和底盘订阅'

    def onboard_error(self, now):
        error = self.drive_error(now)
        if error:
            return error
        if self.store.odom['source'] != 'odom_raw':
            return '车端导航需要 /odom_raw，请停车后检查定位源'
        return self.remote.get('error')

    async def onboard_send(self, op, **payload):
        self.sequence += 1
        packet = dict(op=op, robot=self.robot_id, epoch=self.remote.get('epoch'),
                      issued=self.remote.get('issued'), seq=self.sequence, **payload)
        await self._send_json(dict(op='publish', topic='/m3_nav/command',
                                   msg=dict(data=json.dumps(packet, allow_nan=False))))

    async def send_cmd_vel(self, vx: float, vy: float, wz: float) -> None:
        if self._ws is None or not self.connected:
            return
        t0 = time.monotonic()
        if self.robot_id:
            if not any((vx, vy, wz)):
                try:
                    await self.onboard_send('stop')
                except Exception as exc:
                    self.last_error = f'停车指令发送失败，等待车端看门狗: {exc}'
            elif self.remote and t0-self.remote_at < .5 and not self.cmd_vel_conflict:
                await self.onboard_send('manual', velocity=[vx, vy, wz])
            return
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
            self.cmd_send_ms = (time.monotonic() - t0) * 1000.0
            self.store.update_cmd_echo(float(vx), float(vy), float(wz))
        except Exception as exc:
            self.last_error = f"下发 /cmd_vel 异常: {exc}"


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
