"""多车车队管理（FleetManager）、共享 UDP 端口复用与持久化配置。"""
from __future__ import annotations

import asyncio
import json
import logging
import math
import os
import re
import socket
import time
from pathlib import Path
from typing import Any, Callable, Coroutine, Optional
from uuid import uuid4

from .adapters import BaseAdapter, MockCarAdapter, RosbridgeUpstreamAdapter, UdpBridgeAdapter
from .models import FleetSettings, NavGoalRequest, RobotConfig, RobotCreateRequest, SyncMissionRequest
from .navigator import LidarNavigator
from .state import ControlGuard, TelemetryStore, VelocitySmoother

log = logging.getLogger("m3-server.fleet")

DEFAULT_FLEET_FILE = Path(
    os.getenv("FLEET_CONFIG_PATH")
    or str(Path(__file__).resolve().parents[1] / "fleet_config.json")
)


class _SharedUdpProtocol(asyncio.DatagramProtocol):
    def __init__(self, hub: "SharedUdpHub", port: int) -> None:
        self.hub = hub
        self.port = port

    def datagram_received(self, data: bytes, addr: tuple[str, int]) -> None:
        self.hub.dispatch(self.port, data, addr)


class SharedUdpHub:
    """让 4~5 辆小车复用同一个电脑 UDP 端口（如 9000），按 car_id 或来源 IP 自动分发。"""

    def __init__(self) -> None:
        self._transports: dict[int, asyncio.DatagramTransport] = {}
        self._send_sock: Optional[socket.socket] = None
        self._receivers: dict[int, dict[str, "SharedUdpAdapter"]] = {}

    def _ensure_sock(self) -> socket.socket:
        if self._send_sock is None:
            self._send_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        return self._send_sock

    async def register(self, port: int, adapter: "SharedUdpAdapter") -> tuple[bool, Optional[str]]:
        bucket = self._receivers.setdefault(port, {})
        bucket[adapter.robot_id] = adapter
        if port in self._transports:
            return True, None
        loop = asyncio.get_running_loop()
        try:
            transport, _ = await loop.create_datagram_endpoint(
                lambda: _SharedUdpProtocol(self, port),
                local_addr=("0.0.0.0", port),
            )
            self._transports[port] = transport
            self._ensure_sock()
            log.info("Shared UDP hub listening on 0.0.0.0:%d", port)
            return True, None
        except OSError as exc:
            bucket.pop(adapter.robot_id, None)
            return False, f"无法监听 UDP 端口 {port}: {exc}"

    def unregister(self, port: int, robot_id: str) -> None:
        bucket = self._receivers.get(port)
        if not bucket:
            return
        bucket.pop(robot_id, None)
        if not bucket:
            self._receivers.pop(port, None)
            transport = self._transports.pop(port, None)
            if transport is not None:
                transport.close()

    def close_all(self) -> None:
        for transport in self._transports.values():
            transport.close()
        self._transports.clear()
        self._receivers.clear()
        if self._send_sock is not None:
            self._send_sock.close()
            self._send_sock = None

    def send_udp(self, payload: bytes, addr: tuple[str, int]) -> None:
        sock = self._ensure_sock()
        sock.sendto(payload, addr)

    def dispatch(self, port: int, data: bytes, addr: tuple[str, int]) -> None:
        bucket = self._receivers.get(port)
        if not bucket:
            return
        try:
            pkt = json.loads(data.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            return
        if not isinstance(pkt, dict) or pkt.get("type") != "car_state":
            return

        sender_ip = addr[0]
        car_id = str(pkt.get("car_id") or "").strip()

        target: Optional[SharedUdpAdapter] = None
        if car_id and car_id in bucket:
            target = bucket[car_id]
        else:
            for candidate in bucket.values():
                if candidate.config.carHost == sender_ip:
                    target = candidate
                    break
        if target is None and len(bucket) == 1:
            target = next(iter(bucket.values()))
        if target is not None:
            target.ingest_packet(pkt, addr)


class SharedUdpAdapter(BaseAdapter):
    """通过 SharedUdpHub 收发 UDP 遥测与控制指令，支持多车同端口接入。"""

    def __init__(self, robot_id: str, hub: SharedUdpHub, store: TelemetryStore, config: RobotConfig) -> None:
        super().__init__(store, config.to_connection_config())
        self.robot_id = robot_id
        self.hub = hub
        self._last_sender_ip: Optional[str] = None
        self._last_cmd_port: int = config.carCmdPort

    async def start(self) -> None:
        self.store.set_topic_availability("camera", False, error="UDP 桥接模式不转发相机图像")
        ok, err = await self.hub.register(self.config.udpPort, self)
        self.connected = ok
        self.last_error = err

    async def stop(self) -> None:
        self.connected = False
        self.hub.unregister(self.config.udpPort, self.robot_id)

    def ingest_packet(self, pkt: dict[str, Any], addr: tuple[str, int]) -> None:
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
                angle_step=float(
                    lidar.get("angle_step", (2.0 * math.pi) / max(1, len(lidar["sectors"])))
                ),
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

    async def send_cmd_vel(self, vx: float, vy: float, wz: float) -> None:
        target_ip = self._last_sender_ip or self.config.carHost
        if not target_ip:
            return
        t0 = time.monotonic()
        payload = json.dumps(
            {
                "type": "cmd_vel",
                "car_id": self.robot_id,
                "vx": float(vx),
                "vy": float(vy),
                "wz": float(wz),
                "t": time.time(),
            }
        ).encode("utf-8")
        try:
            self.hub.send_udp(payload, (target_ip, self._last_cmd_port))
            self.cmd_send_ms = (time.monotonic() - t0) * 1000.0
            self.store.update_cmd_echo(float(vx), float(vy), float(wz))
        except OSError as exc:
            self.last_error = f"UDP 下发失败: {exc}"

    async def send_nav2_goal(
        self, x: float, y: float, yaw_rad: float, frame_id: str = "map"
    ) -> None:
        target_ip = self._last_sender_ip or self.config.carHost
        if not target_ip:
            return
        payload = json.dumps(
            {
                "type": "nav2_goal",
                "car_id": self.robot_id,
                "x": float(x),
                "y": float(y),
                "yaw": float(yaw_rad),
                "frame_id": frame_id,
                "t": time.time(),
            }
        ).encode("utf-8")
        try:
            self.hub.send_udp(payload, (target_ip, self._last_cmd_port))
        except OSError as exc:
            self.last_error = f"UDP 下发 Nav2 目标失败: {exc}"

    async def cancel_nav2_goal(self) -> None:
        self.store.clear_plan()
        target_ip = self._last_sender_ip or self.config.carHost
        if target_ip:
            payload = json.dumps(
                {"type": "nav2_cancel", "car_id": self.robot_id, "t": time.time()}
            ).encode("utf-8")
            try:
                self.hub.send_udp(payload, (target_ip, self._last_cmd_port))
            except OSError as exc:
                self.last_error = f"UDP 取消 Nav2 目标失败: {exc}"
        await self.send_stop_burst()


class RobotSession:
    """单辆小车的独立会话：遥测缓存 + 控制权锁 + 速度斜坡 + 独立高频下发任务。"""

    def __init__(
        self,
        config: RobotConfig,
        udp_hub: SharedUdpHub,
        get_hz: Callable[[], int],
        on_deadman: Callable[[str, str], Coroutine[Any, Any, None]],
    ) -> None:
        self.config = config
        self.udp_hub = udp_hub
        self._get_hz = get_hz
        self._on_deadman = on_deadman

        self.store = TelemetryStore()
        self.guard = ControlGuard()
        self.smoother = VelocitySmoother()
        self.navigator = LidarNavigator()
        self.adapter: Optional[BaseAdapter] = None
        self._control_task: Optional[asyncio.Task[None]] = None
        self._zero_tail_remaining: int = 0
        self.last_sent_version: int = -1

    def _build_adapter(self, config: RobotConfig) -> BaseAdapter:
        if config.upstreamSource == "udp_bridge":
            return SharedUdpAdapter(config.id, self.udp_hub, self.store, config)
        if config.upstreamSource == "rosbridge":
            return RosbridgeUpstreamAdapter(self.store, config.to_connection_config())
        return MockCarAdapter(self.store, config.to_connection_config())

    async def start(self) -> None:
        if not self.config.enabled:
            return
        self.adapter = self._build_adapter(self.config)
        await self.adapter.start()
        self._control_task = asyncio.create_task(self._control_loop())

    async def stop(self) -> None:
        if self._control_task is not None:
            self._control_task.cancel()
            try:
                await self._control_task
            except asyncio.CancelledError:
                pass
            self._control_task = None
        if self.adapter is not None:
            try:
                await self.adapter.send_cmd_vel(0.0, 0.0, 0.0)
            except Exception:
                pass
            await self.adapter.stop()
            self.adapter = None

    async def reconfigure(self, new_config: RobotConfig) -> None:
        transport_changed = (
            new_config.enabled != self.config.enabled
            or new_config.upstreamSource != self.config.upstreamSource
            or new_config.carHost != self.config.carHost
            or new_config.rosbridgePort != self.config.rosbridgePort
            or new_config.udpPort != self.config.udpPort
            or new_config.carCmdPort != self.config.carCmdPort
            or new_config.poseSource != self.config.poseSource
        )
        self.config = new_config
        if not transport_changed:
            self.store.version += 1
            return
        self.guard.force_halt()
        await self.immediate_stop()
        await self.stop()
        self.store.reset_for_source_change()
        await self.start()

    async def immediate_stop(self) -> None:
        was_nav2 = self.navigator.is_active() and self.navigator.mode == "nav2"
        self.navigator.cancel("已触发急停/停止，自主导航已中止")
        self.store.clear_plan()
        self.smoother.reset_zero()
        self._zero_tail_remaining = 0
        if self.adapter is not None:
            if was_nav2:
                await self.adapter.cancel_nav2_goal()
            else:
                await self.adapter.send_stop_burst()

    async def start_navigation(self, req: NavGoalRequest) -> tuple[bool, str]:
        if not self.config.enabled:
            return False, f"{self.config.name} 未启用"
        if self.guard.holder_id is not None and self.guard.holder_id not in ("__nav__", "__nav2__"):
            return False, f"{self.config.name} 正被其他操作占用，请先释放遥控或中止同步任务"

        if req.mode == "nav2":
            if req.waypoints and len(req.waypoints) > 1:
                return False, "多点线路规划仅支持「工作台无图避障」模式"
            if self.adapter is None:
                return False, f"{self.config.name} 上游连接尚未就绪"
            self.guard.acquire("__nav2__")
            self.smoother.reset_zero()
            self._zero_tail_remaining = 0
            self.navigator.start(
                req,
                baseline_nav2_goal_id=self.store.nav2_action.get("goalId"),
            )
            yaw_rad = math.radians(req.yawDeg) if req.yawDeg is not None else float(self.store.odom.get("yaw") or 0.0)
            await self.adapter.send_nav2_goal(req.x, req.y, yaw_rad, req.frameId)
            self.store.version += 1
            return True, f"已向 {self.config.name} 车端 Nav2 下发目标 ({req.x:.2f}, {req.y:.2f})"

        if self.store.odom["x"] is None or self.store.odom["y"] is None:
            return False, f"{self.config.name} 暂无里程计位姿，无法启动导航"
        if req.avoidObstacles and (
            not self.store.lidar["sectors"] or self.store.lidar_age_sec() > 1.0
        ):
            return False, f"{self.config.name} 未收到有效激光雷达 /scan 数据，拒绝盲开"

        if req.waypoints and len(req.waypoints) >= 1:
            wp0 = req.waypoints[0]
            req = req.model_copy(update={"x": wp0.x, "y": wp0.y, "yawDeg": wp0.yawDeg})

        self.store.clear_plan()
        self.guard.acquire("__nav__")
        self.navigator.start(req)
        self.store.version += 1
        if req.waypoints and (len(req.waypoints) > 1 or req.loop):
            loop_txt = "（循环巡航）" if req.loop else ""
            return True, f"{self.config.name} 开始多点线路导航（共 {len(req.waypoints)} 个航点{loop_txt}）"
        return True, f"{self.config.name} 开始自主导航至 ({req.x:.2f}, {req.y:.2f})"

    async def cancel_navigation(self, reason: str = "用户取消导航") -> bool:
        was_nav2 = self.navigator.mode == "nav2" and (
            self.navigator.is_active() or self.guard.holder_id == "__nav2__"
        )
        was_active = self.navigator.cancel(reason)
        if self.guard.holder_id in ("__nav__", "__nav2__"):
            self.guard.release(self.guard.holder_id)
        self.store.clear_plan()
        if was_active or was_nav2:
            self.smoother.reset_zero()
            self._zero_tail_remaining = 0
            if self.adapter is not None:
                if was_nav2:
                    await self.adapter.cancel_nav2_goal()
                else:
                    await self.adapter.send_stop_burst()
            self.store.version += 1
        return was_active or was_nav2

    async def _control_loop(self) -> None:
        last_tick = time.monotonic()
        while True:
            hz = max(10, min(100, int(self._get_hz())))
            await asyncio.sleep(1.0 / hz)
            now = time.monotonic()
            dt = min(0.2, max(0.002, now - last_tick))
            last_tick = now

            if self.guard.check_deadman():
                log.warning("[%s] Deadman switch triggered", self.config.id)
                await self.immediate_stop()
                await self._on_deadman(
                    self.config.id,
                    f"{self.config.name} 控制心跳超时（>500ms），已自动零速保护",
                )
                continue

            if self.adapter is None:
                continue

            if self.navigator.is_active():
                if self.navigator.mode == "nav2":
                    if self.guard.holder_id != "__nav2__":
                        self.navigator.cancel("控制权已被接管，Nav2 监控已中止")
                    else:
                        res = self.navigator.monitor_nav2(
                            odom=self.store.odom,
                            lidar=self.store.lidar,
                            nav2_action=self.store.nav2_action,
                        )
                        if res.finished:
                            self.guard.release("__nav2__")
                            self.store.clear_plan()
                            self.store.version += 1
                            if res.notice:
                                await self._on_deadman(
                                    self.config.id, f"{self.config.name}：{res.notice}"
                                )
                    # Nav2 运行期间绝不下发 /cmd_vel，避免与车端 Nav2 控制器冲突
                    continue

                if self.guard.holder_id != "__nav__":
                    self.navigator.cancel("控制权已被接管，导航已中止")
                else:
                    res = self.navigator.compute_cmd(
                        odom=self.store.odom,
                        lidar=self.store.lidar,
                        lidar_age_sec=self.store.lidar_age_sec(),
                        lidar_yaw_offset_deg=self.config.lidarYawOffsetDeg,
                        speed_scale=self.config.speedScale,
                    )
                    if res.plan_changed:
                        if res.plan_points:
                            self.store.set_local_plan(res.plan_points)
                        else:
                            self.store.clear_plan()
                    if res.route_changed:
                        self.store.version += 1
                    if res.finished:
                        self.guard.release("__nav__")
                        self.store.clear_plan()
                        self.smoother.reset_zero()
                        self._zero_tail_remaining = 3
                        self.store.version += 1
                        try:
                            await self.adapter.send_cmd_vel(0.0, 0.0, 0.0)
                        except Exception as exc:
                            log.warning("[%s] nav finish stop failed: %s", self.config.id, exc)
                        if res.notice:
                            await self._on_deadman(
                                self.config.id, f"{self.config.name}：{res.notice}"
                            )
                        continue
                    self.guard.accept_cmd("__nav__", res.vx, res.vy, res.wz)

            target = self.guard.active_target()
            prev = self.smoother.current
            smoothed = self.smoother.step(target, dt)

            is_moving = smoothed != (0.0, 0.0, 0.0)
            was_moving = prev != (0.0, 0.0, 0.0)

            if is_moving:
                self._zero_tail_remaining = 3
                try:
                    await self.adapter.send_cmd_vel(*smoothed)
                except Exception as exc:
                    log.warning("[%s] send_cmd_vel failed: %s", self.config.id, exc)
            elif was_moving or self._zero_tail_remaining > 0:
                if self._zero_tail_remaining > 0:
                    self._zero_tail_remaining -= 1
                try:
                    await self.adapter.send_cmd_vel(0.0, 0.0, 0.0)
                except Exception as exc:
                    log.warning("[%s] send zero failed: %s", self.config.id, exc)

    def status_payload(self, client_id: Optional[str] = None) -> dict[str, Any]:
        adapter_info = (
            self.adapter.info()
            if self.adapter is not None
            else {
                "upstreamSource": self.config.upstreamSource,
                "upstreamConnected": False,
                "lastError": None if not self.config.enabled else "未启动",
            }
        )
        mock_obstacles = (
            self.adapter.list_obstacles() if isinstance(self.adapter, MockCarAdapter) else []
        )
        return {
            **self.store.status_dict(),
            **adapter_info,
            "enabled": self.config.enabled,
            "control": self.guard.status_for(client_id),
            "navigation": self.navigator.snapshot(),
            "mockObstacles": mock_obstacles,
        }

    def full_payload(self, client_id: Optional[str] = None) -> dict[str, Any]:
        return {
            "config": self.config.model_dump(),
            "status": self.status_payload(client_id),
            "data": self.store.state_snapshot(),
            **self.store.trail_snapshot(),
        }


def _slugify_id(name: str, existing: set[str]) -> str:
    base = re.sub(r"[^a-zA-Z0-9_-]+", "-", name.strip().lower()).strip("-") or "m3"
    candidate = base[:24]
    idx = 2
    while candidate in existing:
        candidate = f"{base[:20]}-{idx}"
        idx += 1
    return candidate


class FleetManager:
    """管理 4~5 辆小车配置持久化、生命周期与全局急停。"""

    def __init__(
        self,
        *,
        config_path: Optional[Path] = DEFAULT_FLEET_FILE,
        initial_robots: Optional[list[RobotConfig]] = None,
        initial_settings: Optional[FleetSettings] = None,
        on_deadman: Optional[Callable[[str, str], Coroutine[Any, Any, None]]] = None,
    ) -> None:
        self.config_path = config_path
        self.udp_hub = SharedUdpHub()
        self.settings = initial_settings or FleetSettings(
            cmdLoopHz=int(os.getenv("CMD_LOOP_HZ", "20"))
        )
        self._on_deadman = on_deadman or self._noop_deadman
        self.sessions: dict[str, RobotSession] = {}
        self._mission_task: Optional[asyncio.Task[None]] = None
        self.mission: dict[str, Any] = {
            "active": False,
            "robotIds": [],
            "vx": 0.0,
            "vy": 0.0,
            "wz": 0.0,
            "durationSec": 0.0,
            "distanceM": None,
            "progress": 0.0,
            "remainingSec": 0.0,
        }

        if initial_robots is not None:
            configs = initial_robots
        else:
            configs = self._load_or_default()

        for cfg in configs:
            self.sessions[cfg.id] = RobotSession(
                cfg, self.udp_hub, lambda: self.settings.cmdLoopHz, self._on_deadman
            )

    async def _noop_deadman(self, _robot_id: str, _notice: str) -> None:
        return None

    def _default_robots(self) -> list[RobotConfig]:
        default_source = os.getenv("UPSTREAM_SOURCE", "mock")
        if default_source not in ("mock", "rosbridge", "udp_bridge"):
            default_source = "mock"
        return [
            RobotConfig(
                id="m3-01",
                name="M3-01",
                color="#4CC2D6",
                upstreamSource=default_source,  # type: ignore[arg-type]
                carHost=os.getenv("CAR_HOST", "192.168.137.55"),
                rosbridgePort=int(os.getenv("ROSBRIDGE_PORT", "9090")),
                udpPort=int(os.getenv("UDP_PORT", "9000")),
                carCmdPort=int(os.getenv("CAR_CMD_PORT", "9001")),
                offsetX=0.0,
                offsetY=0.0,
                offsetYawDeg=0.0,
                enabled=True,
            )
        ]

    def _load_or_default(self) -> list[RobotConfig]:
        if self.config_path and self.config_path.exists():
            try:
                raw = json.loads(self.config_path.read_text(encoding="utf-8"))
                if isinstance(raw, dict):
                    if isinstance(raw.get("settings"), dict):
                        self.settings = FleetSettings.model_validate(raw["settings"])
                    items = raw.get("robots") or []
                    robots = [RobotConfig.model_validate(item) for item in items]
                    if robots:
                        return robots
            except Exception as exc:
                log.warning("Failed to load %s, using defaults: %s", self.config_path, exc)
        return self._default_robots()

    def save_config(self) -> None:
        if self.config_path is None:
            return
        payload = {
            "settings": self.settings.model_dump(),
            "robots": [s.config.model_dump() for s in self.sessions.values()],
        }
        try:
            self.config_path.parent.mkdir(parents=True, exist_ok=True)
            self.config_path.write_text(
                json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8"
            )
        except OSError as exc:
            log.warning("Failed to save fleet config: %s", exc)

    async def start_all(self) -> None:
        for session in self.sessions.values():
            await session.start()

    async def stop_all(self) -> None:
        await self.stop_mission()
        for session in self.sessions.values():
            await session.stop()
        self.udp_hub.close_all()

    def get(self, robot_id: Optional[str] = None) -> Optional[RobotSession]:
        if robot_id and robot_id in self.sessions:
            return self.sessions[robot_id]
        if robot_id is None and self.sessions:
            return next(iter(self.sessions.values()))
        return None

    async def add_robot(self, req: RobotCreateRequest) -> RobotSession:
        existing = set(self.sessions.keys())
        rid = req.id.strip() if req.id and req.id.strip() else _slugify_id(req.name, existing)
        if rid in existing:
            rid = f"{rid}-{str(uuid4())[:4]}"
        cfg = RobotConfig(id=rid, **req.model_dump(exclude={"id"}))
        session = RobotSession(
            cfg, self.udp_hub, lambda: self.settings.cmdLoopHz, self._on_deadman
        )
        self.sessions[rid] = session
        await session.start()
        self.save_config()
        return session

    async def update_robot(self, robot_id: str, new_cfg: RobotConfig) -> Optional[RobotSession]:
        session = self.sessions.get(robot_id)
        if session is None:
            return None
        fixed = new_cfg.model_copy(update={"id": robot_id})
        await session.reconfigure(fixed)
        self.save_config()
        return session

    async def delete_robot(self, robot_id: str) -> bool:
        session = self.sessions.pop(robot_id, None)
        if session is None:
            return False
        session.guard.force_halt()
        await session.immediate_stop()
        await session.stop()
        self.save_config()
        return True

    def update_settings(self, settings: FleetSettings) -> FleetSettings:
        self.settings = settings
        self.save_config()
        return self.settings

    def acquire_group(self, client_id: str, robot_ids: list[str]) -> tuple[bool, str]:
        targets = [
            self.sessions[rid]
            for rid in robot_ids
            if rid in self.sessions and self.sessions[rid].config.enabled
        ]
        if not targets:
            return False, "未选中任何已启用的小车"
        for s in targets:
            holder = s.guard.holder_id
            if holder is not None and holder != client_id:
                return False, f"{s.config.name} 的控制权正被占用，编组解锁已取消"
        for s in targets:
            s.guard.acquire(client_id)
        return True, "ok"

    async def release_group(self, client_id: str, robot_ids: list[str]) -> list[str]:
        released: list[str] = []
        tasks = []
        for rid in robot_ids:
            s = self.sessions.get(rid)
            if s and s.guard.release(client_id):
                released.append(rid)
                tasks.append(s.immediate_stop())
        if tasks:
            await asyncio.gather(*tasks, return_exceptions=True)
        return released

    def accept_group_cmd(
        self, client_id: str, robot_ids: list[str], vx: float, vy: float, wz: float
    ) -> tuple[bool, str]:
        applied = 0
        for rid in robot_ids:
            s = self.sessions.get(rid)
            if not s or not s.config.enabled:
                continue
            scale = s.config.speedScale
            ok, _ = s.guard.accept_cmd(client_id, vx * scale, vy * scale, wz * scale)
            if ok:
                applied += 1
        if applied == 0:
            return False, "当前客户端未持有编组遥控权"
        return True, "ok"

    async def start_mission(
        self,
        req: SyncMissionRequest,
        on_update: Optional[Callable[[Optional[str]], Coroutine[Any, Any, None]]] = None,
    ) -> tuple[bool, str]:
        targets = [
            self.sessions[rid]
            for rid in req.robotIds
            if rid in self.sessions and self.sessions[rid].config.enabled
        ]
        if not targets:
            return False, "未选中任何已启用的小车"

        await self.stop_mission()

        # 校验是否有其他窗口正在占用
        for s in targets:
            if s.guard.holder_id is not None and s.guard.holder_id != "__mission__":
                return False, f"{s.config.name} 正被手动遥控占用，请先锁定后再启动同步发车"

        mission_ids = [s.config.id for s in targets]
        start_dist = {s.config.id: s.store.distance for s in targets}

        # 同一事件循环 tick 内原子加锁并同步写入各车目标速度
        for s in targets:
            s.guard.acquire("__mission__")
            scale = s.config.speedScale
            s.guard.accept_cmd(
                "__mission__", req.vx * scale, req.vy * scale, req.wz * scale
            )

        self.mission = {
            "active": True,
            "robotIds": mission_ids,
            "vx": req.vx,
            "vy": req.vy,
            "wz": req.wz,
            "durationSec": req.durationSec,
            "distanceM": req.distanceM,
            "progress": 0.0,
            "remainingSec": req.durationSec,
        }

        async def _runner() -> None:
            started = time.monotonic()
            done_ids: set[str] = set()
            try:
                while True:
                    await asyncio.sleep(0.05)
                    elapsed = time.monotonic() - started
                    remaining = max(0.0, req.durationSec - elapsed)
                    time_done = elapsed >= req.durationSec

                    for rid in mission_ids:
                        if rid in done_ids:
                            continue
                        s = self.sessions.get(rid)
                        if s is None or s.guard.holder_id != "__mission__":
                            done_ids.add(rid)
                            continue
                        traveled = s.store.distance - start_dist.get(rid, 0.0)
                        dist_done = req.distanceM is not None and traveled >= req.distanceM
                        if time_done or dist_done:
                            s.guard.accept_cmd("__mission__", 0.0, 0.0, 0.0)
                            done_ids.add(rid)
                        else:
                            # 持续刷新任务心跳，防止触发 500ms 死手超时
                            scale = s.config.speedScale
                            s.guard.accept_cmd(
                                "__mission__", req.vx * scale, req.vy * scale, req.wz * scale
                            )

                    self.mission["progress"] = min(1.0, elapsed / max(0.1, req.durationSec))
                    self.mission["remainingSec"] = round(remaining, 2)

                    if len(done_ids) >= len(mission_ids):
                        break
            except asyncio.CancelledError:
                raise
            finally:
                for rid in mission_ids:
                    s = self.sessions.get(rid)
                    if s and s.guard.holder_id == "__mission__":
                        s.guard.release("__mission__")
                self.mission["active"] = False
                self.mission["progress"] = 1.0 if len(done_ids) >= len(mission_ids) else 0.0
                self.mission["remainingSec"] = 0.0
                if on_update is not None:
                    await on_update("车队同步发车任务已结束")

        self._mission_task = asyncio.create_task(_runner())
        return True, f"已启动 {len(mission_ids)} 辆车同步发车"

    async def stop_mission(self) -> None:
        task = self._mission_task
        self._mission_task = None
        if task is not None and not task.done():
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass
        for s in self.sessions.values():
            if s.guard.holder_id == "__mission__":
                s.guard.release("__mission__")
                await s.immediate_stop()
        self.mission["active"] = False
        self.mission["remainingSec"] = 0.0

    async def halt_robot(self, robot_id: str) -> bool:
        session = self.sessions.get(robot_id)
        if session is None:
            return False
        session.guard.force_halt()
        await session.immediate_stop()
        return True

    async def halt_all(self) -> None:
        await self.stop_mission()
        tasks = []
        for session in self.sessions.values():
            session.guard.force_halt()
            tasks.append(session.immediate_stop())
        if tasks:
            await asyncio.gather(*tasks, return_exceptions=True)

    async def on_client_disconnect(self, client_id: str) -> list[str]:
        released_ids: list[str] = []
        for rid, session in self.sessions.items():
            if session.guard.on_disconnect(client_id):
                released_ids.append(rid)
                await session.immediate_stop()
        return released_ids

    def fleet_welcome_payload(self, client_id: Optional[str] = None) -> dict[str, Any]:
        return {
            "settings": self.settings.model_dump(),
            "mission": dict(self.mission),
            "robots": {rid: s.full_payload(client_id) for rid, s in self.sessions.items()},
        }
