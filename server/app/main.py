"""ROSMASTER-M3 多车轻量中转后端入口（FastAPI + WebSocket + 100Hz 平滑控制 + 全车急停）。"""
from __future__ import annotations

import asyncio
import json
import logging
import math
import os
import time
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any, Optional
from uuid import uuid4

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware

from fastapi.responses import Response, StreamingResponse
from .camera import CONTENT_TYPE
from .adapters import RosbridgeUpstreamAdapter
from .fleet import DEFAULT_FLEET_FILE, FleetManager
from .models import (
    ClientControlMessage,
    ConnectionConfig,
    FleetSettings,
    MapPose,
    RobotConfig,
    RobotCreateRequest,
    SyncMissionRequest,
)

PUSH_HZ = float(os.getenv("PUSH_HZ", "20"))

log = logging.getLogger("m3-server")
logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")


class GatewayRuntime:
    def __init__(
        self,
        *,
        initial_robots: Optional[list[RobotConfig]] = None,
        initial_settings: Optional[FleetSettings] = None,
        config_path: Optional[Path] = DEFAULT_FLEET_FILE,
    ) -> None:
        self.clients: dict[str, WebSocket] = {}
        self.fleet = FleetManager(
            config_path=config_path,
            initial_robots=initial_robots,
            initial_settings=initial_settings,
            on_deadman=self._handle_deadman_notice,
        )
        self._broadcaster_task: Optional[asyncio.Task[None]] = None

    async def _handle_deadman_notice(self, robot_id: str, notice: str) -> None:
        await self.broadcast_control(robot_id=robot_id, notice=notice)

    async def start(self) -> None:
        await self.fleet.start_all()
        self._broadcaster_task = asyncio.create_task(self._broadcaster_loop())

    async def stop(self) -> None:
        if self._broadcaster_task is not None:
            self._broadcaster_task.cancel()
            try:
                await self._broadcaster_task
            except asyncio.CancelledError:
                pass
            self._broadcaster_task = None
        await self.fleet.stop_all()

    async def _send_to_all(self, build_payload: Any) -> None:
        dead: list[str] = []
        for cid, ws in list(self.clients.items()):
            try:
                await ws.send_text(json.dumps(build_payload(cid)))
            except Exception:
                dead.append(cid)
        for cid in dead:
            self.clients.pop(cid, None)

    async def broadcast_fleet_config(self) -> None:
        await self._send_to_all(
            lambda cid: {
                "kind": "fleet_config",
                "clientCount": len(self.clients),
                **self.fleet.fleet_welcome_payload(cid),
            }
        )

    async def broadcast_control(self, *, robot_id: Optional[str] = None, notice: Optional[str] = None) -> None:
        def build(cid: str) -> dict[str, Any]:
            statuses = {
                rid: s.status_payload(cid) for rid, s in self.fleet.sessions.items()
            }
            payload: dict[str, Any] = {
                "kind": "control",
                "robotId": robot_id,
                "clientCount": len(self.clients),
                "mission": dict(self.fleet.mission),
                "statuses": statuses,
            }
            if notice:
                payload["notice"] = notice
            return payload

        await self._send_to_all(build)

    async def _broadcaster_loop(self) -> None:
        last_heartbeat = 0.0
        interval = 1.0 / max(1.0, PUSH_HZ)
        while True:
            await asyncio.sleep(interval)
            if not self.clients:
                continue

            changed: list[str] = []
            for rid, session in self.fleet.sessions.items():
                if session.store.version != session.last_sent_version:
                    session.last_sent_version = session.store.version
                    changed.append(rid)

            now = time.monotonic()
            if changed:
                last_heartbeat = now
                snapshots = {
                    rid: self.fleet.sessions[rid].store.state_snapshot() for rid in changed
                }

                def build_state(cid: str) -> dict[str, Any]:
                    return {
                        "kind": "fleet_state",
                        "clientCount": len(self.clients),
                        "settings": self.fleet.settings.model_dump(),
                        "mission": dict(self.fleet.mission),
                        "updates": {
                            rid: {
                                "status": self.fleet.sessions[rid].status_payload(cid),
                                "data": snapshots[rid],
                            }
                            for rid in changed
                            if rid in self.fleet.sessions
                        },
                    }

                await self._send_to_all(build_state)
            elif now - last_heartbeat >= 1.0:
                last_heartbeat = now
                await self._send_to_all(
                    lambda cid: {
                        "kind": "status",
                        "clientCount": len(self.clients),
                        "settings": self.fleet.settings.model_dump(),
                        "mission": dict(self.fleet.mission),
                        "statuses": {
                            rid: s.status_payload(cid)
                            for rid, s in self.fleet.sessions.items()
                        },
                    }
                )


def create_app(
    initial_config: Optional[ConnectionConfig] = None,
    *,
    initial_robots: Optional[list[RobotConfig]] = None,
    initial_settings: Optional[FleetSettings] = None,
    config_path: Optional[Path] = DEFAULT_FLEET_FILE,
) -> FastAPI:
    robots = initial_robots
    if robots is None and initial_config is not None:
        robots = [
            RobotConfig(
                id="m3-01",
                name="M3-01",
                color="#4CC2D6",
                upstreamSource=initial_config.upstreamSource,
                carHost=initial_config.carHost,
                rosbridgePort=initial_config.rosbridgePort,
                udpPort=initial_config.udpPort,
                carCmdPort=initial_config.carCmdPort,
            )
        ]

    runtime = GatewayRuntime(
        initial_robots=robots,
        initial_settings=initial_settings,
        config_path=None if (initial_config is not None or initial_robots is not None) else config_path,
    )

    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        await runtime.start()
        try:
            yield
        finally:
            await runtime.stop()

    app = FastAPI(title="ROSMASTER-M3 Fleet Gateway", lifespan=lifespan)
    app.state.runtime = runtime

    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_credentials=False,
        allow_methods=["*"],
        allow_headers=["*"],
    )

    @app.get("/api/health")
    def get_health() -> dict[str, Any]:
        online = sum(1 for s in runtime.fleet.sessions.values() if s.store.is_online())
        first = runtime.fleet.get()
        return {
            "ok": True,
            "robotCount": len(runtime.fleet.sessions),
            "onlineCount": online,
            "clientCount": len(runtime.clients),
            "settings": runtime.fleet.settings.model_dump(),
            "upstreamSource": first.config.upstreamSource if first else "mock",
        }

    @app.get("/api/fleet")
    def get_fleet() -> dict[str, Any]:
        return {
            "ok": True,
            "clientCount": len(runtime.clients),
            **runtime.fleet.fleet_welcome_payload(),
        }

    @app.post("/api/fleet/robots")
    async def add_robot(req: RobotCreateRequest) -> dict[str, Any]:
        session = await runtime.fleet.add_robot(req)
        await runtime.broadcast_fleet_config()
        return {"ok": True, "robot": session.full_payload()}

    @app.post("/api/fleet/robots/{robot_id}/pose")
    async def calibrate_pose(robot_id: str, target: MapPose):
        session = runtime.fleet.get(robot_id)
        if session is None:
            raise HTTPException(404, "未找到指定小车")
        if runtime.fleet.mission["active"] or not session.can_calibrate():
            raise HTTPException(409, "请先锁定遥控，确认里程计在线且小车停稳 0.5 秒")
        pose = session.store.odom
        angle = math.radians(target.yawDeg) - pose["yaw"]
        c, s = math.cos(angle), math.sin(angle)
        cfg = session.config.model_copy(update=dict(
            offsetX=target.x - c * pose["x"] + s * pose["y"],
            offsetY=target.y - s * pose["x"] - c * pose["y"],
            offsetYawDeg=math.degrees(math.atan2(s, c))))
        await runtime.fleet.update_robot(robot_id, cfg)
        await runtime.broadcast_fleet_config()
        return {"ok": True, "config": cfg.model_dump()}

    @app.put("/api/fleet/robots/{robot_id}")
    async def update_robot(robot_id: str, cfg: RobotConfig) -> dict[str, Any]:
        previous = runtime.fleet.get(robot_id)
        if previous and "odomSource" not in cfg.model_fields_set:
            cfg.odomSource = previous.config.odomSource
        if previous and cfg.odomSource != previous.config.odomSource and (
            previous.navigating or previous.guard.holder_id is not None or runtime.fleet.mission["active"]
        ):
            raise HTTPException(409, "请结束任务并锁定遥控后切换里程计")
        if previous and any(getattr(previous.config, k) != getattr(cfg, k)
                            for k in ("offsetX", "offsetY", "offsetYawDeg")):
            if not previous.can_calibrate() or runtime.fleet.mission["active"]:
                raise HTTPException(409, "请在车辆在线、遥控锁定并停稳后调整地图偏移")
        session = await runtime.fleet.update_robot(robot_id, cfg)
        if session is None:
            raise HTTPException(status_code=404, detail="未找到指定小车")
        await runtime.broadcast_fleet_config()
        return {"ok": True, "robot": session.full_payload()}

    @app.delete("/api/fleet/robots/{robot_id}")
    async def delete_robot(robot_id: str) -> dict[str, Any]:
        removed = await runtime.fleet.delete_robot(robot_id)
        if not removed:
            raise HTTPException(status_code=404, detail="未找到指定小车")
        await runtime.broadcast_fleet_config()
        return {"ok": True}

    @app.post("/api/fleet/settings")
    async def update_settings(settings: FleetSettings) -> dict[str, Any]:
        updated = runtime.fleet.update_settings(settings)
        await runtime.broadcast_fleet_config()
        return {"ok": True, "settings": updated.model_dump()}

    @app.post("/api/fleet/robots/{robot_id}/trail/clear")
    async def clear_robot_trail(robot_id: str) -> dict[str, Any]:
        session = runtime.fleet.get(robot_id)
        if session is None:
            raise HTTPException(status_code=404, detail="未找到指定小车")
        session.store.clear_trail()
        await runtime.broadcast_fleet_config()
        return {"ok": True}

    @app.post("/api/fleet/trail/clear")
    @app.post("/api/trail/clear")
    async def clear_all_trails() -> dict[str, Any]:
        for session in runtime.fleet.sessions.values():
            session.store.clear_trail()
        await runtime.broadcast_fleet_config()
        return {"ok": True}

    @app.post("/api/fleet/robots/{robot_id}/halt")
    async def halt_single(robot_id: str) -> dict[str, Any]:
        ok = await runtime.fleet.halt_robot(robot_id)
        if not ok:
            raise HTTPException(status_code=404, detail="未找到指定小车")
        await runtime.broadcast_control(
            robot_id=robot_id, notice=f"已对 {robot_id} 执行急停并锁定遥控"
        )
        return {"ok": True, "message": f"已向 {robot_id} 下发零速急停"}

    @app.post("/api/fleet/halt")
    @app.post("/api/halt")
    async def halt_all() -> dict[str, Any]:
        await runtime.fleet.halt_all()
        await runtime.broadcast_control(notice="收到全车急停 ALL STOP，所有小车已下发零速并锁定遥控")
        return {"ok": True, "message": "已向车队全部小车下发零速急停"}

    @app.get("/api/fleet/mission")
    def get_mission() -> dict[str, Any]:
        return {"ok": True, "mission": dict(runtime.fleet.mission)}

    @app.post("/api/fleet/mission/start")
    async def start_mission(req: SyncMissionRequest) -> dict[str, Any]:
        async def notify_done(msg: Optional[str]) -> None:
            await runtime.broadcast_control(notice=msg)

        ok, message = await runtime.fleet.start_mission(req, on_update=notify_done)
        if not ok:
            raise HTTPException(status_code=409, detail=message)
        await runtime.broadcast_control(notice=message)
        return {"ok": True, "message": message, "mission": dict(runtime.fleet.mission)}

    @app.post("/api/fleet/mission/stop")
    async def stop_mission() -> dict[str, Any]:
        await runtime.fleet.stop_mission()
        await runtime.broadcast_control(notice="已中止车队同步发车任务")
        return {"ok": True, "mission": dict(runtime.fleet.mission)}

    @app.post("/api/fleet/robots/{robot_id}/camera")
    async def toggle_robot_camera(robot_id: str, enabled: bool = False, viewer: str = "legacy") -> dict[str, Any]:
        session = runtime.fleet.get(robot_id)
        if session is None:
            raise HTTPException(status_code=404, detail="未找到指定小车")
        if isinstance(session.adapter, RosbridgeUpstreamAdapter):
            await session.adapter.set_camera_enabled(enabled, viewer)
        return {"ok": True, "enabled": enabled}

    @app.get("/api/fleet/robots/{robot_id}/camera.mjpg")
    async def camera_stream(robot_id: str):
        session = runtime.fleet.get(robot_id)
        if not session or not isinstance(session.adapter, RosbridgeUpstreamAdapter) or not session.adapter.feed.frame:
            raise HTTPException(404, '暂无画面')
        return StreamingResponse(session.adapter.feed.stream(), media_type=CONTENT_TYPE,
                                 headers={'Cache-Control': 'no-store', 'X-Accel-Buffering': 'no'})

    @app.get("/api/fleet/robots/{robot_id}/camera.jpg")
    async def camera_frame(robot_id: str):
        session = runtime.fleet.get(robot_id)
        if not session or not isinstance(session.adapter, RosbridgeUpstreamAdapter) or not session.adapter.feed.frame:
            raise HTTPException(404, "暂无画面")
        return Response(session.adapter.feed.frame, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.websocket("/ws")
    async def ws_endpoint(ws: WebSocket) -> None:
        await ws.accept()
        client_id = str(uuid4())[:8]
        runtime.clients[client_id] = ws
        try:
            await ws.send_text(
                json.dumps(
                    {
                        "kind": "welcome",
                        "clientId": client_id,
                        "clientCount": len(runtime.clients),
                        **runtime.fleet.fleet_welcome_payload(client_id),
                    }
                )
            )
            await runtime.broadcast_control()

            while True:
                raw = await ws.receive_text()
                try:
                    msg = ClientControlMessage.model_validate_json(raw)
                except Exception:
                    continue

                if msg.type == "ping":
                    continue

                if msg.type == "halt_all":
                    await runtime.fleet.halt_all()
                    await runtime.broadcast_control(
                        notice="已执行全车急停 ALL STOP，所有遥控端已锁定"
                    )
                    continue

                if msg.type == "group_acquire":
                    rids = msg.robotIds or []
                    ok, reason = runtime.fleet.acquire_group(client_id, rids)
                    await ws.send_text(
                        json.dumps(
                            {
                                "kind": "control_ack",
                                "action": "group_acquire",
                                "ok": ok,
                                "message": reason,
                                "statuses": {
                                    rid: s.status_payload(client_id)
                                    for rid, s in runtime.fleet.sessions.items()
                                },
                            }
                        )
                    )
                    if ok:
                        await runtime.broadcast_control()
                    continue

                if msg.type == "group_release":
                    rids = msg.robotIds or list(runtime.fleet.sessions.keys())
                    released = await runtime.fleet.release_group(client_id, rids)
                    if released:
                        await runtime.broadcast_control()
                    continue

                if msg.type == "group_cmd_vel":
                    rids = msg.robotIds or []
                    ok, reason = runtime.fleet.accept_group_cmd(
                        client_id, rids, msg.vx or 0.0, msg.vy or 0.0, msg.wz or 0.0
                    )
                    if not ok:
                        await ws.send_text(
                            json.dumps(
                                {
                                    "kind": "control_ack",
                                    "action": "group_cmd_vel",
                                    "ok": False,
                                    "message": reason,
                                }
                            )
                        )
                    continue

                session = runtime.fleet.get(msg.robotId)
                if session is None:
                    continue

                if msg.type == "nav_pulse":
                    if session.navigating and session.goal.owner == client_id:
                        session.goal.pulse = time.monotonic()
                elif msg.type == "demo_fault":
                    if (session.config.upstreamSource == "mock" and session.navigating
                            and session.goal.owner == client_id and msg.fault):
                        session.adapter.demo_fault = msg.fault
                        session.goal.status["injected"] = msg.fault
                elif msg.type == "navigate":
                    if not msg.robotId:
                        continue
                    if msg.points:
                        points = [point.model_dump() for point in msg.points]
                    elif msg.x is not None and msg.y is not None:
                        points = [dict(x=msg.x, y=msg.y)]
                    else:
                        continue
                    ok, reason = session.navigate(client_id, points, msg.speed,
                                                  msg.origin.model_dump() if msg.origin else None, msg.avoidance)
                    await ws.send_json({"kind": "control_ack", "action": "navigate",
                                        "robotId": msg.robotId, "ok": ok, "message": reason,
                                        "status": session.status_payload(client_id)})
                elif msg.type == "teleop_acquire":
                    error = session.drive_error()
                    ok, reason = (False, error) if error else session.guard.acquire(client_id)
                    await ws.send_text(
                        json.dumps(
                            {
                                "kind": "control_ack",
                                "robotId": session.config.id,
                                "action": "acquire",
                                "ok": ok,
                                "message": reason,
                                "status": session.status_payload(client_id),
                            }
                        )
                    )
                    if ok:
                        await runtime.broadcast_control(robot_id=session.config.id)
                elif msg.type == "teleop_release":
                    if session.guard.release(client_id):
                        await session.immediate_stop()
                        await runtime.broadcast_control(robot_id=session.config.id)
                elif msg.type == "cmd_vel":
                    scale = session.config.speedScale
                    ok, reason = session.guard.accept_cmd(
                        client_id,
                        (msg.vx or 0.0) * scale,
                        (msg.vy or 0.0) * scale,
                        (msg.wz or 0.0) * scale,
                    )
                    if not ok:
                        await ws.send_text(
                            json.dumps(
                                {
                                    "kind": "control_ack",
                                    "robotId": session.config.id,
                                    "action": "cmd_vel",
                                    "ok": False,
                                    "message": reason,
                                    "status": session.status_payload(client_id),
                                }
                            )
                        )
                elif msg.type == "halt":
                    session.guard.force_halt()
                    await session.immediate_stop()
                    await runtime.broadcast_control(
                        robot_id=session.config.id,
                        notice=f"已对 {session.config.name} 执行急停并锁定遥控",
                    )
        except WebSocketDisconnect:
            pass
        finally:
            runtime.clients.pop(client_id, None)
            released = await runtime.fleet.on_client_disconnect(client_id)
            if released:
                log.info("Client %s disconnected; stopped robots %s", client_id, released)
            await runtime.broadcast_control()

    return app


app = create_app()
