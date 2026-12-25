"""m3-ros-console 中转后端单元测试（遥测缓存、麦轮 Mock、控制权互斥与死手保护）。"""
from __future__ import annotations

import math
import sys
from pathlib import Path

from fastapi.testclient import TestClient

SERVER_ROOT = Path(__file__).resolve().parents[1]
if str(SERVER_ROOT) not in sys.path:
    sys.path.insert(0, str(SERVER_ROOT))

from app.adapters import MockCarAdapter  # noqa: E402
from app.main import create_app  # noqa: E402
from app.models import ConnectionConfig  # noqa: E402
from app.state import ControlGuard, TelemetryStore, VelocitySmoother  # noqa: E402


def test_telemetry_store_filters_micro_jitter_and_caps_trail() -> None:
    clock = [100.0]
    store = TelemetryStore(clock=lambda: clock[0], trail_maxlen=5)

    store.update_odom(x=0.0, y=0.0, yaw=0.0, vx=0.0, vy=0.0, wz=0.0)
    # 变化小于 1cm 应被过滤
    store.update_odom(x=0.004, y=0.003, yaw=0.0, vx=0.0, vy=0.0, wz=0.0)
    assert len(store.trail) == 1

    for idx in range(1, 10):
        store.update_odom(x=idx * 0.1, y=0.0, yaw=0.0, vx=0.2, vy=0.0, wz=0.0)
    assert len(store.trail) == 5
    assert store.distance > 0.85

    store.clear_trail()
    assert store.distance == 0.0
    assert len(store.trail) == 1

    # 超过 2 秒判离线
    clock[0] += 2.5
    assert store.is_online() is False


def test_control_guard_mutex_and_deadman_timeout() -> None:
    clock = [10.0]
    guard = ControlGuard(clock=lambda: clock[0], deadman_timeout_sec=0.5)

    ok1, _ = guard.acquire("c1")
    assert ok1 is True
    ok2, reason2 = guard.acquire("c2")
    assert ok2 is False
    assert "占用" in reason2

    ok_cmd, _ = guard.accept_cmd("c1", 0.5, 0.2, 0.0)
    assert ok_cmd is True
    assert guard.check_deadman() is False

    # 超过 500ms 未刷新控制包，触发死手保护
    clock[0] += 0.6
    assert guard.check_deadman() is True
    assert guard.last_cmd == (0.0, 0.0, 0.0)
    assert guard.deadman_triggered is True

    # 全局急停清空持有者
    guard.force_halt()
    assert guard.holder_id is None


def test_mock_car_mecanum_kinematics() -> None:
    store = TelemetryStore()
    adapter = MockCarAdapter(store, ConnectionConfig(upstreamSource="mock"))

    # 纯横移 +vy（朝左 y 正方向）
    adapter.target_vx = 0.0
    adapter.target_vy = 0.5
    adapter.target_wz = 0.0
    for _ in range(40):
        adapter.step(0.05)

    assert abs(adapter.x) < 1e-3
    assert adapter.y > 0.8

    # 旋转 90° 后再前进应沿 +Y 方向移动
    adapter.target_vy = 0.0
    adapter.yaw = math.pi / 2
    adapter.x = 0.0
    adapter.y = 0.0
    adapter.vx = 0.5
    adapter.vy = 0.0
    adapter.target_vx = 0.5
    adapter.step(0.1)
    assert abs(adapter.x) < 1e-3
    assert adapter.y > 0.04


def test_velocity_smoother_ramps_and_instant_resets() -> None:
    smoother = VelocitySmoother(linear_accel=2.0, linear_decel=4.0, angular_accel=4.0, angular_decel=8.0)

    # 50ms 步进，加速度 2.0 m/s^2 => 每步最大增量 0.1 m/s
    v1 = smoother.step((0.5, 0.0, 1.0), 0.05)
    assert math.isclose(v1[0], 0.1, rel_tol=1e-6)
    assert math.isclose(v1[2], 0.2, rel_tol=1e-6)

    for _ in range(10):
        smoother.step((0.5, 0.0, 1.0), 0.05)
    assert smoother.current == (0.5, 0.0, 1.0)

    # 松手减速更快：50ms 步进，减速度 4.0 m/s^2 => 每步减 0.2 m/s
    v_dec = smoother.step((0.0, 0.0, 0.0), 0.05)
    assert math.isclose(v_dec[0], 0.3, rel_tol=1e-6)
    assert math.isclose(v_dec[2], 0.6, rel_tol=1e-6)

    # 急停瞬间归零，不走斜坡
    smoother.reset_zero()
    assert smoother.current == (0.0, 0.0, 0.0)


def test_fastapi_endpoints_and_websocket_multi_client_lease() -> None:
    app = create_app(ConnectionConfig(upstreamSource="mock"))
    with TestClient(app) as client:
        health = client.get("/api/health").json()
        assert health["ok"] is True
        assert health["robotCount"] == 1
        assert health["settings"]["cmdLoopHz"] == 100

        # 动态添加第二辆小车并切换控制频率
        added = client.post(
            "/api/fleet/robots",
            json={
                "name": "M3-02",
                "color": "#F0A43A",
                "upstreamSource": "mock",
                "carHost": "192.168.137.56",
                "offsetX": 1.0,
                "offsetY": 0.5,
            },
        ).json()
        assert added["ok"] is True
        robot2_id = added["robot"]["config"]["id"]

        hz_res = client.post("/api/fleet/settings", json={"cmdLoopHz": 50}).json()
        assert hz_res["settings"]["cmdLoopHz"] == 50

        with client.websocket_connect("/ws") as ws1, client.websocket_connect("/ws") as ws2:
            welcome1 = ws1.receive_json()
            welcome2 = ws2.receive_json()
            assert welcome1["kind"] == "welcome"
            assert welcome2["kind"] == "welcome"
            assert robot2_id in welcome1["robots"]

            ws1.send_json({"type": "teleop_acquire", "robotId": "m3-01"})
            ack1 = None
            for _ in range(5):
                msg = ws1.receive_json()
                if msg.get("kind") == "control_ack":
                    ack1 = msg
                    break
            assert ack1 is not None and ack1["ok"] is True

            # 第二个窗口抢占同一辆车应被拒绝
            ws2.send_json({"type": "teleop_acquire", "robotId": "m3-01"})
            ack2 = None
            for _ in range(5):
                msg = ws2.receive_json()
                if msg.get("kind") == "control_ack":
                    ack2 = msg
                    break
            assert ack2 is not None and ack2["ok"] is False

            # 但第二个窗口可以正常解锁另一辆车 M3-02
            ws2.send_json({"type": "teleop_acquire", "robotId": robot2_id})
            ack3 = None
            for _ in range(5):
                msg = ws2.receive_json()
                if msg.get("kind") == "control_ack":
                    ack3 = msg
                    break
            assert ack3 is not None and ack3["ok"] is True

            # 全车急停 ALL STOP 立即清空全部车辆控制权
            halt_res = client.post("/api/fleet/halt").json()
            assert halt_res["ok"] is True
            assert app.state.runtime.fleet.get("m3-01").guard.holder_id is None
            assert app.state.runtime.fleet.get(robot2_id).guard.holder_id is None

        # 删除第二辆小车
        del_res = client.delete(f"/api/fleet/robots/{robot2_id}").json()
        assert del_res["ok"] is True
        assert client.get("/api/health").json()["robotCount"] == 1


def test_group_teleop_atomic_lock_and_sync_mission() -> None:
    app = create_app(ConnectionConfig(upstreamSource="mock"))
    with TestClient(app) as client:
        r2 = client.post(
            "/api/fleet/robots",
            json={
                "name": "M3-02",
                "color": "#F0A43A",
                "upstreamSource": "mock",
                "carHost": "192.168.137.56",
                "speedScale": 1.2,
            },
        ).json()["robot"]["config"]["id"]

        with client.websocket_connect("/ws") as ws1, client.websocket_connect("/ws") as ws2:
            ws1.receive_json()
            ws2.receive_json()

            # ws2 先单独占住 m3-01，ws1 申请编组 [m3-01, r2] 应被原子拒绝
            ws2.send_json({"type": "teleop_acquire", "robotId": "m3-01"})
            for _ in range(5):
                if ws2.receive_json().get("kind") == "control_ack":
                    break

            ws1.send_json({"type": "group_acquire", "robotIds": ["m3-01", r2]})
            ack_fail = None
            for _ in range(5):
                msg = ws1.receive_json()
                if msg.get("kind") == "control_ack":
                    ack_fail = msg
                    break
            assert ack_fail is not None and ack_fail["ok"] is False
            # 原子拒绝：r2 也不应被锁住
            assert app.state.runtime.fleet.get(r2).guard.holder_id is None

            # ws2 释放后，ws1 编组申请成功并按各自 speedScale 写入速度
            ws2.send_json({"type": "teleop_release", "robotId": "m3-01"})
            ws1.send_json({"type": "group_acquire", "robotIds": ["m3-01", r2]})
            ack_ok = None
            for _ in range(8):
                msg = ws1.receive_json()
                if msg.get("kind") == "control_ack" and msg.get("action") == "group_acquire":
                    ack_ok = msg
                    break
            assert ack_ok is not None and ack_ok["ok"] is True

            ws1.send_json({"type": "group_cmd_vel", "robotIds": ["m3-01", r2], "vx": 0.5, "vy": 0.0, "wz": 0.0})
            # 释放编组后再测试「一起出发」同步任务
            ws1.send_json({"type": "group_release", "robotIds": ["m3-01", r2]})

        # 启动双车同步发车任务
        start_res = client.post(
            "/api/fleet/mission/start",
            json={
                "robotIds": ["m3-01", r2],
                "vx": 0.35,
                "vy": 0.0,
                "wz": 0.0,
                "durationSec": 2.0,
                "distanceM": 1.5,
            },
        )
        assert start_res.status_code == 200
        body = start_res.json()
        assert body["ok"] is True
        assert body["mission"]["active"] is True
        assert set(body["mission"]["robotIds"]) == {"m3-01", r2}

        # 中途全车急停应立即中止任务并释放任务锁
        client.post("/api/fleet/halt")
        mission_after = client.get("/api/fleet/mission").json()["mission"]
        assert mission_after["active"] is False
        assert app.state.runtime.fleet.get("m3-01").guard.holder_id is None
        assert app.state.runtime.fleet.get(r2).guard.holder_id is None



def test_upload_gaps_duplicates_late_and_restart():
    from app.upload import UploadStats

    stats = UploadStats()
    assert stats.record(10, 10.015, 8)
    assert stats.record(11, 11.025, 11)
    assert stats.snapshot()["lossPct"] == 50
    assert stats.snapshot()["meanMs"] == 20
    assert not stats.record(10.5, 11.1, 9)
    assert not stats.record(10.5, 11.2, 9)
    assert stats.snapshot()["lossPct"] == 25
    assert stats.snapshot()["latencyMs"] == 25
    assert stats.record(12, 11.9, 1)
    assert stats.snapshot()["expected"] == 1
    assert stats.snapshot()["latencyMs"] is None
    assert stats.snapshot()["warning"]


def test_shared_udp_rejects_unknown_car_and_stale_pose():
    import json
    from app.fleet import SharedUdpAdapter, SharedUdpHub
    from app.models import RobotConfig

    hub = SharedUdpHub()
    store = TelemetryStore()
    cfg = RobotConfig(id="a", name="A", upstreamSource="udp_bridge")
    hub._receivers[9000] = {"a": SharedUdpAdapter("a", hub, store, cfg)}

    def send(car, seq, age):
        packet = dict(type="car_state", car_id=car, seq=seq, t=100 + seq,
                      pose=dict(x=seq, y=0), pose_age=age)
        hub.dispatch(9000, json.dumps(packet).encode(), (cfg.carHost, 9001))

    send("b", 1, 0)
    assert store.odom_at is None
    send("a", 2, 0)
    send("a", 4, 1)
    assert store.odom["x"] == 2
    assert store.upload.snapshot()["lost"] == 1
    send("a", 3, 0)
    assert store.odom["x"] == 2
    assert store.upload.snapshot()["lost"] == 0


def test_ros_fixed_odometry_ignores_interleaved_and_fallback_frames():
    from app.adapters import RosbridgeUpstreamAdapter
    from app.models import RobotConfig

    clock = [10.0]
    for source in ("odom_raw", "odom"):
        store = TelemetryStore(clock=lambda: clock[0])
        cfg = RobotConfig(id="test", name="test", upstreamSource="rosbridge", odomSource=source)
        ros = RosbridgeUpstreamAdapter(store, cfg.to_connection_config())
        for i in range(21):
            clock[0] += .1
            if i % 5 == 0:
                ros._handle_publish("/odom", dict(pose=dict(pose=dict(position=dict(x=0, y=0)))))
            ros._handle_publish("/odom_raw", dict(pose=dict(pose=dict(position=dict(x=7, y=0)))))
            if source == "odom_raw":
                assert store.odom_at == clock[0]
        assert store.odom["source"] == source
        last = store.odom_at
        clock[0] += 2
        other = "/odom" if source == "odom_raw" else "/odom_raw"
        ros._handle_publish(other, dict(pose=dict(pose=dict(position=dict(x=99, y=0)))))
        assert store.odom_at == last and store.odom["x"] != 99


def test_ros_auto_locks_first_valid_frame():
    from app.adapters import RosbridgeUpstreamAdapter

    store = TelemetryStore()
    ros = RosbridgeUpstreamAdapter(store, ConnectionConfig(upstreamSource="rosbridge"))
    ros._handle_publish("/odom", dict(pose=dict(pose=dict(position=dict(x=math.nan, y=0)))))
    ros._handle_publish("/odom_raw", dict(pose=dict(pose=dict(position=dict(x=7, y=0)))))
    ros._handle_publish("/odom", dict(pose=dict(pose=dict(position=dict(x=0, y=0)))))
    assert store.odom["source"] == "odom_raw" and store.odom["x"] == 7


def test_ros_stamp_without_sequence():
    from app.adapters import RosbridgeUpstreamAdapter

    store = TelemetryStore()
    ros = RosbridgeUpstreamAdapter(store, ConnectionConfig(upstreamSource="rosbridge"))
    ros._handle_publish("/odom", {"header": {"stamp": {"sec": 30, "nanosec": 500000000}},
                                  "pose": {"pose": {"position": {"x": 1, "y": 0}}}}, 30.52)
    assert store.upload.snapshot()["latencyMs"] == 20
    assert store.upload.snapshot()["lossPct"] is None


def test_udp_control_uses_vehicle_address_behind_docker():
    import asyncio
    from unittest.mock import Mock
    from app.fleet import SharedUdpAdapter, SharedUdpHub
    from app.models import RobotConfig

    cfg = RobotConfig(id="a", name="A", upstreamSource="udp_bridge",
                      carHost="192.0.2.20", carCmdPort=9001)
    hub = SharedUdpHub()
    hub.send_udp = Mock()
    adapter = SharedUdpAdapter("a", hub, TelemetryStore(), cfg)
    adapter.ingest_packet({"cmd_port": 9999}, ("172.18.0.1", 54321))
    asyncio.run(adapter.send_cmd_vel(0, 0, 0))
    assert hub.send_udp.call_args.args[1] == (cfg.carHost, 9001)


def test_map_rotation_and_navigation_watchdog():
    from app.models import RobotConfig
    from app.navigation import PointGoal

    cfg = RobotConfig(id="a", name="A", offsetX=1, offsetY=2, offsetYawDeg=90)
    goal = PointGoal("client", [dict(x=1, y=3)], cfg, 0)
    pose = dict(x=0, y=0, yaw=math.pi / 2, vx=0, vy=0, wz=0)
    vx, vy, wz = goal.step(pose, 0)
    assert abs(vx) < 1e-6 and vy < 0 and wz == 0
    assert goal.step(pose, 0.51) == (0, 0, 0)
    assert not goal.status["active"]


def test_translate_through_waypoints_without_turning():
    from app.models import RobotConfig
    from app.navigation import PointGoal

    cfg = RobotConfig(id="a", name="A")
    points = [dict(x=0, y=0.6), dict(x=-0.6, y=0.6), dict(x=-0.6, y=-0.4)]
    goal = PointGoal("client", points, cfg, 0)
    car = MockCarAdapter(TelemetryStore(), ConnectionConfig())
    smoother = VelocitySmoother()
    visited = []
    car.yaw = 0.4
    for i in range(1000):
        car.step(0.05)
        goal.pulse = i * 0.05
        previous = goal.index
        cmd = goal.step(car.store.odom, goal.pulse)
        if goal.index != previous:
            visited.append(previous)
            assert math.dist((car.x, car.y), goal.route[previous]) <= 0.05
            assert math.hypot(*cmd[:2]) > 0
        car.target_vx, car.target_vy, car.target_wz = smoother.step(cmd, 0.05)
        assert car.target_wz == 0 and math.isclose(car.yaw, 0.4)
        if not goal.status["active"]:
            break
    assert visited == [0, 1]
    assert goal.status["message"] == "已到达并停车"
    assert math.dist((car.x, car.y), goal.route[-1]) <= 0.05
    assert cmd == (0, 0, 0)


def test_navigation_arrival_exclusion_and_disconnect():
    import time

    app = create_app(ConnectionConfig(upstreamSource="mock"))
    with TestClient(app) as client:
        session = app.state.runtime.fleet.get("m3-01")
        with client.websocket_connect("/ws") as ws:
            ws.send_json(dict(type="navigate", robotId="m3-01", points=[dict(x=0.07, y=0), dict(x=0.14, y=0.08)]))
            deadline = time.monotonic() + 6
            while time.monotonic() < deadline:
                ws.send_json(dict(type="nav_pulse", robotId="m3-01"))
                time.sleep(0.08)
                if session.goal and not session.navigating:
                    break
            assert session.goal.status["message"] == "已到达并停车"
            assert math.dist((session.adapter.x, session.adapter.y), (0.14, 0.08)) <= 0.05
            assert session.guard.holder_id is None
            assert session.adapter.target_vx == session.adapter.target_vy == 0
            ws.send_json(dict(type="navigate", robotId="m3-01", x=1, y=1))
            time.sleep(0.2)
            assert session.navigating
            assert not session.guard.acquire("other")[0]
        time.sleep(0.2)
        assert not session.navigating
        assert session.guard.holder_id is None
        assert session.adapter.target_vx == session.adapter.target_vy == 0



def test_timed_plan_measurements_and_speed_limit():
    from app.navigation import PointGoal
    from app.models import RobotConfig

    config = RobotConfig(id="a", name="a", offsetX=2, offsetY=1, offsetYawDeg=90)
    points = [dict(x=2, y=1.2), dict(x=2.2, y=1.2)]
    pose = dict(x=0, y=0, yaw=0, vx=0, vy=0, wz=0)
    for speed in (0.10, 0.20):
        g = PointGoal("a", points, config, 0, speed)
        assert math.isclose(math.hypot(*g.step(pose, 0)[:2]), speed)
        assert g.status["schedule"] == [0.2 / speed, 0.4 / speed]
        g.step(pose, 0.4, 0.3)
        g.step(pose, 0.45, 0.3)
        assert g.status["samples"] == 2
        assert math.isclose(g.status["deviation"], speed * 0.3)
        g.pulse = 0.2 / speed + 0.1
        g.step(dict(pose, x=0.18), g.pulse)
        assert g.status["arrivals"][0]["delay"] == 0.1
        assert g.status["arrivals"][0]["error"] == 0.02
        assert math.isclose(g.status["planned"]["x"], 2 + speed * 0.1)
    replay = PointGoal("a", points, config, 0, 0.2, dict(x=3, y=1))
    assert replay.step(pose, 0) == (0, 0, 0)
    assert not replay.status["active"]


def test_mock_faults_stop_and_unlock():
    import time
    for fault, reason in [("jump", "跳变"), ("blocked", "未接近"), ("stale", "超时")]:
        app = create_app(ConnectionConfig(upstreamSource="mock"))
        with TestClient(app) as client, client.websocket_connect("/ws") as ws:
            session = app.state.runtime.fleet.get("m3-01")
            ws.send_json(dict(type="navigate", robotId="m3-01", x=2, y=0, speed=0.12))
            time.sleep(0.18)
            ws.send_json(dict(type="demo_fault", robotId="m3-01", fault=fault))
            deadline = time.monotonic() + 5
            while session.navigating and time.monotonic() < deadline:
                ws.send_json(dict(type="nav_pulse", robotId="m3-01"))
                time.sleep(0.075)
            assert session.goal.status["outcome"] == "fault"
            assert reason in session.goal.status["message"]
            assert session.goal.status["speed"] == 0.12
            assert session.guard.holder_id is None
            assert session.adapter.target_vx == session.adapter.target_vy == 0
            assert session.adapter.demo_fault is None


def test_rosbridge_short_gap_brakes_and_recovers_only_on_fresh_frames():
    from app.navigation import PointGoal
    from app.models import RobotConfig
    pose = dict(source="odom_raw", x=0, y=0, yaw=0, vx=0, vy=0, wz=0)
    zero = (0, 0, 0)
    for case in ("recover", "stale", "heartbeat", "jump", "source"):
        goal = PointGoal("a", [dict(x=1, y=0)], RobotConfig(id="a", name="a"), 0)
        step = goal.rosbridge_step
        assert step(pose, 0, 0, 500)[0] > 0
        step(pose, 0.2, 0.2, 500)
        assert step(pose, 0.35, 0.2, 500) == zero and goal.odom_hold
        assert step(pose, 0.413, 0.413, 500.096) == zero
        assert step(pose, 0.43, 0.43, 500.4) == zero
        if case != "heartbeat":
            goal.pulse = 0.45
        if case == "recover":
            assert step(pose, 0.47, 0.43, 500.4) == zero
            assert step(pose, 0.53, 0.53, 500.5)[0] > 0
            assert not goal.odom_hold and goal.status["active"]
            continue
        if case == "stale":
            assert step(pose, 0.55, 0.55, 500.4) == zero
            assert step(pose, 0.8, 0.8, 500.8) == zero
        elif case == "heartbeat":
            assert step(pose, 0.51, 0.51, 500.5) == zero
        elif case == "source":
            assert step(dict(pose, source="odom"), 0.51, 0.51, 500.5) == zero
        else:
            assert step(dict(pose, x=0.25), 0.51, 0.51, 500.5) == zero
        assert goal.status["outcome"] == "fault"


def test_calibrate_stopped_robot_only():
    import time
    from app.navigation import PointGoal
    app = create_app(ConnectionConfig(upstreamSource="mock"))
    with TestClient(app) as client:
        session = app.state.runtime.fleet.get("m3-01")
        path = "/api/fleet/robots/m3-01/pose"
        target = dict(x=1, y=-2, yawDeg=90)
        assert client.post(path, json=target).status_code == 409
        time.sleep(0.8)
        assert client.post(path, json=target).status_code == 200
        pose = session.store.odom
        goal = PointGoal("a", [dict(x=1, y=-1)], session.config, 0)
        cmd = goal.step(pose, 0)
        assert math.isclose(cmd[0], 0.25) and abs(cmd[1]) < 1e-6
        assert session.guard.acquire("other")[0]
        assert client.post(path, json=target).status_code == 409
        session.guard.release("other")
        session.store.update_odom(x=0, y=0, yaw=0, vx=0, vy=0, wz=1)
        assert client.post(path, json=target).status_code == 409
        assert client.post(path, json=dict(target, x=999999)).status_code == 422


def test_jetson_mjpeg_shared_stream():
    import asyncio
    import io
    import threading
    from types import SimpleNamespace
    from PIL import Image
    from app.camera import CameraFeed, frames
    from car_bridge.jetson_mjpeg import Frames, Stream, ThreadingHTTPServer, encode

    msg = SimpleNamespace(encoding='bgr8', step=4, width=1, height=2, data=bytes([0, 0, 255, 0] * 2))
    jpg = encode(msg, 640, 480, 60)
    assert Image.open(io.BytesIO(jpg)).getpixel((0, 1))[0] > 240
    server = ThreadingHTTPServer(('127.0.0.1', 0), Stream)
    server.frames = Frames()
    threading.Thread(target=server.serve_forever, daemon=True).start()

    async def check():
        store = TelemetryStore()
        feed = CameraFeed(f'http://127.0.0.1:{server.server_port}/stream.mjpg', store)
        await feed.toggle(True, 'a')
        await feed.toggle(True, 'b')
        try:
            while not server.frames.viewers:
                await asyncio.sleep(0.01)
            server.frames.publish(jpg)
            while feed.frame is None:
                await asyncio.sleep(0.01)
            assert feed.frame == jpg and store.camera['format'] == 'MJPEG'
            assert store.rx_count == 0 and server.frames.viewers == 1
            token = store.camera['src']
            stream = feed.stream()
            part = await stream.__anext__()
            await feed.toggle(False, 'a')
            server.frames.publish(bytes(bytearray(jpg)))
            assert await stream.__anext__() == part
            assert store.camera['src'] == token

            async def fragmented():
                for byte in part:
                    yield bytes([byte])
                yield part + part

            parsed = frames(fragmented())
            for _ in range(3):
                assert await parsed.__anext__() == jpg
            await feed.toggle(False, 'b')
            assert feed.frame is None and store.camera['src'] is None
            assert await anext(stream, None) is None
        finally:
            await feed.stop()

    try:
        asyncio.run(asyncio.wait_for(check(), 5))
    finally:
        server.shutdown()
        server.server_close()


def test_mjpeg_rejects_oversize_and_truncated_frames():
    import asyncio
    import pytest
    from app.camera import CRLF, frames

    async def chunk(size):
        yield CRLF.join([b'--frame', b'Content-Type: image/jpeg', b'Content-Length: %d' % size, b'', b''])

    async def check():
        with pytest.raises(ValueError):
            await anext(frames(chunk(4000001)))
        with pytest.raises(EOFError):
            await anext(frames(chunk(1000)))

    asyncio.run(check())
