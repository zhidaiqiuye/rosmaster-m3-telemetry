"""激光雷达避障自主导航单元测试（直达、正面绕障、被困停机、雷达超时保护与 REST API）。"""
from __future__ import annotations

import asyncio
import math
import sys
from pathlib import Path

from fastapi.testclient import TestClient

SERVER_ROOT = Path(__file__).resolve().parents[1]
if str(SERVER_ROOT) not in sys.path:
    sys.path.insert(0, str(SERVER_ROOT))

from app.adapters import EKF_ODOM_HOLD_SEC, MockCarAdapter, RosbridgeUpstreamAdapter  # noqa: E402
from app.main import create_app  # noqa: E402
from app.models import ConnectionConfig, NavGoalRequest  # noqa: E402
from app.navigator import LidarNavigator, downsample_laser_ranges  # noqa: E402
from app.state import TelemetryStore  # noqa: E402


def _simulate_nav(
    adapter: MockCarAdapter,
    nav: LidarNavigator,
    clock: list[float],
    *,
    max_steps: int = 500,
    dt: float = 0.05,
) -> tuple[bool, bool, float]:
    """闭环运行 MockCarAdapter + LidarNavigator，返回 (是否到达, 是否触发绕障, 最小障碍心距)。"""
    saw_avoiding = False
    min_obs_clearance = float("inf")
    for _ in range(max_steps):
        clock[0] += dt
        adapter.step(dt)
        for obs in adapter.obstacles:
            clearance = math.hypot(adapter.x - obs["x"], adapter.y - obs["y"]) - obs["radius"]
            if clearance < min_obs_clearance:
                min_obs_clearance = clearance

        res = nav.compute_cmd(
            odom=adapter.store.odom,
            lidar=adapter.store.lidar,
            lidar_age_sec=adapter.store.lidar_age_sec(),
        )
        if nav.state == "avoiding":
            saw_avoiding = True
        adapter.target_vx = res.vx
        adapter.target_vy = res.vy
        adapter.target_wz = res.wz
        if res.finished:
            break
    return nav.state == "reached", saw_avoiding, min_obs_clearance


def test_downsample_laser_ranges_picks_min_per_sector() -> None:
    ranges = [float("inf"), 0.01, 1.2, 0.8, 15.0, float("nan")]
    sectors, min_r, r_max = downsample_laser_ranges(
        ranges=ranges,
        angle_min=-math.pi,
        angle_increment=math.pi / 3,
        range_min=0.05,
        range_max=10.0,
        num_sectors=72,
    )
    assert len(sectors) == 72
    assert min_r == 0.8
    assert r_max == 10.0


def test_navigator_reaches_goal_in_open_space() -> None:
    clock = [100.0]
    store = TelemetryStore(clock=lambda: clock[0])
    adapter = MockCarAdapter(store, ConnectionConfig(upstreamSource="mock"))
    adapter.clear_obstacles()

    nav = LidarNavigator(clock=lambda: clock[0])
    nav.start(NavGoalRequest(x=1.8, y=0.6, maxSpeed=0.4, safetyDist=0.45, avoidObstacles=True))

    reached, _, _ = _simulate_nav(adapter, nav, clock, max_steps=300)
    assert reached is True
    assert math.hypot(adapter.x - 1.8, adapter.y - 0.6) <= 0.10


def test_navigator_avoids_frontal_obstacle_and_reaches_goal() -> None:
    clock = [100.0]
    store = TelemetryStore(clock=lambda: clock[0])
    adapter = MockCarAdapter(store, ConnectionConfig(upstreamSource="mock"))
    adapter.clear_obstacles()
    # 正前方 1.2m 处放置半径 0.28m 的障碍物，目标在障碍物正后方 2.6m
    adapter.add_obstacle(1.2, 0.0, 0.28)

    nav = LidarNavigator(clock=lambda: clock[0])
    nav.start(NavGoalRequest(x=2.6, y=0.0, maxSpeed=0.35, safetyDist=0.45, avoidObstacles=True))

    reached, saw_avoiding, min_clearance = _simulate_nav(adapter, nav, clock, max_steps=500)
    assert saw_avoiding is True, "应触发雷达绕障状态"
    assert min_clearance > 0.20, f"小车与障碍物边缘间距过小: {min_clearance:.3f}m"
    assert reached is True, f"最终状态应为 reached，实际为 {nav.state}: {nav.message}"
    assert math.hypot(adapter.x - 2.6, adapter.y - 0.0) <= 0.10


def test_navigator_stops_when_lidar_stale() -> None:
    clock = [100.0]
    store = TelemetryStore(clock=lambda: clock[0])
    store.update_odom(x=0.0, y=0.0, yaw=0.0, vx=0.0, vy=0.0, wz=0.0)
    store.update_lidar(sectors=[None] * 72)

    nav = LidarNavigator(clock=lambda: clock[0])
    nav.start(NavGoalRequest(x=2.0, y=0.0, avoidObstacles=True))

    clock[0] += 1.5  # 超过 1s 未更新雷达
    res = nav.compute_cmd(
        odom=store.odom, lidar=store.lidar, lidar_age_sec=store.lidar_age_sec()
    )
    assert res.finished is True
    assert nav.state == "lidar_stale"
    assert (res.vx, res.vy, res.wz) == (0.0, 0.0, 0.0)


def test_navigator_blocks_when_surrounded() -> None:
    clock = [100.0]
    store = TelemetryStore(clock=lambda: clock[0])
    store.update_odom(x=0.0, y=0.0, yaw=0.0, vx=0.0, vy=0.0, wz=0.0)
    # 360° 全方向均在 0.22m 处有近距障碍
    store.update_lidar(sectors=[0.22] * 72, min_range=0.22)

    nav = LidarNavigator(clock=lambda: clock[0])
    nav.start(NavGoalRequest(x=2.0, y=0.0, safetyDist=0.45, avoidObstacles=True))

    res = nav.compute_cmd(
        odom=store.odom, lidar=store.lidar, lidar_age_sec=store.lidar_age_sec()
    )
    assert res.finished is True
    assert nav.state == "blocked"
    assert (res.vx, res.vy, res.wz) == (0.0, 0.0, 0.0)


def test_navigation_rest_api_and_halt_interrupt() -> None:
    app = create_app(ConnectionConfig(upstreamSource="mock"))
    with TestClient(app) as client:
        # 启动导航
        resp = client.post(
            "/api/fleet/robots/m3-01/navigate",
            json={"x": 2.5, "y": 0.0, "maxSpeed": 0.3, "safetyDist": 0.45, "avoidObstacles": True},
        )
        assert resp.status_code == 200
        body = resp.json()
        assert body["ok"] is True
        assert body["navigation"]["active"] is True

        # 添加/清空模拟障碍物
        obs_resp = client.post(
            "/api/fleet/robots/m3-01/mock-obstacles",
            json={"x": 1.0, "y": 0.8, "radius": 0.25},
        )
        assert obs_resp.status_code == 200
        assert len(obs_resp.json()["obstacles"]) >= 3

        # 急停应立即中止导航
        halt_resp = client.post("/api/fleet/robots/m3-01/halt")
        assert halt_resp.status_code == 200

        fleet = client.get("/api/fleet").json()
        nav_state = fleet["robots"]["m3-01"]["status"]["navigation"]
        assert nav_state["active"] is False

        del_resp = client.delete("/api/fleet/robots/m3-01/mock-obstacles")
        assert del_resp.status_code == 200
        assert del_resp.json()["obstacles"] == []


def test_nav2_mode_goal_plan_monitor_and_cancel() -> None:
    app = create_app(ConnectionConfig(upstreamSource="mock"))
    with TestClient(app) as client:
        resp = client.post(
            "/api/fleet/robots/m3-01/navigate",
            json={"mode": "nav2", "frameId": "map", "x": 2.4, "y": 0.2, "yawDeg": 30},
        )
        assert resp.status_code == 200
        body = resp.json()
        assert body["navigation"]["active"] is True
        assert body["navigation"]["mode"] == "nav2"

        # Mock Nav2 应生成绕障规划路径 /plan
        fleet = client.get("/api/fleet").json()
        plan = fleet["robots"]["m3-01"]["data"]["plan"]
        assert len(plan) >= 10

        # 取消 Nav2 应清除 /plan 并重置状态
        cancel_resp = client.post("/api/fleet/robots/m3-01/navigate/cancel")
        assert cancel_resp.status_code == 200
        assert cancel_resp.json()["navigation"]["active"] is False

        fleet_after = client.get("/api/fleet").json()
        assert fleet_after["robots"]["m3-01"]["data"]["plan"] == []


def _odom_msg(x: float, y: float) -> dict:
    return {
        "pose": {
            "pose": {
                "position": {"x": x, "y": y, "z": 0.0},
                "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
            }
        },
        "twist": {
            "twist": {
                "linear": {"x": 0.0, "y": 0.0, "z": 0.0},
                "angular": {"x": 0.0, "y": 0.0, "z": 0.0},
            }
        },
    }


def test_rosbridge_pose_source_lock_and_hold_window() -> None:
    # 1. 锁定 odom：忽略 /odom_raw
    s1 = TelemetryStore()
    a1 = RosbridgeUpstreamAdapter(s1, ConnectionConfig(upstreamSource="rosbridge", poseSource="odom"))
    a1._handle_publish("/odom_raw", _odom_msg(9.9, 9.9))
    assert s1.odom["x"] is None
    a1._handle_publish("/odom", _odom_msg(1.2, 0.3))
    assert s1.odom["x"] == 1.2 and s1.odom["source"] == "odom"

    # 2. 锁定 odom_raw：忽略 /odom
    s2 = TelemetryStore()
    a2 = RosbridgeUpstreamAdapter(
        s2, ConnectionConfig(upstreamSource="rosbridge", poseSource="odom_raw")
    )
    a2._handle_publish("/odom", _odom_msg(5.5, 5.5))
    assert s2.odom["x"] is None
    a2._handle_publish("/odom_raw", _odom_msg(0.4, 0.2))
    assert s2.odom["x"] == 0.4 and s2.odom["source"] == "odom_raw"

    # 3. auto 模式：/odom 活跃保持 5s 内不会因短时抖动回退到 /odom_raw
    s3 = TelemetryStore()
    a3 = RosbridgeUpstreamAdapter(s3, ConnectionConfig(upstreamSource="rosbridge", poseSource="auto"))
    a3._handle_publish("/odom", _odom_msg(1.0, 0.0))
    # 模拟 /odom 抖动 2.5s（仍小于 5.0s 保持窗口）
    a3._last_ekf_odom -= 2.5
    a3._handle_publish("/odom_raw", _odom_msg(0.0, 0.5))
    assert s3.odom["x"] == 1.0 and s3.odom["source"] == "odom"

    # 超过 5.0s 保持窗口后才允许回退到 /odom_raw
    a3._last_ekf_odom -= EKF_ODOM_HOLD_SEC
    a3._handle_publish("/odom_raw", _odom_msg(0.0, 0.5))
    assert s3.odom["x"] == 0.0 and s3.odom["source"] == "odom_raw"


def test_rosbridge_cmd_vel_and_odom_conflict_detection() -> None:
    store = TelemetryStore()
    adapter = RosbridgeUpstreamAdapter(
        store, ConnectionConfig(upstreamSource="rosbridge", poseSource="odom")
    )

    # 1. 常规桥接 + Nav2 节点不应触发假冲突，且应识别 nav2_ready=True
    asyncio.run(
        adapter._handle_service_response(
            {
                "result": True,
                "id": "check_cmd_vel_pubs",
                "values": {
                    "publishers": [
                        "/rosbridge_websocket",
                        "/m3_console_bridge",
                        "/velocity_smoother",
                        "/behavior_server",
                    ]
                },
            }
        )
    )
    assert adapter.nav2_ready is True
    assert adapter.cmd_vel_conflict is False
    assert adapter.cmd_vel_other_publishers == []

    # 1b. /joy_ctrl 会以 ~18Hz 广播零速抢占控制权，必须准确报冲突
    asyncio.run(
        adapter._handle_service_response(
            {
                "result": True,
                "id": "check_cmd_vel_pubs",
                "values": {"publishers": ["/rosbridge_websocket", "/joy_ctrl"]},
            }
        )
    )
    assert adapter.cmd_vel_conflict is True
    assert adapter.cmd_vel_other_publishers == ["/joy_ctrl"]

    # 2. 出现未知发布者时应准确标记 cmd_vel_conflict=True
    asyncio.run(
        adapter._handle_service_response(
            {
                "result": True,
                "id": "check_cmd_vel_pubs",
                "values": {"publishers": ["/rosbridge_websocket", "/other_car_teleop"]},
            }
        )
    )
    assert adapter.cmd_vel_conflict is True
    assert adapter.cmd_vel_other_publishers == ["/other_car_teleop"]

    # 3. /odom 发布者冲突检测
    asyncio.run(
        adapter._handle_service_response(
            {
                "result": True,
                "id": "check_odom_pubs",
                "values": {"publishers": ["/ekf_node", "/other_ekf_node"]},
            }
        )
    )
    assert adapter.odom_conflict is True
    assert adapter.odom_publishers == ["/ekf_node", "/other_ekf_node"]

    asyncio.run(
        adapter._handle_service_response(
            {
                "result": True,
                "id": "check_odom_pubs",
                "values": {"publishers": ["/ekf_node"]},
            }
        )
    )
    assert adapter.odom_conflict is False
    assert adapter.odom_publishers == ["/ekf_node"]


def test_nav2_action_status_parsing_and_monitor_completion() -> None:
    clock = [100.0]
    store = TelemetryStore(clock=lambda: clock[0])
    adapter = RosbridgeUpstreamAdapter(
        store, ConnectionConfig(upstreamSource="rosbridge", poseSource="odom")
    )

    # 1. 解析旧的已完成 goal status（作为 baseline）
    adapter._handle_publish(
        "/navigate_to_pose/_action/status",
        {
            "status_list": [
                {
                    "goal_info": {"goal_id": {"uuid": [1, 2, 3, 4]}},
                    "status": 4,
                }
            ]
        },
    )
    assert store.nav2_action["goalId"] == "1,2,3,4"
    assert store.nav2_action["status"] == 4

    nav = LidarNavigator(clock=lambda: clock[0])
    nav.start(
        NavGoalRequest(mode="nav2", frameId="map", x=2.0, y=0.0),
        baseline_nav2_goal_id=store.nav2_action["goalId"],
    )

    # 刚下发 0.1s 内应忽略旧的 baseline SUCCEEDED 状态
    clock[0] += 0.1
    res = nav.monitor_nav2(
        odom={"x": 0.0, "y": 0.0},
        lidar={"minRange": 1.5},
        nav2_action=store.nav2_action,
    )
    assert res.finished is False
    assert nav.state == "navigating"

    # 新的 goalId 上报 status=4 (SUCCEEDED) -> 立即判定 reached 并包含耗时
    clock[0] += 3.4
    adapter._handle_publish(
        "/navigate_to_pose/_action/status",
        {
            "status_list": [
                {
                    "goal_info": {"goal_id": {"uuid": [5, 6, 7, 8]}},
                    "status": 4,
                }
            ]
        },
    )
    res2 = nav.monitor_nav2(
        odom={"x": 1.86, "y": 0.0},
        lidar={"minRange": 1.5},
        nav2_action=store.nav2_action,
    )
    assert res2.finished is True
    assert nav.state == "reached"
    assert "耗时" in nav.message

    # 新的 goalId 上报 status=6 (ABORTED) -> 判定 blocked
    nav.start(
        NavGoalRequest(mode="nav2", frameId="map", x=3.0, y=0.0),
        baseline_nav2_goal_id=store.nav2_action["goalId"],
    )
    clock[0] += 1.0
    adapter._handle_publish(
        "/navigate_to_pose/_action/status",
        {
            "status_list": [
                {
                    "goal_info": {"goal_id": {"uuid": [9, 9, 9, 9]}},
                    "status": 6,
                }
            ]
        },
    )
    res3 = nav.monitor_nav2(
        odom={"x": 1.0, "y": 0.0},
        lidar={"minRange": 0.3},
        nav2_action=store.nav2_action,
    )
    assert res3.finished is True
    assert nav.state == "blocked"

    # 无 action status 时的距离兜底阈值应覆盖 Nav2 0.15m 容差（0.14m <= 0.18m）
    nav.start(NavGoalRequest(mode="nav2", frameId="map", x=1.0, y=0.0, goalTolerance=0.08))
    clock[0] += 2.0
    res4 = nav.monitor_nav2(odom={"x": 0.86, "y": 0.0}, lidar={"minRange": 1.2})
    assert res4.finished is True
    assert nav.state == "reached"
    assert "耗时" in nav.message


def test_shared_udp_adapter_ingests_nav2_ready_and_action() -> None:
    from app.fleet import SharedUdpAdapter, SharedUdpHub
    from app.models import RobotConfig

    store = TelemetryStore()
    hub = SharedUdpHub()
    cfg = RobotConfig(id="m3-03", name="M3-03", upstreamSource="udp_bridge", carHost="10.29.55.124")
    adapter = SharedUdpAdapter("m3-03", hub, store, cfg)

    adapter.ingest_packet(
        {
            "type": "car_state",
            "car_id": "m3-03",
            "cmd_port": 9001,
            "source": "odom",
            "pose": {"x": 1.0, "y": 2.0, "yaw": 0.0, "vx": 0.0, "vy": 0.0, "wz": 0.0},
            "nav2_ready": True,
            "nav2_action": {"goal_id": "7,8,9", "status": 4},
        },
        ("10.29.55.124", 9000),
    )
    assert adapter.nav2_ready is True
    assert store.nav2_action["goalId"] == "7,8,9"
    assert store.nav2_action["status"] == 4
    assert store.odom["x"] == 1.0


def _add_wall(
    adapter: MockCarAdapter,
    x0: float,
    y0: float,
    x1: float,
    y1: float,
    *,
    radius: float = 0.14,
    spacing: float = 0.16,
) -> None:
    """用一排重叠圆形障碍物在 Mock 环境中构建连续墙体。"""
    length = math.hypot(x1 - x0, y1 - y0)
    steps = max(1, int(math.ceil(length / spacing)))
    for i in range(steps + 1):
        t = i / steps
        adapter.add_obstacle(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, radius)


def _simulate_nav_full(
    adapter: MockCarAdapter,
    nav: LidarNavigator,
    clock: list[float],
    *,
    max_steps: int = 800,
    dt: float = 0.05,
    on_step=None,
) -> tuple[str, bool, float, int]:
    """闭环运行仿真，返回 (终态, 是否绕障, 最小净空, 非空 plan 次数)。"""
    saw_avoiding = False
    min_obs_clearance = float("inf")
    plan_updates = 0
    for step_idx in range(max_steps):
        if on_step is not None:
            on_step(step_idx)
        clock[0] += dt
        adapter.step(dt)
        for obs in adapter.obstacles:
            clearance = math.hypot(adapter.x - obs["x"], adapter.y - obs["y"]) - obs["radius"]
            if clearance < min_obs_clearance:
                min_obs_clearance = clearance

        res = nav.compute_cmd(
            odom=adapter.store.odom,
            lidar=adapter.store.lidar,
            lidar_age_sec=adapter.store.lidar_age_sec(),
        )
        if res.plan_changed and res.plan_points:
            plan_updates += 1
        if nav.state == "avoiding":
            saw_avoiding = True
        adapter.target_vx = res.vx
        adapter.target_vy = res.vy
        adapter.target_wz = res.wz
        if res.finished:
            break
    return nav.state, saw_avoiding, min_obs_clearance, plan_updates


def test_navigator_detects_goal_inside_obstacle() -> None:
    clock = [100.0]
    store = TelemetryStore(clock=lambda: clock[0])
    adapter = MockCarAdapter(store, ConnectionConfig(upstreamSource="mock"))
    adapter.clear_obstacles()
    adapter.add_obstacle(2.0, 0.0, 0.30)

    nav = LidarNavigator(clock=lambda: clock[0])
    nav.start(NavGoalRequest(x=2.0, y=0.0, maxSpeed=0.35, safetyDist=0.30, avoidObstacles=True))

    state, _, min_clearance, _ = _simulate_nav_full(adapter, nav, clock, max_steps=260)
    assert state == "unreachable", f"期望 unreachable，实际为 {state}: {nav.message}"
    assert nav.unreachable_reason == "goal_occupied"
    assert min_clearance > 0.22, f"抵近核实目标被占时发生碰撞风险: {min_clearance:.3f}m"
    assert nav.snapshot()["algorithm"] == "hybrid_astar_dwa"


def test_navigator_detects_enclosed_goal_unreachable() -> None:
    clock = [100.0]
    store = TelemetryStore(clock=lambda: clock[0])
    adapter = MockCarAdapter(store, ConnectionConfig(upstreamSource="mock"))
    adapter.clear_obstacles()
    # 围绕小车自身形成完全封闭的障碍房间（边长 1.8m），目标在房间外 3.0m
    # 小车应先在房间内多方向尝试抵近绕探，穷尽前沿后才报 path_blocked_enclosed
    _add_wall(adapter, 0.9, -0.9, 0.9, 0.9, radius=0.10, spacing=0.14)
    _add_wall(adapter, -0.9, -0.9, -0.9, 0.9, radius=0.10, spacing=0.14)
    _add_wall(adapter, -0.9, 0.9, 0.9, 0.9, radius=0.10, spacing=0.14)
    _add_wall(adapter, -0.9, -0.9, 0.9, -0.9, radius=0.10, spacing=0.14)

    nav = LidarNavigator(clock=lambda: clock[0])
    nav.start(NavGoalRequest(x=3.0, y=0.0, maxSpeed=0.35, safetyDist=0.30, avoidObstacles=True))

    state, _, min_clearance, _ = _simulate_nav_full(adapter, nav, clock, max_steps=750)
    assert state == "unreachable", f"封闭房间尝试后应报 unreachable，实际为 {state}: {nav.message}"
    assert nav.unreachable_reason == "path_blocked_enclosed"
    assert nav.attempt_count >= 1, "应先经过主动绕探尝试后再报不可达"
    assert min_clearance > 0.16


def test_navigator_narrow_gap_elastic_pass_and_impassable_report() -> None:
    # 1. 0.62m 净缝（大于 M3 0.40m 车宽）：即使 safetyDist=0.45 也应自动弹性降速穿越抵达！
    clock1 = [100.0]
    store1 = TelemetryStore(clock=lambda: clock1[0])
    adapter1 = MockCarAdapter(store1, ConnectionConfig(upstreamSource="mock"))
    adapter1.clear_obstacles()
    _add_wall(adapter1, 1.2, 0.37, 1.2, 1.2, radius=0.06, spacing=0.10)
    _add_wall(adapter1, 1.2, -1.2, 1.2, -0.37, radius=0.06, spacing=0.10)
    _add_wall(adapter1, 3.0, -1.2, 3.0, 1.2, radius=0.06, spacing=0.10)
    _add_wall(adapter1, 1.2, 1.2, 3.0, 1.2, radius=0.06, spacing=0.10)
    _add_wall(adapter1, 1.2, -1.2, 3.0, -1.2, radius=0.06, spacing=0.10)

    nav1 = LidarNavigator(clock=lambda: clock1[0])
    nav1.start(NavGoalRequest(x=2.2, y=0.0, maxSpeed=0.35, safetyDist=0.45, avoidObstacles=True))
    state1, _, min_clear1, plan_updates = _simulate_nav_full(adapter1, nav1, clock1, max_steps=600)
    assert state1 == "reached", f"0.62m 通道应弹性降速穿过，实际为 {state1}: {nav1.message}"
    assert min_clear1 > 0.16, f"穿越窄缝净空过小: {min_clear1:.3f}m"
    assert plan_updates >= 1

    # 2. 0.42m 极窄缝（仍小于车身双侧安全净空 0.46m，但大于探针 0.24m）：先尝试抵近绕探，再确定性报 corridor_too_narrow
    clock2 = [100.0]
    store2 = TelemetryStore(clock=lambda: clock2[0])
    adapter2 = MockCarAdapter(store2, ConnectionConfig(upstreamSource="mock"))
    adapter2.clear_obstacles()
    # 小车在封闭房间 [-0.9, 0.9] x [-0.9, 0.9]，仅前方 x=0.9 留 0.42m 极窄缝
    _add_wall(adapter2, 0.9, 0.27, 0.9, 0.9, radius=0.06, spacing=0.10)
    _add_wall(adapter2, 0.9, -0.9, 0.9, -0.27, radius=0.06, spacing=0.10)
    _add_wall(adapter2, -0.9, -0.9, -0.9, 0.9, radius=0.06, spacing=0.10)
    _add_wall(adapter2, -0.9, 0.9, 0.9, 0.9, radius=0.06, spacing=0.10)
    _add_wall(adapter2, -0.9, -0.9, 0.9, -0.9, radius=0.06, spacing=0.10)

    nav2 = LidarNavigator(clock=lambda: clock2[0])
    nav2.start(NavGoalRequest(x=2.2, y=0.0, maxSpeed=0.30, safetyDist=0.30, avoidObstacles=True))
    state2, _, _, _ = _simulate_nav_full(adapter2, nav2, clock2, max_steps=750)
    assert state2 == "unreachable", f"物理过不去的 0.42m 缝隙最终应报 unreachable，实际为 {state2}"
    assert nav2.unreachable_reason == "corridor_too_narrow"
    assert nav2.attempt_count >= 1


def test_navigator_indoor_cluttered_room_approaches_and_passes_doorway() -> None:
    """复现 M3-03 实车室内场景：四周 1.5~4.0m 全墙面/桌椅 + 3.2m 外 0.85m 房门 + 5.2m 门外目标。"""
    clock = [100.0]
    store = TelemetryStore(clock=lambda: clock[0])
    adapter = MockCarAdapter(store, ConnectionConfig(upstreamSource="mock"))
    adapter.clear_obstacles()
    # 模拟室内四面墙（72/72 扇区几乎全有回波），前方 x=3.2 留宽 0.85m 房门 (y in [-0.425, +0.425])
    _add_wall(adapter, -1.6, -2.0, -1.6, 2.0, radius=0.10, spacing=0.16)  # 后墙
    _add_wall(adapter, -1.6, 2.0, 3.2, 2.0, radius=0.10, spacing=0.16)    # 左墙
    _add_wall(adapter, -1.6, -2.0, 3.2, -2.0, radius=0.10, spacing=0.16)  # 右墙
    _add_wall(adapter, 3.2, 0.52, 3.2, 2.0, radius=0.10, spacing=0.16)    # 前墙左段
    _add_wall(adapter, 3.2, -2.0, 3.2, -0.52, radius=0.10, spacing=0.16)  # 前墙右段
    # 房间内摆两把桌椅遮挡直视门洞的视线
    adapter.add_obstacle(1.3, 0.25, 0.22)
    adapter.add_obstacle(2.1, -0.45, 0.22)

    nav = LidarNavigator(clock=lambda: clock[0])
    # 故意用偏大的 safetyDist=0.45 测试，模拟 M3-03 实车联调时的默认配置
    nav.start(NavGoalRequest(x=5.0, y=0.0, maxSpeed=0.45, safetyDist=0.45, avoidObstacles=True))

    state, saw_avoiding, min_clearance, plan_updates = _simulate_nav_full(
        adapter, nav, clock, max_steps=700
    )
    assert state == "reached", f"室内跨门洞目标不应误报不可达，实际为 {state}: {nav.message}"
    assert saw_avoiding is True
    assert plan_updates >= 2
    assert min_clearance > 0.16, f"穿门净空过小: {min_clearance:.3f}m"
    assert math.hypot(adapter.x - 5.0, adapter.y - 0.0) <= 0.10


def test_navigator_escapes_u_shaped_trap_and_reaches_goal() -> None:
    clock = [100.0]
    store = TelemetryStore(clock=lambda: clock[0])
    adapter = MockCarAdapter(store, ConnectionConfig(upstreamSource="mock"))
    adapter.clear_obstacles()
    # 开口朝后 (-X) 的 U 型凹槽陷阱：底墙 x=1.2, 侧翼 y=±0.8 从 x=0.1 到 x=1.2
    _add_wall(adapter, 1.2, -0.8, 1.2, 0.8, radius=0.10, spacing=0.14)
    _add_wall(adapter, 0.1, 0.8, 1.2, 0.8, radius=0.10, spacing=0.14)
    _add_wall(adapter, 0.1, -0.8, 1.2, -0.8, radius=0.10, spacing=0.14)

    nav = LidarNavigator(clock=lambda: clock[0])
    nav.start(NavGoalRequest(x=2.4, y=0.0, maxSpeed=0.35, safetyDist=0.40, avoidObstacles=True))

    state, saw_avoiding, min_clearance, plan_updates = _simulate_nav_full(
        adapter, nav, clock, max_steps=900
    )
    assert state == "reached", f"U 型陷阱应脱困到达目标，实际为 {state}: {nav.message}"
    assert saw_avoiding is True
    assert plan_updates >= 1
    assert min_clearance > 0.20, f"脱困期间净空过小: {min_clearance:.3f}m"
    assert math.hypot(adapter.x - 2.4, adapter.y - 0.0) <= 0.10


def test_navigator_multi_obstacle_slalom_and_dynamic_clear() -> None:
    clock = [100.0]
    store = TelemetryStore(clock=lambda: clock[0])
    adapter = MockCarAdapter(store, ConnectionConfig(upstreamSource="mock"))
    adapter.clear_obstacles()
    adapter.add_obstacle(1.1, 0.0, 0.25)
    adapter.add_obstacle(2.2, 0.45, 0.25)
    temp_obs = adapter.add_obstacle(3.0, 0.0, 0.28)

    def remove_dynamic(step_idx: int) -> None:
        # 运行至中途移走第 3 个动态障碍物，验证局部栅格清除与重新规划直达
        if step_idx == 140:
            adapter.obstacles = [o for o in adapter.obstacles if o["id"] != temp_obs["id"]]

    nav = LidarNavigator(clock=lambda: clock[0])
    nav.start(NavGoalRequest(x=3.5, y=0.0, maxSpeed=0.38, safetyDist=0.42, avoidObstacles=True))

    state, saw_avoiding, min_clearance, plan_updates = _simulate_nav_full(
        adapter, nav, clock, max_steps=700, on_step=remove_dynamic
    )
    assert state == "reached", f"多障碍 S 型绕桩失败: {state}: {nav.message}"
    assert saw_avoiding is True
    assert plan_updates >= 1
    assert min_clearance > 0.20, f"净空过小: {min_clearance:.3f}m"


def test_navigator_escapes_start_inside_safety_margin() -> None:
    clock = [100.0]
    store = TelemetryStore(clock=lambda: clock[0])
    adapter = MockCarAdapter(store, ConnectionConfig(upstreamSource="mock"))
    adapter.clear_obstacles()
    # 小车起步在原点，侧方 y=0.42 放置半径 0.10 的障碍 -> 边缘净距 0.32m (< safetyDist=0.45m)
    adapter.add_obstacle(0.0, 0.42, 0.10)

    nav = LidarNavigator(clock=lambda: clock[0])
    nav.start(NavGoalRequest(x=2.2, y=0.0, maxSpeed=0.35, safetyDist=0.45, avoidObstacles=True))

    state, _, min_clearance, _ = _simulate_nav_full(adapter, nav, clock, max_steps=500)
    assert state == "reached", f"起步在安全膨胀区内应平滑脱离，实际为 {state}: {nav.message}"
    assert min_clearance > 0.20, f"脱离时发生擦碰: {min_clearance:.3f}m"


def test_navigator_multi_waypoint_route_with_obstacles() -> None:
    from app.models import WaypointItem

    clock = [100.0]
    store = TelemetryStore(clock=lambda: clock[0])
    adapter = MockCarAdapter(store, ConnectionConfig(upstreamSource="mock"))
    adapter.clear_obstacles()
    adapter.add_obstacle(1.0, 0.0, 0.24)  # 第一段航路正中放障碍

    nav = LidarNavigator(clock=lambda: clock[0])
    nav.start(
        NavGoalRequest(
            mode="local_vfh",
            waypoints=[
                WaypointItem(x=2.0, y=0.0),
                WaypointItem(x=2.0, y=1.3),
                WaypointItem(x=0.2, y=1.3),
            ],
            maxSpeed=0.40,
            safetyDist=0.30,
            avoidObstacles=True,
        )
    )

    state, saw_avoiding, min_clearance, _ = _simulate_nav_full(
        adapter, nav, clock, max_steps=1100
    )
    assert state == "reached", f"多点线路应依次全部到达，实际为 {state}: {nav.message}"
    assert saw_avoiding is True
    assert min_clearance > 0.18
    snap = nav.snapshot()
    assert snap["route"] is not None
    assert snap["route"]["completedCount"] == 3
    assert [w["status"] for w in snap["route"]["waypoints"]] == ["reached", "reached", "reached"]
    assert math.hypot(adapter.x - 0.2, adapter.y - 1.3) <= 0.12


def test_navigator_route_stops_on_unreachable_by_default() -> None:
    from app.models import WaypointItem

    clock = [100.0]
    store = TelemetryStore(clock=lambda: clock[0])
    adapter = MockCarAdapter(store, ConnectionConfig(upstreamSource="mock"))
    adapter.clear_obstacles()
    adapter.add_obstacle(2.2, 0.0, 0.30)  # 第 2 航点直接位于障碍物内

    nav = LidarNavigator(clock=lambda: clock[0])
    nav.start(
        NavGoalRequest(
            mode="local_vfh",
            waypoints=[
                WaypointItem(x=1.0, y=0.0),
                WaypointItem(x=2.2, y=0.0),
                WaypointItem(x=1.0, y=1.2),
            ],
            skipUnreachable=False,
            maxSpeed=0.40,
            safetyDist=0.30,
            avoidObstacles=True,
        )
    )

    state, _, min_clearance, _ = _simulate_nav_full(adapter, nav, clock, max_steps=500)
    assert state == "unreachable", f"默认应在不可达航点中止停机，实际为 {state}: {nav.message}"
    assert min_clearance > 0.20
    route = nav.snapshot()["route"]
    assert route is not None
    assert [w["status"] for w in route["waypoints"]] == ["reached", "unreachable", "pending"]
    assert "第 2/3 航点不可达" in nav.message


def test_navigator_route_skips_unreachable_and_finishes() -> None:
    from app.models import WaypointItem

    clock = [100.0]
    store = TelemetryStore(clock=lambda: clock[0])
    adapter = MockCarAdapter(store, ConnectionConfig(upstreamSource="mock"))
    adapter.clear_obstacles()
    adapter.add_obstacle(2.2, 0.0, 0.30)  # 第 2 航点直接位于障碍物内

    nav = LidarNavigator(clock=lambda: clock[0])
    nav.start(
        NavGoalRequest(
            mode="local_vfh",
            waypoints=[
                WaypointItem(x=1.0, y=0.0),
                WaypointItem(x=2.2, y=0.0),
                WaypointItem(x=1.0, y=1.2),
            ],
            skipUnreachable=True,
            maxSpeed=0.40,
            safetyDist=0.30,
            avoidObstacles=True,
        )
    )

    state, _, min_clearance, _ = _simulate_nav_full(adapter, nav, clock, max_steps=900)
    assert state == "reached", f"开启跳过后应跳过第 2 点抵达第 3 点，实际为 {state}: {nav.message}"
    assert min_clearance > 0.20
    route = nav.snapshot()["route"]
    assert route is not None
    assert route["completedCount"] == 2
    assert route["skippedCount"] == 1
    assert [w["status"] for w in route["waypoints"]] == ["reached", "skipped", "reached"]
    assert math.hypot(adapter.x - 1.0, adapter.y - 1.2) <= 0.12


def test_navigator_route_loop_and_rest_api() -> None:
    from app.models import WaypointItem

    # 1. 循环巡航跑完一圈后应自动进入第 2 圈并回到第 1 航点
    clock = [100.0]
    store = TelemetryStore(clock=lambda: clock[0])
    adapter = MockCarAdapter(store, ConnectionConfig(upstreamSource="mock"))
    adapter.clear_obstacles()

    nav = LidarNavigator(clock=lambda: clock[0])
    nav.start(
        NavGoalRequest(
            mode="local_vfh",
            waypoints=[WaypointItem(x=1.0, y=0.0), WaypointItem(x=0.0, y=0.0)],
            loop=True,
            maxSpeed=0.45,
            safetyDist=0.30,
            avoidObstacles=True,
        )
    )
    entered_lap2 = False
    for _ in range(450):
        clock[0] += 0.05
        adapter.step(0.05)
        res = nav.compute_cmd(
            odom=adapter.store.odom,
            lidar=adapter.store.lidar,
            lidar_age_sec=adapter.store.lidar_age_sec(),
        )
        adapter.target_vx, adapter.target_vy, adapter.target_wz = res.vx, res.vy, res.wz
        if nav.route_lap >= 2:
            entered_lap2 = True
            break
    assert entered_lap2 is True, f"循环巡航未进入第 2 圈，当前 lap={nav.route_lap}, state={nav.state}"
    assert nav.is_active() is True
    assert nav.snapshot()["route"]["lap"] == 2

    # 2. REST API：local_vfh 接受多点线路；nav2 拒绝多点线路返回 409
    app = create_app(ConnectionConfig(upstreamSource="mock"))
    with TestClient(app) as client:
        ok_resp = client.post(
            "/api/fleet/robots/m3-01/navigate",
            json={
                "mode": "local_vfh",
                "waypoints": [{"x": 1.2, "y": 0.0}, {"x": 1.2, "y": 0.8}],
                "loop": True,
                "skipUnreachable": True,
                "safetyDist": 0.30,
            },
        )
        assert ok_resp.status_code == 200
        body = ok_resp.json()
        assert body["navigation"]["route"]["total"] == 2
        assert body["navigation"]["route"]["loop"] is True
        assert body["navigation"]["route"]["skipUnreachable"] is True

        bad_resp = client.post(
            "/api/fleet/robots/m3-01/navigate",
            json={
                "mode": "nav2",
                "waypoints": [{"x": 1.2, "y": 0.0}, {"x": 2.4, "y": 0.0}],
            },
        )
        assert bad_resp.status_code == 409


def test_navigator_smooth_docking_no_overshoot_with_latency() -> None:
    """高车速 + VelocitySmoother + 150ms 通信延迟下，末端应一次平滑对接而不星形来回折返。"""
    from collections import deque
    from app.state import VelocitySmoother

    clock = [100.0]
    store = TelemetryStore(clock=lambda: clock[0])
    adapter = MockCarAdapter(store, ConnectionConfig(upstreamSource="mock"))
    adapter.clear_obstacles()

    smoother = VelocitySmoother()
    nav = LidarNavigator(clock=lambda: clock[0])
    gx, gy = 2.0, 0.4
    nav.start(NavGoalRequest(x=gx, y=gy, maxSpeed=0.55, safetyDist=0.30, avoidObstacles=True))

    # 3 帧（150ms @ 20Hz）指令延迟队列模拟实车 UDP/rosbridge + 电机响应滞后
    cmd_queue: deque[tuple[float, float, float]] = deque([(0.0, 0.0, 0.0)] * 3, maxlen=3)
    dt = 0.05
    entered_zone = False
    zone_path_len = 0.0
    prev_xy: tuple[float, float] = (adapter.x, adapter.y)

    for _ in range(450):
        clock[0] += dt
        adapter.step(dt)
        dist = math.hypot(adapter.x - gx, adapter.y - gy)
        if dist <= 0.45:
            entered_zone = True
        if entered_zone:
            zone_path_len += math.hypot(adapter.x - prev_xy[0], adapter.y - prev_xy[1])
        prev_xy = (adapter.x, adapter.y)

        res = nav.compute_cmd(
            odom=adapter.store.odom,
            lidar=adapter.store.lidar,
            lidar_age_sec=adapter.store.lidar_age_sec(),
        )
        smoothed = smoother.step((res.vx, res.vy, res.wz), dt)
        delayed = cmd_queue.popleft()
        cmd_queue.append(smoothed)
        adapter.target_vx, adapter.target_vy, adapter.target_wz = delayed
        if res.finished:
            break

    assert nav.state == "reached", f"高车速延迟对接未到达，实际状态 {nav.state}: {nav.message}"
    assert math.hypot(adapter.x - gx, adapter.y - gy) <= 0.08
    assert zone_path_len < 0.70, f"末端 0.45m 内行驶里程过长（存在反复折返过冲）: {zone_path_len:.3f}m"





