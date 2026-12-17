"""激光雷达避障自主导航单元测试（直达、正面绕障、被困停机、雷达超时保护与 REST API）。"""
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

