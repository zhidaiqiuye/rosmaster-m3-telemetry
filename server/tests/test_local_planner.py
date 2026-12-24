"""局部占据栅格与三级弹性 A* 规划器单元测试（距离加权/TTL衰减、弹性窄缝穿越、前沿绕探、四类不可达）。"""
from __future__ import annotations

import math
import sys
from pathlib import Path

SERVER_ROOT = Path(__file__).resolve().parents[1]
if str(SERVER_ROOT) not in sys.path:
    sys.path.insert(0, str(SERVER_ROOT))

from app.local_planner import LocalAStarPlanner, LocalOccupancyGrid, OCC_THRESH  # noqa: E402


def _add_obs_box(
    grid: LocalOccupancyGrid,
    x0: float,
    y0: float,
    x1: float,
    y1: float,
    *,
    now: float = 100.0,
) -> None:
    """直接向栅格写入矩形障碍用于拓扑单测。"""
    ix0, iy0 = grid.world_to_cell(x0, y0)
    ix1, iy1 = grid.world_to_cell(x1, y1)
    for ix in range(ix0, ix1 + 1):
        for iy in range(iy0, iy1 + 1):
            grid.log_odds[(ix, iy)] = 2.5
            grid.occupied_cells.add((ix, iy))
            grid.last_updated[(ix, iy)] = now


def test_occupancy_grid_raycast_hit_and_dynamic_clear() -> None:
    grid = LocalOccupancyGrid()
    # 1. 前方 1.5m 处命中障碍（<=2.2m 近距单帧即确认）
    grid.integrate_scan(0.0, 0.0, 0.0, [0.0], [1.5], range_max=8.0, now=10.0)
    hit_cell = grid.world_to_cell(1.5, 0.0)
    mid_cell = grid.world_to_cell(0.8, 0.0)
    assert hit_cell in grid.occupied_cells
    assert grid.log_odds[hit_cell] >= OCC_THRESH
    assert mid_cell not in grid.occupied_cells
    assert grid.log_odds[mid_cell] < 0.0

    # 2. 动态障碍移走后，连续无回波自由射线应快速清除占据格
    for k in range(3):
        grid.integrate_scan(0.0, 0.0, 0.0, [0.0], [None], range_max=8.0, now=10.1 + k * 0.1)
    assert hit_cell not in grid.occupied_cells
    assert grid.log_odds[hit_cell] < OCC_THRESH


def test_grid_distance_weight_and_ttl_decay() -> None:
    grid = LocalOccupancyGrid()
    # 1. >3.2m 远距粗扇区不写死硬障碍，避免室内 4m 门框/桌腿假封死
    grid.integrate_scan(0.0, 0.0, 0.0, [0.0], [4.2], range_max=8.0, now=10.0)
    far_cell = grid.world_to_cell(4.2, 0.0)
    assert far_cell not in grid.occupied_cells

    # 2. 中距 (2.2~3.2m) 需 2 帧交叉确认才进入 occupied_cells，滤除单帧飞点
    grid.integrate_scan(0.0, 0.0, 0.0, [0.0], [2.7], range_max=8.0, now=10.0)
    mid_hit = grid.world_to_cell(2.7, 0.0)
    assert mid_hit not in grid.occupied_cells
    grid.integrate_scan(0.0, 0.0, 0.0, [0.0], [2.7], range_max=8.0, now=10.1)
    assert mid_hit in grid.occupied_cells

    # 3. 超过 10s TTL 未再观测，自动衰减释放旧漂移格
    decayed = grid.decay_stale(now=22.0, ttl_sec=10.0)
    assert decayed >= 1
    assert mid_hit not in grid.occupied_cells

    # 4. purge_far_occupied 仅清除远距历史格，保留 1.8m 内近身障碍
    grid.integrate_scan(0.0, 0.0, 0.0, [0.0], [1.0], range_max=8.0, now=23.0)
    grid.integrate_scan(0.0, 0.0, 0.0, [math.pi / 2], [2.65], range_max=8.0, now=23.0)
    grid.integrate_scan(0.0, 0.0, 0.0, [math.pi / 2], [2.65], range_max=8.0, now=23.1)
    near_cell = grid.world_to_cell(1.0, 0.0)
    far_obs = grid.world_to_cell(0.0, 2.65)
    assert near_cell in grid.occupied_cells and far_obs in grid.occupied_cells
    grid.purge_far_occupied(0.0, 0.0, keep_radius_m=1.8)
    assert near_cell in grid.occupied_cells
    assert far_obs not in grid.occupied_cells


def test_soft_costmap_centers_path_in_corridor() -> None:
    grid = LocalOccupancyGrid()
    _add_obs_box(grid, 0.5, 0.85, 3.0, 0.95)
    _add_obs_box(grid, 0.5, -0.95, 3.0, -0.85)

    planner = LocalAStarPlanner()
    res = planner.plan(grid, (0.0, 0.0), (3.4, 0.0), safety_dist=0.35, goal_tolerance=0.08)
    assert res.reachable is True
    assert res.plan_mode == "direct_safe"
    mid_pts = [p for p in res.path if 1.0 <= p[0] <= 2.5]
    assert mid_pts
    max_abs_y = max(abs(p[1]) for p in mid_pts)
    assert max_abs_y <= 0.18, f"软代价走廊路径未居中，最大 |y|={max_abs_y:.3f}m"


def test_planner_detects_goal_occupied() -> None:
    grid = LocalOccupancyGrid()
    _add_obs_box(grid, 1.8, -0.3, 2.3, 0.3)

    planner = LocalAStarPlanner()
    res = planner.plan(
        grid, (0.0, 0.0), (2.0, 0.0), safety_dist=0.30, goal_tolerance=0.08, allow_frontier=False
    )
    assert res.reachable is False
    assert res.reason == "goal_occupied"


def test_planner_detects_path_blocked_enclosed() -> None:
    grid = LocalOccupancyGrid()
    _add_obs_box(grid, 1.2, -0.9, 1.3, 0.9)
    _add_obs_box(grid, 2.7, -0.9, 2.8, 0.9)
    _add_obs_box(grid, 1.2, 0.8, 2.8, 0.9)
    _add_obs_box(grid, 1.2, -0.9, 2.8, -0.8)

    planner = LocalAStarPlanner()
    res = planner.plan(
        grid, (0.0, 0.0), (2.0, 0.0), safety_dist=0.30, goal_tolerance=0.08, allow_frontier=False
    )
    assert res.reachable is False
    assert res.reason == "path_blocked_enclosed"


def test_planner_tight_squeeze_and_frontier_approach() -> None:
    # 1. 0.60m 通道（中心净空 0.30m，介于 TIGHT=0.23 与 hard_r_normal=0.32 之间）：
    # 即使 safety_dist=0.45，Tier 2 物理弹性底线 (0.23m) 也能降速安全穿过！
    grid_passable = LocalOccupancyGrid()
    _add_obs_box(grid_passable, 1.1, 0.31, 1.2, 1.2)
    _add_obs_box(grid_passable, 1.1, -1.2, 1.2, -0.31)
    _add_obs_box(grid_passable, 2.9, -1.2, 3.0, 1.2)
    _add_obs_box(grid_passable, 1.1, 1.1, 3.0, 1.2)
    _add_obs_box(grid_passable, 1.1, -1.2, 3.0, -1.1)

    planner = LocalAStarPlanner()
    res_squeeze = planner.plan(
        grid_passable, (0.0, 0.0), (2.1, 0.0), safety_dist=0.45, goal_tolerance=0.08
    )
    assert res_squeeze.reachable is True
    assert res_squeeze.plan_mode == "tight_squeeze"
    assert len(res_squeeze.path) >= 5

    # 2. 0.38m 物理极窄缝（连 0.23m 物理底线都过不去，但 0.12m 探针能过）：
    # allow_frontier=True 先给出主动抵近前沿路径；allow_frontier=False 准确判 corridor_too_narrow
    grid_too_narrow = LocalOccupancyGrid()
    _add_obs_box(grid_too_narrow, 1.1, 0.21, 1.2, 1.2)   # 占据格 y=+0.25
    _add_obs_box(grid_too_narrow, 1.1, -1.2, 1.2, -0.21) # 占据格 y=-0.25 -> 中心距仅 0.20m < 0.23m
    _add_obs_box(grid_too_narrow, 2.9, -1.2, 3.0, 1.2)
    _add_obs_box(grid_too_narrow, 1.1, 1.1, 3.0, 1.2)
    _add_obs_box(grid_too_narrow, 1.1, -1.2, 3.0, -1.1)

    res_approach = planner.plan(
        grid_too_narrow, (0.0, 0.0), (2.1, 0.0), safety_dist=0.30, goal_tolerance=0.08, allow_frontier=True
    )
    assert res_approach.reachable is True
    assert res_approach.plan_mode == "frontier_approach"
    assert res_approach.blocked_reason == "corridor_too_narrow"

    res_final = planner.plan(
        grid_too_narrow, (0.0, 0.0), (2.1, 0.0), safety_dist=0.30, goal_tolerance=0.08, allow_frontier=False
    )
    assert res_final.reachable is False
    assert res_final.reason == "corridor_too_narrow"


def test_planner_long_open_wall_does_not_false_unreachable() -> None:
    grid = LocalOccupancyGrid()
    _add_obs_box(grid, 1.5, -5.0, 1.6, 5.0)

    planner = LocalAStarPlanner()
    res = planner.plan(grid, (0.0, 0.0), (3.0, 0.0), safety_dist=0.30, goal_tolerance=0.08)
    assert res.reachable is True
    assert res.plan_mode == "direct_safe"
    assert max(abs(p[1]) for p in res.path) > 5.0


def test_planner_escapes_start_inside_inflation() -> None:
    grid = LocalOccupancyGrid()
    # 障碍格中心 y=0.25，起点 (0, 0) 严格落入 safety_dist=0.45 (hard_r=0.3825) 膨胀区内
    _add_obs_box(grid, -0.2, 0.21, 0.2, 0.30)

    planner = LocalAStarPlanner()
    res = planner.plan(grid, (0.0, 0.0), (2.0, 0.0), safety_dist=0.45, goal_tolerance=0.08)
    assert res.reachable is True
    assert min(p[1] for p in res.path) < -0.10
