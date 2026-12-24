"""局部增量占据栅格（距离加权 + 时间衰减）、多源 BFS 软代价、三级弹性 A* 规划与主动前沿探索。"""
from __future__ import annotations

import heapq
import math
from collections import deque
from dataclasses import dataclass
from typing import Literal, Optional

UnreachableReason = Literal[
    "goal_occupied",
    "path_blocked_enclosed",
    "corridor_too_narrow",
    "no_progress_trap",
]

PlanMode = Literal["direct_safe", "tight_squeeze", "frontier_approach", "none"]

CELL_SIZE_M = 0.10
L_OCC_NEAR = 1.5
L_OCC_MID = 0.75
L_FREE = -0.8
L_MIN = -2.0
L_MAX = 3.5
OCC_THRESH = 0.85
NEAR_RAY_RANGE_M = 2.2
MAX_RAY_RANGE_M = 3.2
FREE_RAY_MAX_M = 3.0
CELL_TTL_SEC = 10.0
CELL_PRUNE_SEC = 16.0
SOFT_MARGIN_M = 0.35
SOFT_WEIGHT = 4.5
UNKNOWN_CELL_COST = 1.15
TIGHT_CLEARANCE_M = 0.23
PROBE_CLEARANCE_M = 0.12

SQRT2 = math.sqrt(2.0)
_INF = float("inf")
_NEIGHBORS_8 = (
    (1, 0, 1.0),
    (-1, 0, 1.0),
    (0, 1, 1.0),
    (0, -1, 1.0),
    (1, 1, SQRT2),
    (1, -1, SQRT2),
    (-1, 1, SQRT2),
    (-1, -1, SQRT2),
)
_NEIGHBORS_4 = ((1, 0), (-1, 0), (0, 1), (0, -1))


@dataclass
class PlanResult:
    reachable: bool
    reason: Optional[UnreachableReason]
    path: list[tuple[float, float]]
    plan_mode: PlanMode = "direct_safe"
    is_partial: bool = False
    blocked_reason: Optional[UnreachableReason] = None
    frontier_target: Optional[tuple[float, float]] = None
    raw_cell_count: int = 0
    touched_boundary: bool = False
    goal_clearance: Optional[float] = None


def _bresenham(x0: int, y0: int, x1: int, y1: int) -> list[tuple[int, int]]:
    """整数 Bresenham 栅格直线，返回从 (x0, y0) 到 (x1, y1) 的有序栅格列表（含端点）。"""
    cells: list[tuple[int, int]] = []
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x1 >= x0 else -1
    sy = 1 if y1 >= y0 else -1
    x, y = x0, y0
    if dx >= dy:
        err = dx // 2
        while x != x1:
            cells.append((x, y))
            err -= dy
            if err < 0:
                y += sy
                err += dx
            x += sx
    else:
        err = dy // 2
        while y != y1:
            cells.append((x, y))
            err -= dx
            if err < 0:
                x += sx
                err += dy
            y += sy
    cells.append((x1, y1))
    return cells


def _octile(ax: int, ay: int, bx: int, by: int) -> float:
    dx = abs(ax - bx)
    dy = abs(ay - by)
    return float(dx + dy) + (SQRT2 - 2.0) * float(min(dx, dy))


class LocalOccupancyGrid:
    """稀疏 Log-Odds 局部增量占据栅格（距离加权 + 时间衰减防漂移重影）。"""

    def __init__(self, cell_size: float = CELL_SIZE_M) -> None:
        self.cell_size = float(cell_size)
        self.log_odds: dict[tuple[int, int], float] = {}
        self.occupied_cells: set[tuple[int, int]] = set()
        self.last_updated: dict[tuple[int, int], float] = {}

    def reset(self) -> None:
        self.log_odds.clear()
        self.occupied_cells.clear()
        self.last_updated.clear()

    def world_to_cell(self, x: float, y: float) -> tuple[int, int]:
        return (int(math.floor(x / self.cell_size)), int(math.floor(y / self.cell_size)))

    def cell_to_world(self, ix: int, iy: int) -> tuple[float, float]:
        return ((ix + 0.5) * self.cell_size, (iy + 0.5) * self.cell_size)

    def _update_cell(self, cell: tuple[int, int], delta: float, now: float) -> None:
        prev = self.log_odds.get(cell, 0.0)
        # 动态障碍快速响应：曾为自由空间(prev<0)的栅格一旦出现新障碍命中，直接从 0 起算
        if delta > 0.0 and prev < 0.0:
            prev = 0.0
        val = prev + delta
        if val > L_MAX:
            val = L_MAX
        elif val < L_MIN:
            val = L_MIN
        self.log_odds[cell] = val
        self.last_updated[cell] = now
        if val >= OCC_THRESH:
            self.occupied_cells.add(cell)
        else:
            self.occupied_cells.discard(cell)

    def integrate_scan(
        self,
        rx: float,
        ry: float,
        yaw: float,
        sector_angles: list[float],
        sector_dists: list[Optional[float]],
        range_max: float = 8.0,
        now: float = 0.0,
    ) -> None:
        """将一帧车体系激光雷达扫描以距离加权 Bresenham 射线积分到局部栅格中。"""
        start_cell = self.world_to_cell(rx, ry)
        r_free_max = min(max(0.5, float(range_max)), FREE_RAY_MAX_M)
        min_free_cells = max(1, int(math.ceil(0.12 / self.cell_size)))

        for rel_ang, dist in zip(sector_angles, sector_dists):
            world_ang = yaw + rel_ang
            ca = math.cos(world_ang)
            sa = math.sin(world_ang)

            if dist is not None and math.isfinite(dist) and 0.05 <= dist <= MAX_RAY_RANGE_M:
                ex = rx + dist * ca
                ey = ry + dist * sa
                end_cell = self.world_to_cell(ex, ey)
                ray = _bresenham(start_cell[0], start_cell[1], end_cell[0], end_cell[1])
                hit_idx = len(ray) - 1
                for idx in range(hit_idx):
                    cell = ray[idx]
                    if idx == 0 and math.hypot(
                        (cell[0] + 0.5) * self.cell_size - rx,
                        (cell[1] + 0.5) * self.cell_size - ry,
                    ) < 0.12:
                        continue
                    if idx < min_free_cells and cell == start_cell:
                        continue
                    self._update_cell(cell, L_FREE, now)
                if end_cell != start_cell:
                    hit_weight = L_OCC_NEAR if dist <= NEAR_RAY_RANGE_M else L_OCC_MID
                    self._update_cell(end_cell, hit_weight, now)
            else:
                # 超出可信写障距离（>3.2m）或无回波：不写死远距粗扇区障碍，仅清理自由通路
                if dist is not None and math.isfinite(dist) and dist > MAX_RAY_RANGE_M:
                    clear_len = min(max(0.5, dist - 0.30), FREE_RAY_MAX_M)
                else:
                    clear_len = r_free_max
                ex = rx + clear_len * ca
                ey = ry + clear_len * sa
                end_cell = self.world_to_cell(ex, ey)
                ray = _bresenham(start_cell[0], start_cell[1], end_cell[0], end_cell[1])
                for idx, cell in enumerate(ray):
                    if idx == 0 and cell == start_cell:
                        continue
                    self._update_cell(cell, L_FREE, now)

    def decay_stale(self, now: float, ttl_sec: float = CELL_TTL_SEC) -> int:
        """衰减长期未再观测到的旧占据格，防止实车转向里程计漂移叠加出幽灵厚墙。"""
        decayed = 0
        to_prune: list[tuple[int, int]] = []
        for cell, ts in list(self.last_updated.items()):
            age = now - ts
            if age > ttl_sec:
                if cell in self.occupied_cells:
                    self.log_odds[cell] = min(self.log_odds.get(cell, 0.0), OCC_THRESH - 0.35)
                    self.occupied_cells.discard(cell)
                    decayed += 1
                if age > max(ttl_sec + 4.0, CELL_PRUNE_SEC):
                    to_prune.append(cell)
        for cell in to_prune:
            self.log_odds.pop(cell, None)
            self.last_updated.pop(cell, None)
            self.occupied_cells.discard(cell)
        return decayed

    def purge_far_occupied(self, rx: float, ry: float, keep_radius_m: float = 1.8) -> int:
        """保留近身障碍以确保安全，清除远距历史占据格以便切换侧探后基于最新扫描重建。"""
        r_sq = keep_radius_m * keep_radius_m
        removed = 0
        for cell in list(self.occupied_cells):
            wx, wy = self.cell_to_world(cell[0], cell[1])
            if (wx - rx) ** 2 + (wy - ry) ** 2 > r_sq:
                self.occupied_cells.discard(cell)
                self.log_odds[cell] = 0.0
                removed += 1
        return removed

    def compute_distance_field(
        self,
        min_ix: int,
        max_ix: int,
        min_iy: int,
        max_iy: int,
        max_dist_m: float,
    ) -> dict[tuple[int, int], float]:
        """多源 8 邻域 BFS（种子传播 Brushfire），计算到最近占据格的精确欧氏距离。"""
        if not self.occupied_cells or max_dist_m <= 0.0:
            return {}

        cs = self.cell_size
        pad = int(math.ceil(max_dist_m / cs)) + 1
        s_min_x = min_ix - pad
        s_max_x = max_ix + pad
        s_min_y = min_iy - pad
        s_max_y = max_iy + pad
        max_dist_sq = (max_dist_m / cs) ** 2

        dist_sq_map: dict[tuple[int, int], int] = {}
        seed_map: dict[tuple[int, int], tuple[int, int]] = {}
        q: deque[tuple[int, int]] = deque()

        for cell in self.occupied_cells:
            ox, oy = cell
            if s_min_x <= ox <= s_max_x and s_min_y <= oy <= s_max_y:
                dist_sq_map[cell] = 0
                seed_map[cell] = cell
                q.append(cell)

        while q:
            cx, cy = q.popleft()
            ox, oy = seed_map[(cx, cy)]
            for dx, dy, _ in _NEIGHBORS_8:
                nx = cx + dx
                ny = cy + dy
                if nx < s_min_x or nx > s_max_x or ny < s_min_y or ny > s_max_y:
                    continue
                ddx = nx - ox
                ddy = ny - oy
                ndsq = ddx * ddx + ddy * ddy
                if ndsq > max_dist_sq:
                    continue
                nb = (nx, ny)
                prev = dist_sq_map.get(nb)
                if prev is None or ndsq < prev:
                    dist_sq_map[nb] = ndsq
                    seed_map[nb] = (ox, oy)
                    q.append(nb)

        return {
            cell: math.sqrt(dsq) * cs
            for cell, dsq in dist_sq_map.items()
            if min_ix <= cell[0] <= max_ix and min_iy <= cell[1] <= max_iy
        }


class LocalAStarPlanner:
    """三级弹性局部规划器（Tier1 安全直达 -> Tier2 窄缝降速穿越 -> Tier3 主动前沿/侧翼绕探）。"""

    def __init__(self, max_expansions: int = 18000) -> None:
        self.max_expansions = int(max_expansions)

    def plan(
        self,
        grid: LocalOccupancyGrid,
        start_xy: tuple[float, float],
        goal_xy: tuple[float, float],
        safety_dist: float,
        goal_tolerance: float = 0.08,
        pad_m: float = 4.0,
        max_pad_m: float = 8.0,
        visited_frontiers: Optional[list[tuple[float, float]]] = None,
        flank_bias: int = 0,
        allow_frontier: bool = True,
    ) -> PlanResult:
        res = self._plan_once(
            grid,
            start_xy,
            goal_xy,
            safety_dist,
            goal_tolerance,
            pad_m,
            visited_frontiers=visited_frontiers,
            flank_bias=flank_bias,
            allow_frontier=allow_frontier,
            is_expanded_window=False,
        )
        if (
            res.plan_mode in ("none", "frontier_approach")
            and res.touched_boundary
            and pad_m < max_pad_m
            and res.blocked_reason != "goal_occupied"
        ):
            expanded = self._plan_once(
                grid,
                start_xy,
                goal_xy,
                safety_dist,
                goal_tolerance,
                max_pad_m,
                visited_frontiers=visited_frontiers,
                flank_bias=flank_bias,
                allow_frontier=allow_frontier,
                is_expanded_window=True,
            )
            if expanded.plan_mode in ("direct_safe", "tight_squeeze") or not res.reachable:
                return expanded
        return res

    def _select_goal_cell(
        self,
        grid: LocalOccupancyGrid,
        goal_xy: tuple[float, float],
        min_clearance: float,
        goal_tolerance: float,
        dist_map: dict[tuple[int, int], float],
    ) -> tuple[Optional[tuple[int, int]], Optional[float]]:
        """在目标容差圆内挑选满足 min_clearance 的最安全目标栅格。"""
        cs = grid.cell_size
        gx, gy = goal_xy
        center = grid.world_to_cell(gx, gy)
        tol = max(float(goal_tolerance), 0.05)
        r_cells = max(1, int(math.ceil(tol / cs)))

        best_cell: Optional[tuple[int, int]] = None
        best_score = (_INF, -_INF)
        max_clearance = -1.0

        for dx in range(-r_cells, r_cells + 1):
            for dy in range(-r_cells, r_cells + 1):
                cand = (center[0] + dx, center[1] + dy)
                wx, wy = grid.cell_to_world(cand[0], cand[1])
                wdist = math.hypot(wx - gx, wy - gy)
                if cand != center and wdist > tol + cs * 0.35:
                    continue
                d_obs = dist_map.get(cand, _INF)
                if d_obs > max_clearance:
                    max_clearance = d_obs
                if d_obs >= min_clearance:
                    score = (wdist, -min(d_obs, 9.9))
                    if score < best_score:
                        best_score = score
                        best_cell = cand

        goal_clear = None if not math.isfinite(max_clearance) else max(0.0, max_clearance)
        return best_cell, goal_clear

    def _run_astar(
        self,
        grid: LocalOccupancyGrid,
        start_cell: tuple[int, int],
        goal_cell: tuple[int, int],
        min_ix: int,
        max_ix: int,
        min_iy: int,
        max_iy: int,
        dist_map: dict[tuple[int, int], float],
        hard_r: float,
        prefer_r: float,
        soft_r: float,
        allow_start_escape: bool,
    ) -> tuple[Optional[list[tuple[int, int]]], bool, set[tuple[int, int]]]:
        open_heap: list[tuple[float, float, tuple[int, int]]] = []
        g_score: dict[tuple[int, int], float] = {start_cell: 0.0}
        came_from: dict[tuple[int, int], tuple[int, int]] = {}
        closed: set[tuple[int, int]] = set()

        start_h = _octile(start_cell[0], start_cell[1], goal_cell[0], goal_cell[1])
        heapq.heappush(open_heap, (start_h, start_h, start_cell))

        touched_boundary = False
        expansions = 0
        prefer_span = max(0.05, prefer_r - hard_r)
        outer_span = max(0.05, soft_r - prefer_r)
        log_odds = grid.log_odds

        while open_heap and expansions < self.max_expansions:
            _, _, cur = heapq.heappop(open_heap)
            if cur in closed:
                continue
            closed.add(cur)
            expansions += 1

            cx, cy = cur
            if cx == min_ix or cx == max_ix or cy == min_iy or cy == max_iy:
                touched_boundary = True

            if cur == goal_cell:
                path: list[tuple[int, int]] = [cur]
                while cur in came_from:
                    cur = came_from[cur]
                    path.append(cur)
                path.reverse()
                return path, touched_boundary, closed

            cur_d = dist_map.get(cur, _INF)
            cur_g = g_score[cur]
            in_inflation = cur_d < hard_r

            for dx, dy, step_len in _NEIGHBORS_8:
                nx = cx + dx
                ny = cy + dy
                if nx < min_ix or nx > max_ix or ny < min_iy or ny > max_iy:
                    continue
                nb = (nx, ny)
                if nb in closed:
                    continue

                nb_d = dist_map.get(nb, _INF)
                if nb_d < hard_r:
                    if not (allow_start_escape and in_inflation):
                        continue
                    min_esc = min(0.18, cur_d + 0.01)
                    if not (nb_d > cur_d + 1e-6 and nb_d >= min_esc):
                        continue
                elif dx != 0 and dy != 0 and not in_inflation:
                    if dist_map.get((cx + dx, cy), _INF) < hard_r:
                        continue
                    if dist_map.get((cx, cy + dy), _INF) < hard_r:
                        continue

                if nb_d < prefer_r:
                    # 处于 [hard_r, prefer_r) 弹性净空带：温和居中代价（最高 5.0），既在空旷处保持 safetyDist 又敢直接穿门
                    ratio = max(0.0, (prefer_r - max(nb_d, hard_r)) / prefer_span)
                    cell_cost = 2.5 + 2.5 * (ratio * ratio)
                    if nb_d < hard_r:
                        cell_cost += 2.0
                elif nb_d < soft_r:
                    ratio = max(0.0, (soft_r - nb_d) / outer_span)
                    cell_cost = 1.0 + 1.5 * (ratio * ratio)
                else:
                    lo = log_odds.get(nb, 0.0)
                    cell_cost = 1.0 if lo < 0.0 else UNKNOWN_CELL_COST

                tentative_g = cur_g + step_len * cell_cost
                prev_g = g_score.get(nb)
                if prev_g is None or tentative_g < prev_g:
                    came_from[nb] = cur
                    g_score[nb] = tentative_g
                    h = _octile(nx, ny, goal_cell[0], goal_cell[1])
                    heapq.heappush(open_heap, (tentative_g + h, h, nb))

        return None, touched_boundary, closed

    def _pick_frontier_candidate(
        self,
        grid: LocalOccupancyGrid,
        closed: set[tuple[int, int]],
        start_xy: tuple[float, float],
        goal_xy: tuple[float, float],
        min_ix: int,
        max_ix: int,
        min_iy: int,
        max_iy: int,
        dist_map: dict[tuple[int, int], float],
        min_clear: float,
        visited_frontiers: Optional[list[tuple[float, float]]],
        flank_bias: int,
    ) -> Optional[tuple[int, int]]:
        """从当前可达闭集中挑选最有价值的抵近/未知前沿/侧翼绕探点。"""
        if len(closed) < 3:
            return None

        sx, sy = start_xy
        gx, gy = goal_xy
        dist_start_goal = math.hypot(gx - sx, gy - sy)
        ux, uy = ((gx - sx) / dist_start_goal, (gy - sy) / dist_start_goal) if dist_start_goal > 1e-4 else (1.0, 0.0)
        # 左侧单位法向量 (-uy, ux)
        lx, ly = -uy, ux

        visited = visited_frontiers or []
        log_odds = grid.log_odds
        best_cell: Optional[tuple[int, int]] = None
        best_score = _INF

        for cell in closed:
            if dist_map.get(cell, _INF) < min_clear:
                continue
            wx, wy = grid.cell_to_world(cell[0], cell[1])
            d_start = math.hypot(wx - sx, wy - sy)
            if d_start < 0.35:
                continue
            if any(math.hypot(wx - vx, wy - vy) < 0.55 for vx, vy in visited):
                continue

            cx, cy = cell
            is_border = cx == min_ix or cx == max_ix or cy == min_iy or cy == max_iy
            is_frontier = is_border
            if not is_frontier:
                for dx, dy in _NEIGHBORS_4:
                    nb = (cx + dx, cy + dy)
                    if nb not in log_odds and dist_map.get(nb, _INF) >= min_clear:
                        is_frontier = True
                        break

            d_goal = math.hypot(wx - gx, wy - gy)
            lat = (wx - sx) * lx + (wy - sy) * ly
            closer_enough = (dist_start_goal - d_goal) >= 0.25
            flanks_enough = flank_bias != 0 and (flank_bias * lat) >= 0.35

            if not (is_frontier or closer_enough or flanks_enough):
                continue

            frontier_bonus = 0.85 if is_frontier else 0.0
            flank_bonus = 0.75 * max(0.0, flank_bias * lat) if flank_bias != 0 else 0.0
            score = d_goal + 0.25 * d_start - frontier_bonus - flank_bonus
            if score < best_score:
                best_score = score
                best_cell = cell

        return best_cell

    def _plan_once(
        self,
        grid: LocalOccupancyGrid,
        start_xy: tuple[float, float],
        goal_xy: tuple[float, float],
        safety_dist: float,
        goal_tolerance: float,
        pad_m: float,
        *,
        visited_frontiers: Optional[list[tuple[float, float]]],
        flank_bias: int,
        allow_frontier: bool,
        is_expanded_window: bool,
    ) -> PlanResult:
        cs = grid.cell_size
        pad_cells = max(4, int(math.ceil(pad_m / cs)))
        start_cell = grid.world_to_cell(start_xy[0], start_xy[1])
        goal_center = grid.world_to_cell(goal_xy[0], goal_xy[1])

        min_ix = min(start_cell[0], goal_center[0]) - pad_cells
        max_ix = max(start_cell[0], goal_center[0]) + pad_cells
        min_iy = min(start_cell[1], goal_center[1]) - pad_cells
        max_iy = max(start_cell[1], goal_center[1]) + pad_cells

        prefer_r = max(float(safety_dist), TIGHT_CLEARANCE_M)
        hard_r_normal = min(prefer_r, max(0.24, min(0.32, prefer_r * 0.80)))
        soft_r = max(prefer_r, 0.30) + SOFT_MARGIN_M
        dist_map = grid.compute_distance_field(min_ix, max_ix, min_iy, max_iy, soft_r)

        # ---- Tier 1: 正常安全规划 (direct_safe) ----
        goal_cell_t1, goal_clear_t1 = self._select_goal_cell(
            grid, goal_xy, hard_r_normal, goal_tolerance, dist_map
        )
        closed_t1: set[tuple[int, int]] = set()
        touched_t1 = False
        if goal_cell_t1 is not None:
            if start_cell == goal_cell_t1:
                return PlanResult(
                    reachable=True,
                    reason=None,
                    path=[start_xy, goal_xy],
                    plan_mode="direct_safe",
                    raw_cell_count=1,
                    touched_boundary=False,
                    goal_clearance=goal_clear_t1,
                )
            raw_t1, touched_t1, closed_t1 = self._run_astar(
                grid,
                start_cell,
                goal_cell_t1,
                min_ix,
                max_ix,
                min_iy,
                max_iy,
                dist_map,
                hard_r=hard_r_normal,
                prefer_r=prefer_r,
                soft_r=soft_r,
                allow_start_escape=True,
            )
            if raw_t1 is not None:
                # 若 Tier 1 被迫走出大幅绕远路（如绕开房门走外圈），比较 Tier 2 窄缝直穿是否显著更短
                direct_cells = max(1.0, math.hypot(goal_cell_t1[0] - start_cell[0], goal_cell_t1[1] - start_cell[1]))
                if (
                    hard_r_normal > TIGHT_CLEARANCE_M + 1e-4
                    and len(raw_t1) > max(direct_cells * 1.35, direct_cells + 7.0)
                ):
                    goal_t2_shortcut, goal_clear_t2_sc = self._select_goal_cell(
                        grid, goal_xy, TIGHT_CLEARANCE_M, goal_tolerance, dist_map
                    )
                    if goal_t2_shortcut is not None:
                        raw_t2_sc, touched_t2_sc, _ = self._run_astar(
                            grid,
                            start_cell,
                            goal_t2_shortcut,
                            min_ix,
                            max_ix,
                            min_iy,
                            max_iy,
                            dist_map,
                            hard_r=TIGHT_CLEARANCE_M,
                            prefer_r=prefer_r,
                            soft_r=soft_r,
                            allow_start_escape=True,
                        )
                        if raw_t2_sc is not None and len(raw_t2_sc) < len(raw_t1) * 0.75:
                            exact_goal_sc = (
                                goal_xy
                                if dist_map.get(grid.world_to_cell(goal_xy[0], goal_xy[1]), _INF) >= TIGHT_CLEARANCE_M
                                else None
                            )
                            pts_sc = self._smooth_and_resample(
                                grid, raw_t2_sc, start_xy, exact_goal_sc, dist_map, TIGHT_CLEARANCE_M
                            )
                            return PlanResult(
                                reachable=True,
                                reason=None,
                                path=pts_sc,
                                plan_mode="tight_squeeze",
                                raw_cell_count=len(raw_t2_sc),
                                touched_boundary=touched_t2_sc,
                                goal_clearance=goal_clear_t2_sc,
                            )

                exact_goal = (
                    goal_xy
                    if dist_map.get(grid.world_to_cell(goal_xy[0], goal_xy[1]), _INF) >= hard_r_normal
                    else None
                )
                pts = self._smooth_and_resample(
                    grid, raw_t1, start_xy, exact_goal, dist_map, hard_r_normal
                )
                return PlanResult(
                    reachable=True,
                    reason=None,
                    path=pts,
                    plan_mode="direct_safe",
                    raw_cell_count=len(raw_t1),
                    touched_boundary=touched_t1,
                    goal_clearance=goal_clear_t1,
                )

        # ---- Tier 2: 物理窄缝降速穿越 (tight_squeeze, 0.23m 物理底线) ----
        goal_cell_t2, goal_clear_t2 = self._select_goal_cell(
            grid, goal_xy, TIGHT_CLEARANCE_M, goal_tolerance, dist_map
        )
        closed_t2: set[tuple[int, int]] = set()
        touched_t2 = touched_t1
        if goal_cell_t2 is not None and hard_r_normal > TIGHT_CLEARANCE_M + 1e-4:
            if start_cell == goal_cell_t2:
                return PlanResult(
                    reachable=True,
                    reason=None,
                    path=[start_xy, goal_xy],
                    plan_mode="tight_squeeze",
                    raw_cell_count=1,
                    touched_boundary=False,
                    goal_clearance=goal_clear_t2,
                )
            raw_t2, touched_t2, closed_t2 = self._run_astar(
                grid,
                start_cell,
                goal_cell_t2,
                min_ix,
                max_ix,
                min_iy,
                max_iy,
                dist_map,
                hard_r=TIGHT_CLEARANCE_M,
                prefer_r=prefer_r,
                soft_r=soft_r,
                allow_start_escape=True,
            )
            if raw_t2 is not None:
                exact_goal = (
                    goal_xy
                    if dist_map.get(grid.world_to_cell(goal_xy[0], goal_xy[1]), _INF) >= TIGHT_CLEARANCE_M
                    else None
                )
                pts = self._smooth_and_resample(
                    grid, raw_t2, start_xy, exact_goal, dist_map, TIGHT_CLEARANCE_M
                )
                return PlanResult(
                    reachable=True,
                    reason=None,
                    path=pts,
                    plan_mode="tight_squeeze",
                    raw_cell_count=len(raw_t2),
                    touched_boundary=touched_t2,
                    goal_clearance=goal_clear_t2,
                )
        elif goal_cell_t2 is not None and not closed_t1:
            # hard_r_normal 已经等于 TIGHT_CLEARANCE_M 但 goal_cell_t1 为空时补采闭集
            _, touched_t2, closed_t2 = self._run_astar(
                grid,
                start_cell,
                goal_cell_t2,
                min_ix,
                max_ix,
                min_iy,
                max_iy,
                dist_map,
                hard_r=TIGHT_CLEARANCE_M,
                prefer_r=prefer_r,
                soft_r=soft_r,
                allow_start_escape=True,
            )

        # ---- 底层阻挡原因诊断 ----
        goal_clear = goal_clear_t2 if goal_clear_t2 is not None else goal_clear_t1
        best_closed = closed_t2 if len(closed_t2) >= len(closed_t1) else closed_t1
        best_touched = touched_t2 or touched_t1

        if goal_cell_t2 is None:
            # 目标物理被占：仍需收集起点可达闭集以便远程时主动抵近核实
            if allow_frontier and not best_closed:
                _, best_touched, best_closed = self._run_astar(
                    grid,
                    start_cell,
                    goal_center,
                    min_ix,
                    max_ix,
                    min_iy,
                    max_iy,
                    dist_map,
                    hard_r=TIGHT_CLEARANCE_M,
                    prefer_r=prefer_r,
                    soft_r=soft_r,
                    allow_start_escape=True,
                )
            underlying_reason: UnreachableReason = "goal_occupied"
            proven_closed = True
        else:
            rev_path, rev_touched, _ = self._run_astar(
                grid,
                goal_cell_t2,
                start_cell,
                min_ix,
                max_ix,
                min_iy,
                max_iy,
                dist_map,
                hard_r=TIGHT_CLEARANCE_M,
                prefer_r=prefer_r,
                soft_r=soft_r,
                allow_start_escape=False,
            )
            proven_closed = (not best_touched) or (not rev_touched and rev_path is None)
            if not proven_closed and not is_expanded_window:
                # 两侧都触及窗口边界，提示外层扩大窗口复查（长墙）
                return PlanResult(
                    reachable=False,
                    reason="path_blocked_enclosed",
                    path=[],
                    plan_mode="none",
                    blocked_reason="path_blocked_enclosed",
                    raw_cell_count=0,
                    touched_boundary=True,
                    goal_clearance=goal_clear,
                )

            probe_start, probe_goal = (
                (goal_cell_t2, start_cell) if not rev_touched else (start_cell, goal_cell_t2)
            )
            probe_path, _, _ = self._run_astar(
                grid,
                probe_start,
                probe_goal,
                min_ix,
                max_ix,
                min_iy,
                max_iy,
                dist_map,
                hard_r=PROBE_CLEARANCE_M,
                prefer_r=PROBE_CLEARANCE_M + 0.08,
                soft_r=PROBE_CLEARANCE_M + 0.15,
                allow_start_escape=True,
            )
            underlying_reason = (
                "corridor_too_narrow" if probe_path is not None else "path_blocked_enclosed"
            )

        # ---- Tier 3: 主动抵近与侧翼前沿绕探 (frontier_approach) ----
        if allow_frontier and best_closed:
            frontier_cell = self._pick_frontier_candidate(
                grid,
                best_closed,
                start_xy,
                goal_xy,
                min_ix,
                max_ix,
                min_iy,
                max_iy,
                dist_map,
                min_clear=TIGHT_CLEARANCE_M,
                visited_frontiers=visited_frontiers,
                flank_bias=flank_bias,
            )
            if frontier_cell is not None:
                f_path, _, _ = self._run_astar(
                    grid,
                    start_cell,
                    frontier_cell,
                    min_ix,
                    max_ix,
                    min_iy,
                    max_iy,
                    dist_map,
                    hard_r=TIGHT_CLEARANCE_M,
                    prefer_r=prefer_r,
                    soft_r=soft_r,
                    allow_start_escape=True,
                )
                if f_path and len(f_path) >= 2:
                    f_world = grid.cell_to_world(frontier_cell[0], frontier_cell[1])
                    pts = self._smooth_and_resample(
                        grid, f_path, start_xy, f_world, dist_map, TIGHT_CLEARANCE_M
                    )
                    return PlanResult(
                        reachable=True,
                        reason=None,
                        path=pts,
                        plan_mode="frontier_approach",
                        is_partial=True,
                        blocked_reason=underlying_reason,
                        frontier_target=f_world,
                        raw_cell_count=len(f_path),
                        touched_boundary=not proven_closed,
                        goal_clearance=goal_clear,
                    )

        return PlanResult(
            reachable=False,
            reason=underlying_reason,
            path=[],
            plan_mode="none",
            is_partial=False,
            blocked_reason=underlying_reason,
            raw_cell_count=0,
            touched_boundary=not proven_closed,
            goal_clearance=goal_clear,
        )

    def _los_safe(
        self,
        grid: LocalOccupancyGrid,
        p0: tuple[float, float],
        p1: tuple[float, float],
        dist_map: dict[tuple[int, int], float],
        min_required: float,
    ) -> bool:
        dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        if dist < 1e-6:
            return True
        steps = max(2, int(math.ceil(dist / 0.05)))
        for k in range(1, steps):
            t = k / steps
            wx = p0[0] + (p1[0] - p0[0]) * t
            wy = p0[1] + (p1[1] - p0[1]) * t
            cell = grid.world_to_cell(wx, wy)
            if dist_map.get(cell, _INF) < min_required:
                return False
        return True

    def _smooth_and_resample(
        self,
        grid: LocalOccupancyGrid,
        raw_path: list[tuple[int, int]],
        start_xy: tuple[float, float],
        goal_xy: Optional[tuple[float, float]],
        dist_map: dict[tuple[int, int], float],
        hard_r: float,
    ) -> list[tuple[float, float]]:
        pts = [grid.cell_to_world(ix, iy) for ix, iy in raw_path]
        pts[0] = (float(start_xy[0]), float(start_xy[1]))
        if goal_xy is not None:
            pts[-1] = (float(goal_xy[0]), float(goal_xy[1]))

        if len(pts) <= 2:
            return self._resample_polyline(pts, spacing=0.15, max_points=80)

        cell_clear = [dist_map.get(c, _INF) for c in raw_path]
        smoothed: list[tuple[float, float]] = [pts[0]]
        i = 0
        n = len(pts)
        while i < n - 1:
            if cell_clear[i] < hard_r:
                i += 1
                smoothed.append(pts[i])
                continue
            best_j = i + 1
            for j in range(n - 1, i + 1, -1):
                orig_min = min(cell_clear[i : j + 1])
                if orig_min < hard_r:
                    continue
                req = max(hard_r, min(hard_r + 0.08, orig_min))
                if self._los_safe(grid, pts[i], pts[j], dist_map, req):
                    best_j = j
                    break
            smoothed.append(pts[best_j])
            i = best_j

        return self._resample_polyline(smoothed, spacing=0.15, max_points=80)

    @staticmethod
    def _resample_polyline(
        pts: list[tuple[float, float]],
        spacing: float = 0.15,
        max_points: int = 80,
    ) -> list[tuple[float, float]]:
        if len(pts) <= 1:
            return list(pts)
        out: list[tuple[float, float]] = [pts[0]]
        accum = 0.0
        for idx in range(1, len(pts)):
            p0 = pts[idx - 1]
            p1 = pts[idx]
            seg_len = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            if seg_len < 1e-6:
                continue
            pos = spacing - accum
            while pos <= seg_len - 1e-6:
                t = pos / seg_len
                out.append((p0[0] + (p1[0] - p0[0]) * t, p0[1] + (p1[1] - p0[1]) * t))
                pos += spacing
            accum = (accum + seg_len) % spacing
        if math.hypot(out[-1][0] - pts[-1][0], out[-1][1] - pts[-1][1]) > 0.02:
            out.append(pts[-1])
        else:
            out[-1] = pts[-1]

        if len(out) > max_points:
            step = (len(out) - 1) / (max_points - 1)
            out = [out[int(round(k * step))] for k in range(max_points)]
        return out
