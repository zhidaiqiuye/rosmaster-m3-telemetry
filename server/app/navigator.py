"""激光雷达无图避障点到点导航引擎（距离加权时间衰减栅格 + 三级弹性 A* + 主动绕探状态机 + DWA 安全盾）。"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any, Callable, Literal, Optional

from .local_planner import (
    LocalAStarPlanner,
    LocalOccupancyGrid,
    PlanMode,
    TIGHT_CLEARANCE_M,
    UnreachableReason,
)
from .models import NavGoalRequest, NavMode, WaypointItem
from .state import wrap_angle

NavStatus = Literal[
    "idle",
    "navigating",
    "avoiding",
    "reached",
    "unreachable",
    "blocked",
    "stuck",
    "lidar_stale",
    "cancelled",
]

WaypointStatus = Literal["pending", "active", "reached", "skipped", "unreachable"]

LIDAR_STALE_TIMEOUT_SEC = 1.0
STUCK_RECOVERY_SEC = 3.5
STUCK_HARD_TIMEOUT_SEC = 10.0
STUCK_MIN_PROGRESS_M = 0.05
MAX_RECOVERY_ATTEMPTS = 3
RECOVERY_MOVE_SEC = 0.70

PROGRESS_IMPROVE_M = 0.12
EXPLORE_BUDGET_SEC = 30.0
FRONTIER_STAGE_TIMEOUT_SEC = 5.5
FRONTIER_REACHED_TOL_M = 0.35
GOAL_OCCUPIED_VERIFY_DIST_M = 1.6
GOAL_OCCUPIED_CONFIRM_SEC = 1.0

REPLAN_INTERVAL_SEC = 0.25
SCAN_INTEGRATE_MIN_INTERVAL_SEC = 0.04
GRID_DECAY_INTERVAL_SEC = 0.50
PATH_DEVIATION_REPLAN_M = 0.35
UNREACHABLE_CONFIRM_FRAMES = 3
UNREACHABLE_CONFIRM_SEC = 0.30
YAW_TOLERANCE_RAD = math.radians(6.0)
LOOKAHEAD_MIN_M = 0.40
LOOKAHEAD_MAX_M = 0.90
TIGHT_SQUEEZE_MAX_SPEED = 0.16
FINAL_APPROACH_DIST_M = 0.45
APPROACH_KP = 0.80
CREEP_MIN_SPEED = 0.05

_FLANK_SEQUENCE = (0, 1, -1, 0)
_DWA_OFFSETS_RAD = tuple(
    math.radians(deg)
    for deg in (-90, -75, -60, -45, -35, -25, -15, -7.5, 0, 7.5, 15, 25, 35, 45, 60, 75, 90)
)
_DWA_FULL_FALLBACK_RAD = tuple(math.radians(deg) for deg in range(-180, 180, 15))

_UNREACHABLE_MESSAGES: dict[UnreachableReason, str] = {
    "goal_occupied": "抵近核实后确认目标点被障碍物占据，路径不可达，已安全停机",
    "corridor_too_narrow": "多次尝试抵近绕探后确认通道过窄（小于车身安全净空），已安全停机",
    "path_blocked_enclosed": "多次绕探后确认障碍物已封闭阻挡所有可行路径，目标不可达，已安全停机",
    "no_progress_trap": "持续主动探索绕行仍无法取得有效进展，已判定路径不可达并安全停机",
}


def downsample_laser_ranges(
    ranges: list[Any],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    num_sectors: int = 72,
) -> tuple[list[Optional[float]], Optional[float], float]:
    """将任意密度的 LaserScan ranges 降采样为固定扇区数组（[-pi, pi) 取最小有效距离）。"""
    sectors: list[Optional[float]] = [None] * num_sectors
    r_min = max(0.05, float(range_min))
    r_max = float(range_max) if float(range_max) > r_min else 12.0
    step = (2.0 * math.pi) / num_sectors
    min_range: Optional[float] = None

    for idx, raw in enumerate(ranges):
        if raw is None or not isinstance(raw, (int, float)):
            continue
        dist = float(raw)
        if not math.isfinite(dist) or dist < r_min or dist > r_max:
            continue
        ang = wrap_angle(float(angle_min) + idx * float(angle_increment))
        s_idx = int((ang + math.pi) / step) % num_sectors
        prev = sectors[s_idx]
        if prev is None or dist < prev:
            sectors[s_idx] = round(dist, 3)
        if min_range is None or dist < min_range:
            min_range = dist

    return sectors, (round(min_range, 3) if min_range is not None else None), round(r_max, 3)


@dataclass
class NavStepResult:
    vx: float
    vy: float
    wz: float
    finished: bool = False
    notice: Optional[str] = None
    plan_points: Optional[list[list[float]]] = None
    plan_changed: bool = False
    route_changed: bool = False


class LidarNavigator:
    """单车激光雷达积极避障导航控制器（三级弹性 A* + 主动抵近/左右绕探 + 瞬时激光 DWA）。"""

    def __init__(self, clock: Callable[[], float] = time.monotonic) -> None:
        self._clock = clock
        self.mode: NavMode = "local_vfh"
        self.state: NavStatus = "idle"
        self.phase: str = "idle"
        self.attempt_count: int = 0
        self.goal: Optional[NavGoalRequest] = None
        self.distance_remaining: Optional[float] = None
        self.min_obstacle_dist: Optional[float] = None
        self.steer_angle_deg: float = 0.0
        self.unreachable_reason: Optional[UnreachableReason] = None
        self.message: str = ""

        self._prev_steer: Optional[float] = None
        self._stuck_ref_xy: Optional[tuple[float, float]] = None
        self._stuck_ref_time: float = 0.0
        self._stuck_total_ref_xy: Optional[tuple[float, float]] = None
        self._stuck_total_ref_time: float = 0.0
        self._started_at: float = 0.0
        self._elapsed_sec: Optional[float] = None
        self._nav2_baseline_goal_id: Optional[str] = None

        self._grid = LocalOccupancyGrid()
        self._planner = LocalAStarPlanner()
        self._plan_path: list[tuple[float, float]] = []
        self._last_plan_mode: PlanMode = "direct_safe"
        self._last_scan_integrate_time: float = -1.0
        self._last_replan_time: float = -1.0
        self._last_decay_time: float = 0.0
        self._unreachable_streak: int = 0
        self._unreachable_since: Optional[float] = None
        self._last_blocked_reason: Optional[UnreachableReason] = None
        self._goal_occ_since: Optional[float] = None
        self._best_goal_dist: Optional[float] = None
        self._best_progress_time: float = 0.0

        self._explore_stage: int = 0
        self._explore_started_at: Optional[float] = None
        self._stage_started_at: float = 0.0
        self._visited_frontiers: list[tuple[float, float]] = []
        self._current_frontier: Optional[tuple[float, float]] = None

        self._recovery_count: int = 0
        self._recovery_until: float = 0.0
        self._recovery_dir: float = 0.0

        self.route_waypoints: list[WaypointItem] = []
        self.route_statuses: list[WaypointStatus] = []
        self.route_index: int = 0
        self.route_loop: bool = False
        self.route_skip_unreachable: bool = False
        self.route_lap: int = 1
        self._lap_reached_count: int = 0

    def is_active(self) -> bool:
        return self.state in ("navigating", "avoiding")

    def _has_route(self) -> bool:
        return len(self.route_waypoints) > 1 or (
            len(self.route_waypoints) == 1 and self.route_loop
        )

    def _clear_route_state(self) -> None:
        self.route_waypoints = []
        self.route_statuses = []
        self.route_index = 0
        self.route_loop = False
        self.route_skip_unreachable = False
        self.route_lap = 1
        self._lap_reached_count = 0

    def _prepare_next_waypoint(self, now: float) -> None:
        """切换至下一航点时保留局部栅格记忆，仅重置单段规划/探索/卡死状态。"""
        if self.goal is None or not self.route_waypoints:
            return
        wp = self.route_waypoints[self.route_index]
        self.goal = self.goal.model_copy(
            update={"x": wp.x, "y": wp.y, "yawDeg": wp.yawDeg}
        )
        self._plan_path = []
        self._last_plan_mode = "direct_safe"
        self._last_replan_time = -1.0
        self._unreachable_streak = 0
        self._unreachable_since = None
        self._last_blocked_reason = None
        self._goal_occ_since = None
        self._best_goal_dist = None
        self._best_progress_time = now
        self._explore_stage = 0
        self._explore_started_at = None
        self._stage_started_at = now
        self._visited_frontiers.clear()
        self._current_frontier = None
        self._recovery_count = 0
        self._recovery_until = 0.0
        self._stuck_ref_xy = None
        self._stuck_ref_time = now
        self._stuck_total_ref_xy = None
        self._stuck_total_ref_time = now
        self._prev_steer = None
        self.attempt_count = 0
        self.phase = "direct_safe"
        self.state = "navigating"
        self.unreachable_reason = None
        self.distance_remaining = None
        lap_txt = f"第 {self.route_lap} 圈 · " if self.route_loop else ""
        self.message = (
            f"{lap_txt}前往第 {self.route_index + 1}/{len(self.route_waypoints)} 航点"
            f" ({wp.x:.2f}, {wp.y:.2f})"
        )

    def _reset_planner_state(self, now: float) -> None:
        self._grid.reset()
        self._plan_path = []
        self._last_plan_mode = "direct_safe"
        self._last_scan_integrate_time = -1.0
        self._last_replan_time = -1.0
        self._last_decay_time = now
        self._unreachable_streak = 0
        self._unreachable_since = None
        self._last_blocked_reason = None
        self._goal_occ_since = None
        self._best_goal_dist = None
        self._best_progress_time = now

        self._explore_stage = 0
        self._explore_started_at = None
        self._stage_started_at = now
        self._visited_frontiers.clear()
        self._current_frontier = None

        self._recovery_count = 0
        self._recovery_until = 0.0
        self._recovery_dir = 0.0

        self.phase = "idle"
        self.attempt_count = 0
        self.unreachable_reason = None

    def start(
        self,
        req: NavGoalRequest,
        *,
        baseline_nav2_goal_id: Optional[str] = None,
    ) -> None:
        now = self._clock()
        self.mode = req.mode
        self.state = "navigating"
        self.distance_remaining = None
        self.steer_angle_deg = 0.0
        self._prev_steer = None
        self._stuck_ref_xy = None
        self._stuck_ref_time = now
        self._stuck_total_ref_xy = None
        self._stuck_total_ref_time = now
        self._started_at = now
        self._elapsed_sec = 0.0
        self._nav2_baseline_goal_id = baseline_nav2_goal_id
        self._reset_planner_state(now)
        self._clear_route_state()

        if req.mode == "local_vfh" and req.waypoints and len(req.waypoints) >= 1:
            wp0 = req.waypoints[0]
            self.goal = req.model_copy(update={"x": wp0.x, "y": wp0.y, "yawDeg": wp0.yawDeg})
            if len(req.waypoints) > 1 or req.loop:
                self.route_waypoints = list(req.waypoints)
                self.route_statuses = ["pending"] * len(req.waypoints)
                self.route_statuses[0] = "active"
                self.route_index = 0
                self.route_loop = bool(req.loop)
                self.route_skip_unreachable = bool(req.skipUnreachable)
                self.route_lap = 1
                self._lap_reached_count = 0
                lap_txt = "第 1 圈 · " if self.route_loop else ""
                self.message = (
                    f"{lap_txt}前往第 1/{len(self.route_waypoints)} 航点"
                    f" ({wp0.x:.2f}, {wp0.y:.2f})"
                )
            else:
                self.message = f"前往目标 ({wp0.x:.2f}, {wp0.y:.2f})"
        else:
            self.goal = req
            if req.mode == "nav2":
                self.message = f"已交由车端 Nav2 导航至 ({req.x:.2f}, {req.y:.2f}) [{req.frameId}]"
            else:
                self.message = f"前往目标 ({req.x:.2f}, {req.y:.2f})"

        self.phase = "nav2" if req.mode == "nav2" else "direct_safe"

    def monitor_nav2(
        self,
        *,
        odom: dict[str, Any],
        lidar: dict[str, Any],
        nav2_action: Optional[dict[str, Any]] = None,
    ) -> NavStepResult:
        """车端 Nav2 模式：仅监控位姿进度与到达判定，不下发 /cmd_vel 避免冲突。"""
        if not self.is_active() or self.goal is None:
            return NavStepResult(0.0, 0.0, 0.0, finished=False)
        now = self._clock()
        self._elapsed_sec = max(0.0, now - self._started_at)
        self.min_obstacle_dist = lidar.get("minRange")

        x = odom.get("x")
        y = odom.get("y")
        dist: Optional[float] = None
        if x is not None and y is not None:
            dist = math.hypot(self.goal.x - float(x), self.goal.y - float(y))
            self.distance_remaining = dist

        if nav2_action is not None:
            status_code = nav2_action.get("status")
            goal_id = nav2_action.get("goalId")
            updated_at = float(nav2_action.get("updatedAt") or 0.0)
            is_fresh_for_goal = (
                goal_id != self._nav2_baseline_goal_id
                or (updated_at - self._started_at) >= 0.6
            )
            if status_code is not None and is_fresh_for_goal:
                if status_code == 4:
                    self.state = "reached"
                    self.phase = "idle"
                    self.distance_remaining = dist if dist is not None else 0.0
                    self.message = (
                        f"车端 Nav2 已到达目标点 ({self.goal.x:.2f}, {self.goal.y:.2f})"
                        f"（耗时 {self._elapsed_sec:.1f}s）"
                    )
                    return NavStepResult(0.0, 0.0, 0.0, finished=True, notice=self.message)
                if status_code == 6:
                    self.state = "blocked"
                    self.phase = "idle"
                    self.message = "车端 Nav2 导航中止（路径受阻或目标不可达），请重新选点"
                    return NavStepResult(0.0, 0.0, 0.0, finished=True, notice=self.message)
                if status_code == 5:
                    self.state = "cancelled"
                    self.phase = "idle"
                    self.message = "车端 Nav2 任务已被取消"
                    return NavStepResult(0.0, 0.0, 0.0, finished=True, notice=self.message)

        if dist is None:
            return NavStepResult(0.0, 0.0, 0.0, finished=False)
        if dist <= max(0.18, self.goal.goalTolerance):
            self.state = "reached"
            self.phase = "idle"
            self.message = (
                f"车端 Nav2 已到达目标点 ({self.goal.x:.2f}, {self.goal.y:.2f})"
                f"（耗时 {self._elapsed_sec:.1f}s）"
            )
            return NavStepResult(0.0, 0.0, 0.0, finished=True, notice=self.message)
        self.message = f"车端 Nav2 执行中（剩余 {dist:.2f}m）"
        return NavStepResult(0.0, 0.0, 0.0, finished=False)

    def cancel(self, reason: str = "导航已取消") -> bool:
        was_active = self.is_active()
        if was_active:
            self._elapsed_sec = max(0.0, self._clock() - self._started_at)
            self.state = "cancelled"
            self.phase = "idle"
            self.message = reason
            self._prev_steer = None
            self._plan_path = []
        return was_active

    def reset_idle(self) -> None:
        now = self._clock()
        self.state = "idle"
        self.goal = None
        self.distance_remaining = None
        self.steer_angle_deg = 0.0
        self.message = ""
        self._prev_steer = None
        self._elapsed_sec = None
        self._nav2_baseline_goal_id = None
        self._reset_planner_state(now)
        self._clear_route_state()

    def snapshot(self) -> dict[str, Any]:
        if self.is_active():
            self._elapsed_sec = max(0.0, self._clock() - self._started_at)
        goal_dict = None
        if self.goal is not None:
            goal_dict = {
                "mode": self.goal.mode,
                "frameId": self.goal.frameId,
                "x": round(self.goal.x, 3),
                "y": round(self.goal.y, 3),
                "yawDeg": self.goal.yawDeg,
                "maxSpeed": self.goal.maxSpeed,
                "safetyDist": self.goal.safetyDist,
                "avoidObstacles": self.goal.avoidObstacles,
                "goalTolerance": self.goal.goalTolerance,
            }
        route_dict = None
        if self._has_route():
            route_dict = {
                "waypoints": [
                    {
                        "x": round(wp.x, 3),
                        "y": round(wp.y, 3),
                        "yawDeg": wp.yawDeg,
                        "status": self.route_statuses[i],
                    }
                    for i, wp in enumerate(self.route_waypoints)
                ],
                "currentIndex": self.route_index,
                "total": len(self.route_waypoints),
                "completedCount": sum(1 for s in self.route_statuses if s == "reached"),
                "skippedCount": sum(1 for s in self.route_statuses if s == "skipped"),
                "loop": self.route_loop,
                "skipUnreachable": self.route_skip_unreachable,
                "lap": self.route_lap,
            }
        return {
            "active": self.is_active(),
            "mode": self.mode,
            "algorithm": "nav2" if self.mode == "nav2" else "hybrid_astar_dwa",
            "phase": self.phase,
            "attemptCount": self.attempt_count,
            "state": self.state,
            "unreachableReason": self.unreachable_reason,
            "goal": goal_dict,
            "route": route_dict,
            "distanceRemaining": (
                round(self.distance_remaining, 3) if self.distance_remaining is not None else None
            ),
            "minObstacleDist": (
                round(self.min_obstacle_dist, 3) if self.min_obstacle_dist is not None else None
            ),
            "steerAngleDeg": round(self.steer_angle_deg, 1),
            "elapsedSec": round(self._elapsed_sec, 1) if self._elapsed_sec is not None else None,
            "message": self.message,
        }

    def _finish_unreachable(self, now: float, reason: UnreachableReason) -> NavStepResult:
        if self._has_route():
            idx = self.route_index
            total = len(self.route_waypoints)
            if self.route_skip_unreachable:
                self.route_statuses[idx] = "skipped"
                if idx + 1 < total:
                    self.route_index = idx + 1
                    self.route_statuses[self.route_index] = "active"
                    self._prepare_next_waypoint(now)
                    return NavStepResult(
                        0.0,
                        0.0,
                        0.0,
                        finished=False,
                        plan_points=[],
                        plan_changed=True,
                        route_changed=True,
                    )
                if self.route_loop and self._lap_reached_count > 0:
                    self.route_lap += 1
                    self._lap_reached_count = 0
                    self.route_statuses = ["pending"] * total
                    self.route_index = 0
                    self.route_statuses[0] = "active"
                    self._prepare_next_waypoint(now)
                    return NavStepResult(
                        0.0,
                        0.0,
                        0.0,
                        finished=False,
                        plan_points=[],
                        plan_changed=True,
                        route_changed=True,
                    )
                self._elapsed_sec = max(0.0, now - self._started_at)
                self.state = "unreachable"
                self.phase = "idle"
                self.unreachable_reason = reason
                self.steer_angle_deg = 0.0
                self._plan_path = []
                self.message = f"线路中剩余航点均不可达（{_UNREACHABLE_MESSAGES[reason]}）"
                return NavStepResult(
                    0.0,
                    0.0,
                    0.0,
                    finished=True,
                    notice=self.message,
                    plan_points=[],
                    plan_changed=True,
                    route_changed=True,
                )

            self.route_statuses[idx] = "unreachable"
            self._elapsed_sec = max(0.0, now - self._started_at)
            self.state = "unreachable"
            self.phase = "idle"
            self.unreachable_reason = reason
            self.steer_angle_deg = 0.0
            self._plan_path = []
            self.message = f"第 {idx + 1}/{total} 航点不可达：{_UNREACHABLE_MESSAGES[reason]}"
            return NavStepResult(
                0.0,
                0.0,
                0.0,
                finished=True,
                notice=self.message,
                plan_points=[],
                plan_changed=True,
                route_changed=True,
            )

        self._elapsed_sec = max(0.0, now - self._started_at)
        self.state = "unreachable"
        self.phase = "idle"
        self.unreachable_reason = reason
        self.steer_angle_deg = 0.0
        self._plan_path = []
        self.message = _UNREACHABLE_MESSAGES[reason]
        return NavStepResult(
            0.0,
            0.0,
            0.0,
            finished=True,
            notice=self.message,
            plan_points=[],
            plan_changed=True,
        )

    def _record_visited_frontier(self, pt: Optional[tuple[float, float]]) -> None:
        if pt is None:
            return
        if not any(math.hypot(pt[0] - vx, pt[1] - vy) < 0.30 for vx, vy in self._visited_frontiers):
            self._visited_frontiers.append(pt)
            if len(self._visited_frontiers) > 24:
                self._visited_frontiers.pop(0)

    def _advance_explore_stage(self, x: float, y: float, now: float) -> None:
        self._record_visited_frontier(self._current_frontier)
        self._record_visited_frontier((x, y))
        self._grid.purge_far_occupied(x, y, keep_radius_m=1.8)
        self._explore_stage += 1
        self.attempt_count += 1
        self._stage_started_at = now
        self._current_frontier = None
        self._plan_path = []

    def compute_cmd(
        self,
        *,
        odom: dict[str, Any],
        lidar: dict[str, Any],
        lidar_age_sec: float,
        lidar_yaw_offset_deg: float = 0.0,
        speed_scale: float = 1.0,
    ) -> NavStepResult:
        if not self.is_active() or self.goal is None:
            return NavStepResult(0.0, 0.0, 0.0, finished=False)

        x = odom.get("x")
        y = odom.get("y")
        yaw = odom.get("yaw")
        if x is None or y is None or yaw is None:
            self.state = "blocked"
            self.phase = "idle"
            self.message = "里程计位姿无效，无法导航"
            return NavStepResult(
                0.0, 0.0, 0.0, finished=True, notice=self.message, plan_points=[], plan_changed=True
            )

        x = float(x)
        y = float(y)
        yaw = float(yaw)
        goal = self.goal
        now = self._clock()

        dx = goal.x - x
        dy = goal.y - y
        dist = math.hypot(dx, dy)
        self.distance_remaining = dist

        # 1. 到达位置判定
        if dist <= goal.goalTolerance:
            if goal.yawDeg is not None:
                target_yaw = math.radians(goal.yawDeg)
                yaw_err = wrap_angle(target_yaw - yaw)
                if abs(yaw_err) > YAW_TOLERANCE_RAD:
                    wz = max(-0.8, min(0.8, 1.5 * yaw_err))
                    if abs(wz) < 0.15:
                        wz = math.copysign(0.15, yaw_err)
                    self.state = "navigating"
                    self.steer_angle_deg = 0.0
                    self.message = f"正在对齐目标朝向（偏差 {math.degrees(yaw_err):.0f}°）"
                    return NavStepResult(0.0, 0.0, wz, finished=False)

            if self._has_route():
                idx = self.route_index
                total = len(self.route_waypoints)
                self.route_statuses[idx] = "reached"
                self._lap_reached_count += 1
                if idx + 1 < total:
                    self.route_index = idx + 1
                    self.route_statuses[self.route_index] = "active"
                    self._prepare_next_waypoint(now)
                    return NavStepResult(
                        0.0,
                        0.0,
                        0.0,
                        finished=False,
                        plan_points=[],
                        plan_changed=True,
                        route_changed=True,
                    )
                if self.route_loop:
                    self.route_lap += 1
                    self._lap_reached_count = 0
                    self.route_statuses = ["pending"] * total
                    self.route_index = 0
                    self.route_statuses[0] = "active"
                    self._prepare_next_waypoint(now)
                    return NavStepResult(
                        0.0,
                        0.0,
                        0.0,
                        finished=False,
                        plan_points=[],
                        plan_changed=True,
                        route_changed=True,
                    )

                self._elapsed_sec = max(0.0, now - self._started_at)
                self.state = "reached"
                self.phase = "idle"
                self.steer_angle_deg = 0.0
                self._plan_path = []
                reached_cnt = sum(1 for s in self.route_statuses if s == "reached")
                skipped_cnt = sum(1 for s in self.route_statuses if s == "skipped")
                skip_txt = f"，跳过 {skipped_cnt} 个不可达点" if skipped_cnt > 0 else ""
                self.message = (
                    f"已完成多点线路导航（到达 {reached_cnt}/{total} 个航点{skip_txt}"
                    f"，耗时 {self._elapsed_sec:.1f}s）"
                )
                return NavStepResult(
                    0.0,
                    0.0,
                    0.0,
                    finished=True,
                    notice=self.message,
                    plan_points=[],
                    plan_changed=True,
                    route_changed=True,
                )

            self._elapsed_sec = max(0.0, now - self._started_at)
            self.state = "reached"
            self.phase = "idle"
            self.steer_angle_deg = 0.0
            self._plan_path = []
            self.message = (
                f"已到达目标点 ({goal.x:.2f}, {goal.y:.2f})"
                f"（耗时 {self._elapsed_sec:.1f}s）"
            )
            return NavStepResult(
                0.0, 0.0, 0.0, finished=True, notice=self.message, plan_points=[], plan_changed=True
            )

        goal_rel = wrap_angle(math.atan2(dy, dx) - yaw)
        max_spd = goal.maxSpeed * max(0.5, min(1.5, speed_scale))

        # 2. 禁用避障模式：纯里程计点到点直行
        if not goal.avoidObstacles:
            self.min_obstacle_dist = lidar.get("minRange")
            if self._stuck_total_ref_xy is None:
                self._stuck_total_ref_xy = (x, y)
                self._stuck_total_ref_time = now
            elif math.hypot(x - self._stuck_total_ref_xy[0], y - self._stuck_total_ref_xy[1]) >= STUCK_MIN_PROGRESS_M:
                self._stuck_total_ref_xy = (x, y)
                self._stuck_total_ref_time = now
            elif now - self._stuck_total_ref_time >= STUCK_HARD_TIMEOUT_SEC:
                self._elapsed_sec = max(0.0, now - self._started_at)
                self.state = "stuck"
                self.phase = "idle"
                self.message = "长时间无有效前进位移，已自动保护停机"
                return NavStepResult(0.0, 0.0, 0.0, finished=True, notice=self.message)
            return self._compute_holonomic_cmd(
                steer=goal_rel,
                dist=dist,
                yaw=yaw,
                goal=goal,
                max_spd=max_spd,
                path_min=None,
                global_min=self.min_obstacle_dist,
                inflate_r=goal.safetyDist,
                avoiding=False,
            )

        # 3. 雷达新鲜度保护
        sectors = lidar.get("sectors") or []
        if not sectors or lidar_age_sec > LIDAR_STALE_TIMEOUT_SEC:
            self._elapsed_sec = max(0.0, now - self._started_at)
            self.state = "lidar_stale"
            self.phase = "idle"
            self._plan_path = []
            self.message = "激光雷达数据超时/离线，已触发安全停机"
            return NavStepResult(
                0.0, 0.0, 0.0, finished=True, notice=self.message, plan_points=[], plan_changed=True
            )

        n = len(sectors)
        angle_min = float(lidar.get("angleMin", -math.pi))
        angle_step = float(lidar.get("angleStep", (2.0 * math.pi) / n))
        range_max = float(lidar.get("rangeMax", 12.0))
        yaw_offset = math.radians(lidar_yaw_offset_deg)

        sector_angles: list[float] = []
        sector_dists: list[Optional[float]] = []
        global_min: Optional[float] = None
        for i in range(n):
            ang = wrap_angle(angle_min + (i + 0.5) * angle_step + yaw_offset)
            d = sectors[i]
            val = float(d) if isinstance(d, (int, float)) and math.isfinite(d) else None
            sector_angles.append(ang)
            sector_dists.append(val)
            if val is not None and (global_min is None or val < global_min):
                global_min = val

        self.min_obstacle_dist = global_min
        inflate_r = float(goal.safetyDist)

        # 4. 瞬时四周物理贴身包围保护（防止 360° 被紧贴锁死时盲撞）
        pin_thresh = max(0.23, min(0.26, inflate_r * 0.55))
        pin_escape_thresh = max(0.28, inflate_r * 0.70)
        if global_min is not None and global_min < pin_thresh:
            nearest_idx = min(
                (i for i, d in enumerate(sector_dists) if d is not None),
                key=lambda idx: sector_dists[idx] or 999.0,
                default=None,
            )
            if nearest_idx is not None:
                escape_ang = wrap_angle(sector_angles[nearest_idx] + math.pi)
                escape_min = self._min_in_cone(
                    sector_angles, sector_dists, escape_ang, math.radians(35.0)
                )
                if escape_min is not None and escape_min < pin_escape_thresh:
                    self._elapsed_sec = max(0.0, now - self._started_at)
                    self.state = "blocked"
                    self.phase = "idle"
                    self._plan_path = []
                    self.message = f"四周存在贴身障碍物（最近 {global_min:.2f}m），已安全停机"
                    return NavStepResult(
                        0.0, 0.0, 0.0, finished=True, notice=self.message, plan_points=[], plan_changed=True
                    )

        # 5. 距离加权扫描建图 + 周期性旧格 TTL 衰减
        if (
            self._last_scan_integrate_time < 0.0
            or (now - self._last_scan_integrate_time) >= SCAN_INTEGRATE_MIN_INTERVAL_SEC
        ):
            self._grid.integrate_scan(
                x, y, yaw, sector_angles, sector_dists, range_max=range_max, now=now
            )
            self._last_scan_integrate_time = now
        if (now - self._last_decay_time) >= GRID_DECAY_INTERVAL_SEC:
            self._grid.decay_stale(now)
            self._last_decay_time = now

        # 6. 主动短时卡滞脱困恢复 + 长时物理卡死兜底
        if self._stuck_ref_xy is None:
            self._stuck_ref_xy = (x, y)
            self._stuck_ref_time = now
            self._stuck_total_ref_xy = (x, y)
            self._stuck_total_ref_time = now
        else:
            moved_total = math.hypot(
                x - self._stuck_total_ref_xy[0], y - self._stuck_total_ref_xy[1]
            )
            if moved_total >= STUCK_MIN_PROGRESS_M:
                self._stuck_total_ref_xy = (x, y)
                self._stuck_total_ref_time = now
                self._stuck_ref_xy = (x, y)
                self._stuck_ref_time = now
                self._recovery_count = 0
            else:
                if (now - self._stuck_total_ref_time) >= STUCK_HARD_TIMEOUT_SEC:
                    self._elapsed_sec = max(0.0, now - self._started_at)
                    self.state = "stuck"
                    self.phase = "idle"
                    self._plan_path = []
                    self.message = "多次脱困尝试后仍无有效前进位移，已自动保护停机"
                    return NavStepResult(
                        0.0, 0.0, 0.0, finished=True, notice=self.message, plan_points=[], plan_changed=True
                    )
                if (
                    now >= self._recovery_until
                    and (now - self._stuck_ref_time) >= STUCK_RECOVERY_SEC
                    and self._recovery_count < MAX_RECOVERY_ATTEMPTS
                ):
                    self._recovery_count += 1
                    self._stuck_ref_time = now
                    self._advance_explore_stage(x, y, now)
                    nearest_idx = min(
                        (i for i, d in enumerate(sector_dists) if d is not None),
                        key=lambda idx: sector_dists[idx] or 999.0,
                        default=None,
                    )
                    if nearest_idx is not None:
                        esc = wrap_angle(sector_angles[nearest_idx] + math.pi)
                        esc_min = self._min_in_cone(
                            sector_angles, sector_dists, esc, math.radians(35.0)
                        )
                        if esc_min is None or esc_min >= 0.28:
                            self._recovery_dir = esc
                            self._recovery_until = now + RECOVERY_MOVE_SEC

        # 正在执行短时脱困微退动作
        if now < self._recovery_until:
            esc_min = self._min_in_cone(
                sector_angles, sector_dists, self._recovery_dir, math.radians(30.0)
            )
            if esc_min is None or esc_min >= 0.26:
                self.state = "avoiding"
                self.phase = "exploring"
                self.steer_angle_deg = math.degrees(self._recovery_dir)
                self.message = f"局部微退脱困换向中（第 {self._recovery_count}/{MAX_RECOVERY_ATTEMPTS} 次）"
                spd = min(0.15, max_spd * 0.5)
                return NavStepResult(
                    vx=spd * math.cos(self._recovery_dir),
                    vy=spd * math.sin(self._recovery_dir),
                    wz=0.0,
                    finished=False,
                )
            self._recovery_until = 0.0

        # 7. 净进展追踪与 30 秒执着探索预算检查
        if self._best_goal_dist is None or dist <= self._best_goal_dist - PROGRESS_IMPROVE_M:
            self._best_goal_dist = dist
            self._best_progress_time = now
        elif (now - self._best_progress_time) >= EXPLORE_BUDGET_SEC:
            return self._finish_unreachable(now, self._last_blocked_reason or "no_progress_trap")

        # 8. 检查是否已到达当前前沿点或单阶段超时 -> 自动切换左右翼绕探并清理远距旧图
        force_replan = False
        if self._last_plan_mode == "frontier_approach":
            reached_frontier = (
                self._current_frontier is not None
                and math.hypot(x - self._current_frontier[0], y - self._current_frontier[1])
                < FRONTIER_REACHED_TOL_M
            )
            stage_timeout = (now - self._stage_started_at) >= FRONTIER_STAGE_TIMEOUT_SEC
            if reached_frontier or stage_timeout:
                self._advance_explore_stage(x, y, now)
                force_replan = True

        # 9. 三级弹性 A* 规划 + 多阶段探索状态机
        plan_changed = False
        plan_points: Optional[list[list[float]]] = None
        need_replan = (
            force_replan
            or not self._plan_path
            or self._last_replan_time < 0.0
            or (now - self._last_replan_time) >= REPLAN_INTERVAL_SEC
            or self._unreachable_streak > 0
            or self._goal_occ_since is not None
            or self._path_invalidated(x, y, inflate_r)
        )
        if need_replan:
            self._last_replan_time = now
            flank_bias = _FLANK_SEQUENCE[self._explore_stage % len(_FLANK_SEQUENCE)]
            plan_res = self._planner.plan(
                self._grid,
                (x, y),
                (goal.x, goal.y),
                safety_dist=inflate_r,
                goal_tolerance=goal.goalTolerance,
                visited_frontiers=self._visited_frontiers,
                flank_bias=flank_bias,
                allow_frontier=True,
            )

            # 若当前侧翼已无前沿但还没把 抵近 -> 左翼 -> 右翼 全试完，立刻切下一方向并清远距重影再试
            if plan_res.plan_mode == "none" and self._explore_stage < 3:
                while plan_res.plan_mode == "none" and self._explore_stage < 3:
                    self._advance_explore_stage(x, y, now)
                    flank_bias = _FLANK_SEQUENCE[self._explore_stage % len(_FLANK_SEQUENCE)]
                    plan_res = self._planner.plan(
                        self._grid,
                        (x, y),
                        (goal.x, goal.y),
                        safety_dist=inflate_r,
                        goal_tolerance=goal.goalTolerance,
                        visited_frontiers=self._visited_frontiers,
                        flank_bias=flank_bias,
                        allow_frontier=True,
                    )

            # A. 近距核实「目标点物理被占」：仅在距目标 <= 1.6m 看清后持续确认 1.0s 再报不可达
            if plan_res.blocked_reason == "goal_occupied" and dist <= GOAL_OCCUPIED_VERIFY_DIST_M:
                if self._goal_occ_since is None:
                    self._goal_occ_since = now
                occ_elapsed = now - self._goal_occ_since
                if occ_elapsed >= GOAL_OCCUPIED_CONFIRM_SEC or (
                    plan_res.plan_mode == "none" and occ_elapsed >= 0.35
                ):
                    return self._finish_unreachable(now, "goal_occupied")
                self.state = "avoiding"
                self.phase = "exploring"
                self.steer_angle_deg = 0.0
                self.message = f"正在近距核实目标点是否被障碍物占据（距目标 {dist:.2f}m）..."
                return NavStepResult(0.0, 0.0, 0.0, finished=False)
            self._goal_occ_since = None

            # B. Tier 1 / Tier 2 成功打通直达目标路径
            if plan_res.plan_mode in ("direct_safe", "tight_squeeze"):
                self._last_plan_mode = plan_res.plan_mode
                self.phase = plan_res.plan_mode
                self._unreachable_streak = 0
                self._unreachable_since = None
                self._last_blocked_reason = None
                self._explore_started_at = None
                self._explore_stage = 0
                self._visited_frontiers.clear()
                self._current_frontier = None
                self.attempt_count = 0
                self._plan_path = plan_res.path
                plan_changed = True
                plan_points = [[round(px, 3), round(py, 3)] for px, py in self._plan_path]

            # C. Tier 3 主动抵近/侧翼绕探路径
            elif plan_res.plan_mode == "frontier_approach":
                self._last_plan_mode = "frontier_approach"
                self.phase = "exploring"
                self._unreachable_streak = 0
                self._unreachable_since = None
                if plan_res.blocked_reason is not None:
                    self._last_blocked_reason = plan_res.blocked_reason
                if self._explore_started_at is None:
                    self._explore_started_at = now
                    self._stage_started_at = now
                    self.attempt_count = max(1, self.attempt_count)
                self._current_frontier = plan_res.frontier_target
                self._plan_path = plan_res.path
                plan_changed = True
                plan_points = [[round(px, 3), round(py, 3)] for px, py in self._plan_path]

            # D. 全部抵近/左右绕探阶段前沿耗尽 -> 3 帧防噪确认后终止并报精确不可达原因
            else:
                reason = plan_res.reason or self._last_blocked_reason or "path_blocked_enclosed"
                self._last_blocked_reason = reason
                if self._unreachable_streak == 0:
                    self._unreachable_since = now
                self._unreachable_streak += 1
                elapsed_unreach = now - (self._unreachable_since or now)
                if (
                    self._unreachable_streak >= UNREACHABLE_CONFIRM_FRAMES
                    or elapsed_unreach >= UNREACHABLE_CONFIRM_SEC
                ):
                    return self._finish_unreachable(now, reason)
                self.state = "avoiding"
                self.phase = "exploring"
                self.steer_angle_deg = 0.0
                self.message = "多轮绕探未见通路，正在最终复核路径可达性..."
                return NavStepResult(0.0, 0.0, 0.0, finished=False)

        # 10. 末端无遮挡精确瞄准对接 + Pure Pursuit 前瞻点 + 实车尺度 DWA 安全盾
        eff_max_spd = (
            min(max_spd, TIGHT_SQUEEZE_MAX_SPEED)
            if self._last_plan_mode == "tight_squeeze"
            else max_spd
        )
        direct_goal_clear = False
        if (
            dist <= FINAL_APPROACH_DIST_M
            and self._last_plan_mode in ("direct_safe", "tight_squeeze")
            and (global_min is None or global_min >= 0.24)
        ):
            cone_min = self._min_in_cone(
                sector_angles, sector_dists, goal_rel, math.radians(26.0)
            )
            if cone_min is None or cone_min > dist + 0.12:
                direct_goal_clear = True

        if direct_goal_clear:
            steer = goal_rel
            shield_triggered = False
            plan_points = plan_points
        else:
            lookahead = max(LOOKAHEAD_MIN_M, min(LOOKAHEAD_MAX_M, 0.45 + 0.8 * eff_max_spd))
            target_end = self._plan_path[-1] if self._plan_path else (goal.x, goal.y)
            cx, cy = self._select_carrot(x, y, lookahead, target_end)
            steer_des = wrap_angle(math.atan2(cy - y, cx - x) - yaw)

            steer, shield_triggered = self._select_safe_direction_dwa(
                steer_des=steer_des,
                sector_angles=sector_angles,
                sector_dists=sector_dists,
                inflate_r=inflate_r,
                max_spd=eff_max_spd,
                dist_to_goal=dist,
                tight_mode=(self._last_plan_mode == "tight_squeeze"),
            )
        if steer is None:
            nearest_idx = min(
                (i for i, d in enumerate(sector_dists) if d is not None),
                key=lambda idx: sector_dists[idx] or 999.0,
                default=None,
            )
            if nearest_idx is not None:
                escape_ang = wrap_angle(sector_angles[nearest_idx] + math.pi)
                escape_min = self._min_in_cone(
                    sector_angles, sector_dists, escape_ang, math.radians(35.0)
                )
                if escape_min is None or escape_min >= 0.26:
                    self.state = "avoiding"
                    self.steer_angle_deg = math.degrees(escape_ang)
                    self._prev_steer = escape_ang
                    self.message = f"近距避障微退调整中（最近障碍 {global_min or 0.0:.2f}m）"
                    spd = min(0.14, eff_max_spd * 0.5)
                    return NavStepResult(
                        vx=spd * math.cos(escape_ang),
                        vy=spd * math.sin(escape_ang),
                        wz=0.0,
                        finished=False,
                        plan_points=plan_points,
                        plan_changed=plan_changed,
                    )
            self.state = "avoiding"
            self.steer_angle_deg = 0.0
            self.message = f"近距障碍驻停等待重规划（最近 {global_min or 0.0:.2f}m）"
            return NavStepResult(
                0.0, 0.0, 0.0, finished=False, plan_points=plan_points, plan_changed=plan_changed
            )

        self._prev_steer = steer
        path_min = self._min_in_cone(sector_angles, sector_dists, steer, math.radians(28.0))
        path_dev = self._max_path_deviation_from_line((x, y), (goal.x, goal.y))
        avoiding = (
            self._last_plan_mode in ("tight_squeeze", "frontier_approach")
            or shield_triggered
            or abs(wrap_angle(steer - goal_rel)) > math.radians(12.0)
            or (len(self._plan_path) >= 3 and path_dev > 0.15)
        )

        res = self._compute_holonomic_cmd(
            steer=steer,
            dist=dist,
            yaw=yaw,
            goal=goal,
            max_spd=eff_max_spd,
            path_min=path_min,
            global_min=global_min,
            inflate_r=inflate_r,
            avoiding=avoiding,
        )
        res.plan_points = plan_points
        res.plan_changed = plan_changed
        return res

    def _path_invalidated(self, rx: float, ry: float, inflate_r: float) -> bool:
        """检查小车是否大幅偏离当前路径，或前方路径段是否落入新观测物理障碍区。"""
        if not self._plan_path:
            return True
        min_d = min(math.hypot(px - rx, py - ry) for px, py in self._plan_path)
        if min_d > PATH_DEVIATION_REPLAN_M:
            return True

        occ = self._grid.occupied_cells
        if not occ:
            return False

        hard_r = (
            TIGHT_CLEARANCE_M
            if self._last_plan_mode in ("tight_squeeze", "frontier_approach")
            else min(inflate_r, max(0.24, min(0.32, inflate_r * 0.80)))
        )
        check_r = max(0.20, hard_r - 0.02)
        check_r_sq = check_r * check_r
        cell_pad = int(math.ceil(check_r / self._grid.cell_size))
        for px, py in self._plan_path:
            d_robot = math.hypot(px - rx, py - ry)
            if d_robot > 2.0:
                break
            if d_robot < 0.20:
                continue
            cx, cy = self._grid.world_to_cell(px, py)
            for ox in range(cx - cell_pad, cx + cell_pad + 1):
                for oy in range(cy - cell_pad, cy + cell_pad + 1):
                    if (ox, oy) in occ:
                        wx, wy = self._grid.cell_to_world(ox, oy)
                        ddx = wx - px
                        ddy = wy - py
                        if ddx * ddx + ddy * ddy < check_r_sq:
                            return True
        return False

    def _select_carrot(
        self,
        rx: float,
        ry: float,
        lookahead_m: float,
        goal_xy: tuple[float, float],
    ) -> tuple[float, float]:
        pts = self._plan_path
        if not pts:
            return goal_xy
        if len(pts) == 1:
            return pts[0]

        best_idx = 0
        best_dist_sq = float("inf")
        best_proj = pts[0]
        for i in range(len(pts) - 1):
            ax, ay = pts[i]
            bx, by = pts[i + 1]
            abx = bx - ax
            aby = by - ay
            ab_sq = abx * abx + aby * aby
            if ab_sq < 1e-9:
                px, py = ax, ay
            else:
                t = max(0.0, min(1.0, ((rx - ax) * abx + (ry - ay) * aby) / ab_sq))
                px = ax + abx * t
                py = ay + aby * t
            dsq = (px - rx) ** 2 + (py - ry) ** 2
            if dsq < best_dist_sq:
                best_dist_sq = dsq
                best_idx = i
                best_proj = (px, py)

        accum = 0.0
        cur_x, cur_y = best_proj
        for i in range(best_idx + 1, len(pts)):
            nx, ny = pts[i]
            seg = math.hypot(nx - cur_x, ny - cur_y)
            if accum + seg >= lookahead_m:
                remain = lookahead_m - accum
                ratio = remain / seg if seg > 1e-6 else 1.0
                return (cur_x + (nx - cur_x) * ratio, cur_y + (ny - cur_y) * ratio)
            accum += seg
            cur_x, cur_y = nx, ny
        return pts[-1]

    def _max_path_deviation_from_line(
        self, start_xy: tuple[float, float], goal_xy: tuple[float, float]
    ) -> float:
        if len(self._plan_path) < 3:
            return 0.0
        sx, sy = start_xy
        gx, gy = goal_xy
        lx = gx - sx
        ly = gy - sy
        norm = math.hypot(lx, ly)
        if norm < 1e-4:
            return 0.0
        max_dev = 0.0
        for px, py in self._plan_path:
            dev = abs(lx * (py - sy) - ly * (px - sx)) / norm
            if dev > max_dev:
                max_dev = dev
        return max_dev

    def _select_safe_direction_dwa(
        self,
        *,
        steer_des: float,
        sector_angles: list[float],
        sector_dists: list[Optional[float]],
        inflate_r: float,
        max_spd: float,
        dist_to_goal: float,
        tight_mode: bool = False,
    ) -> tuple[Optional[float], bool]:
        """基于最新原始激光雷达的实车尺度 DWA 扫掠通道反应式安全盾。"""
        horizon = min(max(0.36, min(1.0, max_spd * 1.4)), max(0.36, dist_to_goal + 0.15))
        hard_r_eff = (
            TIGHT_CLEARANCE_M if tight_mode else min(inflate_r, max(0.24, min(0.32, inflate_r * 0.80)))
        )
        corridor_r = 0.22 if tight_mode else min(0.27, max(0.22, hard_r_eff - 0.01))
        corridor_r_sq = corridor_r * corridor_r
        min_eff_dist = 0.19 if tight_mode else max(0.20, min(0.24, hard_r_eff * 0.85))
        soft_pref = inflate_r + 0.25
        cutoff = horizon + soft_pref + 0.10

        obs_pts: list[tuple[float, float]] = []
        for ang, d in zip(sector_angles, sector_dists):
            if d is not None and d <= cutoff:
                obs_pts.append((d * math.cos(ang), d * math.sin(ang)))

        if not obs_pts:
            return steer_des, False

        def eval_candidates(offsets: tuple[float, ...], base: float) -> tuple[Optional[float], float]:
            best_ang: Optional[float] = None
            best_cost = float("inf")
            for off in offsets:
                cand = wrap_angle(base + off)
                ux = math.cos(cand)
                uy = math.sin(cand)
                eff_clear = horizon
                min_side_clear = soft_pref
                rejected = False
                for ox, oy in obs_pts:
                    along = ox * ux + oy * uy
                    if along < 0.02 or along > horizon:
                        continue
                    perp = abs(-ox * uy + oy * ux)
                    if perp < min_side_clear:
                        min_side_clear = perp
                    if perp >= corridor_r:
                        continue
                    hit_along = along - math.sqrt(max(0.0, corridor_r_sq - perp * perp))
                    if hit_along < min_eff_dist:
                        rejected = True
                        break
                    if hit_along < eff_clear:
                        eff_clear = hit_along
                if rejected:
                    continue
                track_err = abs(wrap_angle(cand - steer_des))
                smooth_err = (
                    abs(wrap_angle(cand - self._prev_steer)) if self._prev_steer is not None else 0.0
                )
                clear_penalty = 0.70 * max(0.0, (horizon - eff_clear) / max(0.2, horizon))
                soft_side_penalty = 0.35 * max(
                    0.0, (soft_pref - min_side_clear) / max(0.15, soft_pref - corridor_r)
                )
                cost = 1.25 * track_err + 0.35 * smooth_err + clear_penalty + soft_side_penalty
                if cost < best_cost:
                    best_cost = cost
                    best_ang = cand
            return best_ang, best_cost

        chosen, _ = eval_candidates(_DWA_OFFSETS_RAD, steer_des)
        if chosen is None:
            chosen, _ = eval_candidates(_DWA_FULL_FALLBACK_RAD, 0.0)
        if chosen is None:
            return None, True
        shield_active = abs(wrap_angle(chosen - steer_des)) > math.radians(10.0)
        return chosen, shield_active

    @staticmethod
    def _min_in_cone(
        angles: list[float],
        dists: list[Optional[float]],
        center: float,
        half_cone: float,
    ) -> Optional[float]:
        best: Optional[float] = None
        for ang, d in zip(angles, dists):
            if d is None:
                continue
            if abs(wrap_angle(ang - center)) <= half_cone:
                if best is None or d < best:
                    best = d
        return best

    def _compute_holonomic_cmd(
        self,
        *,
        steer: float,
        dist: float,
        yaw: float,
        goal: NavGoalRequest,
        max_spd: float,
        path_min: Optional[float],
        global_min: Optional[float],
        inflate_r: float,
        avoiding: bool,
    ) -> NavStepResult:
        # 柔和两段式比例制动，避免高车速冲过目标点反复折返穿刺
        if dist <= 0.65:
            v_brake = max(CREEP_MIN_SPEED, dist * APPROACH_KP)
        else:
            v_brake = max(0.08, 0.65 * APPROACH_KP + (dist - 0.65) * 0.65)
        v = min(max_spd, v_brake)

        slow_dist = max(inflate_r, 0.30) + 0.35
        if path_min is not None and path_min < slow_dist:
            floor_d = 0.22
            denom = max(0.1, slow_dist - floor_d)
            ratio = (path_min - floor_d) / denom
            v *= max(0.30, min(1.0, ratio))

        v *= 1.0 - 0.15 * abs(math.sin(steer))

        vx = v * math.cos(steer)
        vy = v * math.sin(steer)

        if dist <= FINAL_APPROACH_DIST_M:
            if goal.yawDeg is not None:
                yaw_err = wrap_angle(math.radians(goal.yawDeg) - yaw)
                wz = max(-0.6, min(0.6, 0.9 * yaw_err))
                if abs(yaw_err) < math.radians(4.0):
                    wz = 0.0
            else:
                # 末端纯麦轮平移对接锁死车头朝向，杜绝冲过头 180° 猛甩旋转误差
                wz = 0.0
        else:
            wz = max(-0.75, min(0.75, 0.85 * steer))
            if abs(steer) < math.radians(6.0):
                wz = 0.0
            elif abs(steer) > math.radians(125.0):
                wz *= 0.5
            if global_min is not None and global_min < max(0.32, inflate_r):
                wz *= 0.6

        self.steer_angle_deg = math.degrees(steer)
        obs_txt = f"{self.min_obstacle_dist:.2f}m" if self.min_obstacle_dist is not None else "--"
        route_prefix = ""
        if self._has_route():
            lap_part = f"第{self.route_lap}圈 " if self.route_loop else ""
            route_prefix = f"[{lap_part}{self.route_index + 1}/{len(self.route_waypoints)}] "
        if self._last_plan_mode == "frontier_approach":
            self.state = "avoiding"
            flank = _FLANK_SEQUENCE[self._explore_stage % len(_FLANK_SEQUENCE)]
            stage_label = (
                "向左翼绕探绕行中"
                if flank > 0
                else "向右翼绕探绕行中"
                if flank < 0
                else "抵近探测可行路径中"
            )
            self.message = (
                f"{route_prefix}{stage_label}"
                f"（尝试 {max(1, self.attempt_count)}，最近障碍 {obs_txt}，剩余 {dist:.2f}m）"
            )
        elif self._last_plan_mode == "tight_squeeze":
            self.state = "avoiding"
            self.message = f"{route_prefix}窄通道低速穿越中（最近障碍 {obs_txt}，剩余 {dist:.2f}m）"
        elif avoiding:
            self.state = "avoiding"
            self.message = f"{route_prefix}智能绕障规划中（最近障碍 {obs_txt}，剩余 {dist:.2f}m）"
        else:
            self.state = "navigating"
            self.message = f"{route_prefix}自主导航中（剩余 {dist:.2f}m）"

        return NavStepResult(vx=vx, vy=vy, wz=wz, finished=False)
