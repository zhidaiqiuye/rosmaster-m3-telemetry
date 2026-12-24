"""激光雷达局部避障点到点导航引擎（改进型 VFH+ 极坐标安全间隙 + 麦轮全向控制）。"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any, Callable, Literal, Optional

from .models import NavGoalRequest, NavMode
from .state import wrap_angle

NavStatus = Literal[
    "idle",
    "navigating",
    "avoiding",
    "reached",
    "blocked",
    "stuck",
    "lidar_stale",
    "cancelled",
]

LIDAR_STALE_TIMEOUT_SEC = 1.0
STUCK_WINDOW_SEC = 8.0
STUCK_MIN_PROGRESS_M = 0.05
YAW_TOLERANCE_RAD = math.radians(6.0)
LOOKAHEAD_M = 2.0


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


class LidarNavigator:
    """单车激光雷达实时避障点到点控制器。"""

    def __init__(self, clock: Callable[[], float] = time.monotonic) -> None:
        self._clock = clock
        self.mode: NavMode = "local_vfh"
        self.state: NavStatus = "idle"
        self.goal: Optional[NavGoalRequest] = None
        self.distance_remaining: Optional[float] = None
        self.min_obstacle_dist: Optional[float] = None
        self.steer_angle_deg: float = 0.0
        self.message: str = ""

        self._prev_steer: Optional[float] = None
        self._stuck_ref_xy: Optional[tuple[float, float]] = None
        self._stuck_ref_time: float = 0.0
        self._started_at: float = 0.0
        self._elapsed_sec: Optional[float] = None
        self._nav2_baseline_goal_id: Optional[str] = None

    def is_active(self) -> bool:
        return self.state in ("navigating", "avoiding")

    def start(
        self,
        req: NavGoalRequest,
        *,
        baseline_nav2_goal_id: Optional[str] = None,
    ) -> None:
        now = self._clock()
        self.mode = req.mode
        self.goal = req
        self.state = "navigating"
        self.distance_remaining = None
        self.steer_angle_deg = 0.0
        if req.mode == "nav2":
            self.message = f"已交由车端 Nav2 导航至 ({req.x:.2f}, {req.y:.2f}) [{req.frameId}]"
        else:
            self.message = f"前往目标 ({req.x:.2f}, {req.y:.2f})"
        self._prev_steer = None
        self._stuck_ref_xy = None
        self._stuck_ref_time = now
        self._started_at = now
        self._elapsed_sec = 0.0
        self._nav2_baseline_goal_id = baseline_nav2_goal_id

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

        # 优先使用车端 Nav2 /navigate_to_pose/_action/status 权威状态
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
                    self.distance_remaining = dist if dist is not None else 0.0
                    self.message = (
                        f"车端 Nav2 已到达目标点 ({self.goal.x:.2f}, {self.goal.y:.2f})"
                        f"（耗时 {self._elapsed_sec:.1f}s）"
                    )
                    return NavStepResult(0.0, 0.0, 0.0, finished=True, notice=self.message)
                if status_code == 6:
                    self.state = "blocked"
                    self.message = "车端 Nav2 导航中止（路径受阻或目标不可达），请重新选点"
                    return NavStepResult(0.0, 0.0, 0.0, finished=True, notice=self.message)
                if status_code == 5:
                    self.state = "cancelled"
                    self.message = "车端 Nav2 任务已被取消"
                    return NavStepResult(0.0, 0.0, 0.0, finished=True, notice=self.message)

        if dist is None:
            return NavStepResult(0.0, 0.0, 0.0, finished=False)
        if dist <= max(0.18, self.goal.goalTolerance):
            self.state = "reached"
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
            self.message = reason
            self._prev_steer = None
        return was_active

    def reset_idle(self) -> None:
        self.state = "idle"
        self.goal = None
        self.distance_remaining = None
        self.steer_angle_deg = 0.0
        self.message = ""
        self._prev_steer = None
        self._elapsed_sec = None
        self._nav2_baseline_goal_id = None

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
        return {
            "active": self.is_active(),
            "mode": self.mode,
            "state": self.state,
            "goal": goal_dict,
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
            self.message = "里程计位姿无效，无法导航"
            return NavStepResult(0.0, 0.0, 0.0, finished=True, notice=self.message)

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

            self._elapsed_sec = max(0.0, now - self._started_at)
            self.state = "reached"
            self.steer_angle_deg = 0.0
            self.message = (
                f"已到达目标点 ({goal.x:.2f}, {goal.y:.2f})"
                f"（耗时 {self._elapsed_sec:.1f}s）"
            )
            return NavStepResult(0.0, 0.0, 0.0, finished=True, notice=self.message)

        # 2. 防卡死检测
        if self._stuck_ref_xy is None:
            self._stuck_ref_xy = (x, y)
            self._stuck_ref_time = now
        else:
            moved = math.hypot(x - self._stuck_ref_xy[0], y - self._stuck_ref_xy[1])
            if moved >= STUCK_MIN_PROGRESS_M:
                self._stuck_ref_xy = (x, y)
                self._stuck_ref_time = now
            elif now - self._stuck_ref_time >= STUCK_WINDOW_SEC:
                self._elapsed_sec = max(0.0, now - self._started_at)
                self.state = "stuck"
                self.message = "长时间无有效前进位移，已自动保护停机"
                return NavStepResult(0.0, 0.0, 0.0, finished=True, notice=self.message)

        goal_rel = wrap_angle(math.atan2(dy, dx) - yaw)
        max_spd = goal.maxSpeed * max(0.5, min(1.5, speed_scale))

        # 3. 禁用避障模式：纯里程计点到点直行
        if not goal.avoidObstacles:
            self.min_obstacle_dist = lidar.get("minRange")
            return self._compute_holonomic_cmd(
                steer=goal_rel,
                dist=dist,
                max_spd=max_spd,
                path_min=None,
                inflate_r=goal.safetyDist,
                avoiding=False,
            )

        # 4. 雷达新鲜度保护
        sectors = lidar.get("sectors") or []
        if not sectors or lidar_age_sec > LIDAR_STALE_TIMEOUT_SEC:
            self._elapsed_sec = max(0.0, now - self._started_at)
            self.state = "lidar_stale"
            self.message = "激光雷达数据超时/离线，已触发安全停机"
            return NavStepResult(0.0, 0.0, 0.0, finished=True, notice=self.message)

        n = len(sectors)
        angle_min = float(lidar.get("angleMin", -math.pi))
        angle_step = float(lidar.get("angleStep", (2.0 * math.pi) / n))
        yaw_offset = math.radians(lidar_yaw_offset_deg)

        # 将雷达扇区转换到车体系角度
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

        # 5. VFH+ 障碍物角度膨胀
        inflate_r = goal.safetyDist
        blocked = [False] * n
        for i, d in enumerate(sector_dists):
            if d is None:
                continue
            # 忽略远超目标点且不在安全半径附近的后方回波
            if d > LOOKAHEAD_M:
                continue
            if d > dist + 0.18 and d > inflate_r + 0.25:
                continue

            if d <= inflate_r:
                half_angle = math.radians(65.0)
            else:
                half_angle = math.asin(min(1.0, inflate_r / d)) + 0.5 * angle_step

            obs_ang = sector_angles[i]
            for j in range(n):
                if abs(wrap_angle(sector_angles[j] - obs_ang)) <= half_angle:
                    blocked[j] = True

        # 6. 在可行扇区中选择最优前进方向
        best_idx: Optional[int] = None
        best_cost = float("inf")
        for i in range(n):
            if blocked[i]:
                continue
            ang = sector_angles[i]
            goal_diff = abs(wrap_angle(ang - goal_rel))
            smooth_diff = (
                abs(wrap_angle(ang - self._prev_steer)) if self._prev_steer is not None else 0.0
            )
            # 贴近阻塞边界的扇区附加惩罚，促使小车走安全通道中央
            edge_penalty = 0.0
            for offset in (-2, -1, 1, 2):
                if blocked[(i + offset) % n]:
                    edge_penalty += 0.14 if abs(offset) == 1 else 0.06
            cost = 1.0 * goal_diff + 0.35 * smooth_diff + edge_penalty
            if cost < best_cost:
                best_cost = cost
                best_idx = i

        if best_idx is None:
            # 所有方向均被阻塞：尝试寻找最远/最安全反方向微退脱困，若四周过近则安全停机
            if global_min is not None and global_min < inflate_r * 0.55:
                self._elapsed_sec = max(0.0, now - self._started_at)
                self.state = "blocked"
                self.message = f"四周存在近距障碍物（最近 {global_min:.2f}m），已安全停机"
                return NavStepResult(0.0, 0.0, 0.0, finished=True, notice=self.message)

            nearest_idx = min(
                (i for i, d in enumerate(sector_dists) if d is not None),
                key=lambda idx: sector_dists[idx] or 999.0,
                default=None,
            )
            if nearest_idx is None:
                self._elapsed_sec = max(0.0, now - self._started_at)
                self.state = "blocked"
                self.message = "路径受阻，已安全停机"
                return NavStepResult(0.0, 0.0, 0.0, finished=True, notice=self.message)

            escape_ang = wrap_angle(sector_angles[nearest_idx] + math.pi)
            escape_min = self._min_in_cone(sector_angles, sector_dists, escape_ang, math.radians(35.0))
            if escape_min is not None and escape_min < inflate_r * 0.75:
                self._elapsed_sec = max(0.0, now - self._started_at)
                self.state = "blocked"
                self.message = f"路径完全受阻（最近障碍 {global_min or 0.0:.2f}m），已安全停机"
                return NavStepResult(0.0, 0.0, 0.0, finished=True, notice=self.message)

            self.state = "avoiding"
            self.steer_angle_deg = math.degrees(escape_ang)
            self._prev_steer = escape_ang
            self.message = f"近距避障脱困中（最近障碍 {global_min or 0.0:.2f}m）"
            spd = min(0.12, max_spd * 0.4)
            return NavStepResult(
                vx=spd * math.cos(escape_ang),
                vy=spd * math.sin(escape_ang),
                wz=0.0,
                finished=False,
            )

        steer = sector_angles[best_idx]
        # 若目标方向本身无阻塞，直接精确对准 goal_rel 消除 5° 扇区量化误差
        goal_sector_idx = min(
            range(n), key=lambda idx: abs(wrap_angle(sector_angles[idx] - goal_rel))
        )
        if not blocked[goal_sector_idx] and abs(wrap_angle(steer - goal_rel)) < math.radians(10.0):
            steer = goal_rel

        self._prev_steer = steer
        avoiding = abs(wrap_angle(steer - goal_rel)) > math.radians(12.0)
        path_min = self._min_in_cone(sector_angles, sector_dists, steer, math.radians(30.0))

        return self._compute_holonomic_cmd(
            steer=steer,
            dist=dist,
            max_spd=max_spd,
            path_min=path_min,
            inflate_r=inflate_r,
            avoiding=avoiding,
        )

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
        max_spd: float,
        path_min: Optional[float],
        inflate_r: float,
        avoiding: bool,
    ) -> NavStepResult:
        # 按距目标距离平滑减速
        v = min(max_spd, max(0.08, dist * 1.15))

        # 按行进方向障碍物距离进一步降速
        slow_dist = inflate_r + 0.45
        if path_min is not None and path_min < slow_dist:
            denom = max(0.1, slow_dist - inflate_r * 0.7)
            ratio = (path_min - inflate_r * 0.7) / denom
            v *= max(0.25, min(1.0, ratio))

        # 大幅转向时降低平移速度，优先把车头转过去
        if abs(steer) > math.radians(100.0):
            v *= 0.45

        vx = v * math.cos(steer)
        vy = v * math.sin(steer)
        wz = max(-1.0, min(1.0, 1.25 * steer))
        if abs(steer) < math.radians(4.0):
            wz = 0.0

        self.steer_angle_deg = math.degrees(steer)
        if avoiding:
            self.state = "avoiding"
            obs_txt = f"{self.min_obstacle_dist:.2f}m" if self.min_obstacle_dist is not None else "--"
            self.message = f"雷达绕障中（最近障碍 {obs_txt}，剩余 {dist:.2f}m）"
        else:
            self.state = "navigating"
            self.message = f"自主导航中（剩余 {dist:.2f}m）"

        return NavStepResult(vx=vx, vy=vy, wz=wz, finished=False)
