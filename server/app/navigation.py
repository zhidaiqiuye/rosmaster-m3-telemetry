"""Short-range, obstacle-free point control in the console odometry frame."""
import math


class PointGoal:
    def __init__(self, owner, points, config, now):
        self.owner = owner
        self.pulse = self.progress_at = self.started = now
        self.best = math.inf
        self.last_position = None
        self.still_since = None
        self.index = 0
        self.status = dict(active=True, points=points, index=0, **points[0],
                           remaining=None, message="正在导航")
        offset = math.radians(config.offsetYawDeg)
        c, s = math.cos(offset), math.sin(offset)
        self.route = []
        for point in points:
            dx, dy = point["x"] - config.offsetX, point["y"] - config.offsetY
            self.route.append((dx * c + dy * s, dy * c - dx * s))
        self.scale = config.speedScale

    def finish(self, message):
        self.status.update(active=False, message=message)
        return (0.0, 0.0, 0.0)

    def step(self, pose, now):
        if now - self.pulse > 0.5:
            return self.finish("导航心跳超时")
        pos = pose["x"], pose["y"]
        if self.last_position and math.dist(pos, self.last_position) > 0.2:
            return self.finish("定位跳变，已中止")
        if self.last_position is None:
            previous = pos
            for target in self.route:
                if not math.dist(previous, target) <= 10:
                    return self.finish("单段路线不能超过 10 m")
                previous = target
        self.last_position = pos
        while True:
            tx, ty = self.route[self.index]
            dx, dy = tx - pos[0], ty - pos[1]
            distance = math.hypot(dx, dy)
            final = self.index == len(self.route) - 1
            if final or distance > 0.05:
                break
            self.index += 1
            self.status.update(index=self.index, **self.status["points"][self.index])
            self.best = math.inf
            self.started = self.progress_at = now
        self.status["remaining"] = round(distance, 3)
        if now - self.started > 90:
            return self.finish("单段导航超时，已中止")
        if distance <= 0.05:
            if now - self.progress_at > 3:
                return self.finish("未能确认停车，已中止")
            self.status["message"] = "正在停车"
            if math.hypot(pose["vx"], pose["vy"]) < 0.025 and abs(pose["wz"]) < 0.05:
                if self.still_since is None:
                    self.still_since = now
                if now - self.still_since >= 0.25:
                    return self.finish("已到达并停车")
            else:
                self.still_since = None
            return (0.0, 0.0, 0.0)
        self.still_since = None
        if distance < self.best - 0.01:
            self.best, self.progress_at = distance, now
        if now - self.progress_at > 3:
            return self.finish("未接近目标，已中止")
        # Transform map displacement to the current body frame without turning.
        c, s = math.cos(pose["yaw"]), math.sin(pose["yaw"])
        gain = min(0.25 / distance, 1.2 * self.scale)
        self.status["message"] = f"前往第 {self.index + 1}/{len(self.route)} 点"
        return (gain * (dx * c + dy * s), gain * (dy * c - dx * s), 0.0)
