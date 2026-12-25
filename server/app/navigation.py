"""Short-range omnidirectional waypoint control in the console odometry frame."""
import math
from uuid import uuid4

from .laser import clear, departure_point, in_stop_zone, margin_for, plan, transform


class PointGoal:
    def __init__(self, owner, points, config, now, speed=0.25, origin=None, laser=None):
        self.laser = laser
        self.scan_number = -1
        self.leg = -1
        self.path = []
        self.brake = False
        self.retry_after = 0.0
        self.wait_since = None
        self.wait_reason = ''
        self.obstacles = []
        self.memory = {}
        self.owner = owner
        self.speed = speed
        self.start_time = now
        self.origin = origin
        self.plan = []
        self.last_sample = None
        self.odom_hold = False
        self.recovery_at = None
        self.last_stamp = None
        self.min_offset = None
        self.odom_source = None
        self.sum_sq = 0.0
        self.pulse = self.progress_at = self.started = now
        self.best = math.inf
        self.last_position = None
        self.still_since = None
        self.index = 0
        self.status = dict(active=True, avoidance=laser is not None, path=[], replans=0, runId=uuid4().hex, speed=speed, elapsed=0,
                           outcome="running", samples=0, rmse=0, peak=0, arrivals=[], points=points, index=0, **points[0],
                           remaining=None, message="正在导航")
        offset = math.radians(config.offsetYawDeg)
        c, s = math.cos(offset), math.sin(offset)
        self.transform = (config.offsetX, config.offsetY, c, s)
        self.route = []
        for point in points:
            dx, dy = point["x"] - config.offsetX, point["y"] - config.offsetY
            self.route.append((dx * c + dy * s, dy * c - dx * s))
        self.scale = config.speedScale

    def world(self, pos):
        x, y, c, s = self.transform
        return dict(x=x + c * pos[0] - s * pos[1], y=y + s * pos[0] + c * pos[1])

    def prepare(self, pos):
        start = self.world(pos)
        origin = self.origin or start
        if math.hypot(start["x"] - origin["x"], start["y"] - origin["y"]) > 0.05:
            return "请先回到原路线起点 5 cm 内"
        self.status.update(origin=origin, actualStart=start)
        self.plan = [origin, *self.status["points"]]
        self.times = [0.0]
        for a, b in zip(self.plan, self.plan[1:]):
            length = math.hypot(b["x"] - a["x"], b["y"] - a["y"])
            if not length <= 10:
                return "单段路线不能超过 10 m"
            self.times.append(self.times[-1] + length / self.speed)
        self.status["schedule"] = [round(t, 3) for t in self.times[1:]]
        self.status["planIndex"] = 0

    def sample(self, pos, elapsed):
        # The reference clock advances independently of actual waypoint arrivals.
        i = self.status["planIndex"]
        while i + 2 < len(self.times) and elapsed >= self.times[i + 1]:
            i += 1
        a, b = self.plan[i:i + 2]
        dt = self.times[i + 1] - self.times[i]
        ratio = min(1.0, max(0.0, (elapsed - self.times[i]) / dt)) if dt else 1.0
        planned = {k: a[k] + ratio * (b[k] - a[k]) for k in ("x", "y")}
        actual = self.world(pos)
        error = math.hypot(actual["x"] - planned["x"], actual["y"] - planned["y"])
        self.sum_sq += error ** 2
        n = self.status["samples"] + 1
        self.status.update(samples=n, planIndex=i, elapsed=round(elapsed, 3),
                           planned=planned, actual=actual, deviation=round(error, 5),
                           rmse=round(math.sqrt(self.sum_sq / n), 5),
                           peak=max(self.status["peak"], round(error, 5)))

    def arrive(self, distance):
        t = self.status["elapsed"]
        self.status["arrivals"].append(dict(actual=self.status["actual"], time=t,
            error=round(distance, 5), delay=round(t - self.status["schedule"][self.index], 3)))

    def finish(self, message, outcome="fault"):
        self.status.update(active=False, message=message.removesuffix("，已中止"), outcome=outcome)
        return (0.0, 0.0, 0.0)

    def hold(self, now, reason):
        self.brake = True
        if self.wait_since is None:
            self.wait_since = now
        self.wait_reason = reason
        self.retry_after = now + .5
        self.status['message'] = reason + '，停车等待，通道恢复后自动继续'

    def steer(self, pos, pose, now):
        self.brake = False
        if self.leg != self.index:
            self.leg = self.index
            self.path = []
            self.status['path'] = []
            self.wait_since = None
        changed = self.scan_number != self.laser.generation
        if changed:
            self.memory = {k: v for k, v in self.memory.items() if now - v[0] < .6}
            for point in self.laser.points:
                x, y = transform(point, pose)
                self.memory[round(x/.04), round(y/.04)] = now, (x, y)
            self.scan_number = self.laser.generation
        if self.wait_since is not None:
            if now - self.wait_since >= 10:
                return self.wait_reason + '，等待 10 秒超时'
            if not changed or now < self.retry_after:
                self.brake = True
                return

        # This chassis translates without turning. Rotate the scene into the
        # current body axes, keeping the stored route in odometry coordinates.
        c, s = math.cos(pose['yaw']), math.sin(pose['yaw'])

        def local(point):
            x, y = point[0]-pos[0], point[1]-pos[1]
            return c*x+s*y, c*y-s*x

        start = (0., 0.)
        # Freeze the scene for corner shortcuts once a path is acquired.
        if not self.path:
            self.obstacles = [p for _, p in self.memory.values()]
            self.obstacles.extend(transform(p, pose) for p in self.laser.blind)
        obstacles = [local(p) for p in self.obstacles]
        margin = margin_for(self.speed)
        # Acquire a route once per leg. Live scans still feed the independent emergency stop.
        if not self.path:
            target = local(self.route[self.index])
            if any(in_stop_zone(*p) for p in obstacles):
                return self.hold(now, '车身周围余量不足')
            if not clear(target, target, obstacles, margin):
                return self.hold(now, '目标点被占用')
            entry = start
            if not clear(start, start, obstacles, margin):
                entry = departure_point(target, obstacles, margin)
                if entry is None:
                    return self.hold(now, '未找到安全起步方向')
            route = plan(entry, target, obstacles, margin)
            if not route or not all(clear(a, b, obstacles, margin)
                                    for a, b in zip([entry] + route, route)):
                return self.hold(now, '未找到安全通路')
            if entry != start and math.dist(entry, route[0]) > 1e-6:
                route.insert(0, entry)
            self.path = [transform(p, pose) for p in route]
            self.best = math.dist(pos, self.path[0])

        lookahead = .06 + .42 * self.speed
        index = 0
        while index + 1 < len(self.path) and math.dist(pos, self.path[index]) < lookahead:
            if math.dist(pos, self.path[index]) > .01 and not clear(
                    start, local(self.path[index + 1]), obstacles, margin + .005):
                break
            index += 1
        if index:
            del self.path[:index]
            self.best = math.inf
            self.progress_at = now
        if self.wait_since is not None:
            self.progress_at = now
            self.wait_since = None
        self.status['path'] = [self.world(p) for p in self.path]

    def rosbridge_step(self, pose, now, received, stamp):
        # Compare clock differences only: the robot and gateway may not be synchronized.
        if now - self.pulse > 0.5:
            return self.finish("导航心跳超时")
        if self.last_sample is not None and now - self.last_sample >= 0.8:
            return self.finish("里程计数据超时，800 ms 内未恢复稳定更新")
        if self.last_position and math.dist((pose["x"], pose["y"]), self.last_position) > 0.2:
            return self.finish("定位跳变")
        if self.odom_source != pose["source"]:
            if self.laser and self.odom_source is not None:
                return self.finish("避障期间定位源改变")
            if self.odom_hold:
                return self.finish("里程计恢复期间定位源改变")
            self.odom_source = pose["source"]
            self.last_stamp = self.min_offset = None
        fresh = False
        previous_stamp = self.last_stamp
        if stamp is not None and math.isfinite(stamp):
            offset = received - stamp
            self.min_offset = offset if self.min_offset is None else min(self.min_offset, offset)
            if self.last_stamp is None or stamp > self.last_stamp:
                self.last_stamp = stamp
                fresh = now - received + offset - self.min_offset < 0.15
        if self.last_sample is not None and now - self.last_sample >= 0.35:
            self.odom_hold = True
            self.still_since = None
            self.status["message"] = "里程计延迟，停车等待稳定更新"
            if fresh:
                if self.recovery_at is None or received - self.recovery_at > 0.2:
                    self.recovery_at = received
                elif received - self.recovery_at >= 0.05:
                    self.odom_hold = False
                    self.recovery_at = None
            if self.odom_hold:
                return (0.0, 0.0, 0.0)
        if previous_stamp is not None and previous_stamp == self.last_stamp:
            # Repeated or out-of-order packets cannot refresh the watchdog.
            return self.step(pose, now, self.last_sample)
        return self.step(pose, now, received)

    def step(self, pose, now, odom_at=None):
        if now - self.pulse > 0.5:
            return self.finish("导航心跳超时")
        pos = pose["x"], pose["y"]
        if self.last_position and math.dist(pos, self.last_position) > 0.2:
            return self.finish("定位跳变，已中止")
        if self.last_position is None:
            error = self.prepare(pos)
            if error:
                return self.finish(error)
        stamp = now if odom_at is None else odom_at
        if stamp != self.last_sample:
            self.sample(pos, max(0, stamp - self.start_time))
            self.last_sample = stamp
        self.last_position = pos
        while True:
            tx, ty = self.route[self.index]
            dx, dy = tx - pos[0], ty - pos[1]
            distance = math.hypot(dx, dy)
            final = self.index == len(self.route) - 1
            if final or distance > 0.05:
                break
            if len(self.status["arrivals"]) == self.index:
                self.arrive(distance)
            # A waypoint can be reached early. Release the next leg on its
            # scheduled entry into the 5 cm radius, never skipping a late waypoint.
            if now - self.start_time < self.times[self.index + 1] - 0.05 / self.speed:
                self.status.update(message="已到途经点，等待计划时刻", remaining=round(distance, 3))
                return (0.0, 0.0, 0.0)
            self.index += 1
            self.status.update(index=self.index, **self.status["points"][self.index])
            self.best = math.inf
            self.started = self.progress_at = now
        self.status["remaining"] = round(distance, 3)
        duration = self.times[self.index + 1] - self.times[self.index]
        if now - self.started > max(90, duration + 15):
            return self.finish("单段导航超时，已中止")
        if distance <= 0.05:
            if now - self.progress_at > 3:
                return self.finish("未能确认停车，已中止")
            self.status["message"] = "正在停车"
            if math.hypot(pose["vx"], pose["vy"]) < 0.025 and abs(pose["wz"]) < 0.05:
                if self.still_since is None:
                    self.still_since = now
                if stamp - self.still_since >= 0.25:
                    self.arrive(distance)
                    return self.finish("已到达并停车", "success")
            else:
                self.still_since = None
            return (0.0, 0.0, 0.0)
        self.still_since = None
        if self.laser:
            error = self.steer(pos, pose, now)
            if error:
                return self.finish(error)
            if self.brake:
                return (0., 0., 0.)
            dx, dy = self.path[0][0] - pos[0], self.path[0][1] - pos[1]
            distance = math.hypot(dx, dy)
        if distance < self.best - 0.01:
            self.best, self.progress_at = distance, now
        if now - self.progress_at > 3:
            return self.finish("未接近目标，已中止")
        # Transform map displacement to the current body frame without turning.
        c, s = math.cos(pose["yaw"]), math.sin(pose["yaw"])
        if distance <= 1e-9:
            return (0., 0., 0.)
        # Curve samples and intermediate waypoints are not stopping points.
        cruise = self.speed
        if final:
            cruise = min(cruise, 1.2 * self.scale * math.dist(pos, self.route[self.index]))
        gain = cruise / distance
        self.status["message"] = f"前往第 {self.index + 1}/{len(self.route)} 点"
        if len(self.path) > 1:
            self.status["message"] = "绕障 · " + self.status["message"]
        return (gain * (dx * c + dy * s), gain * (dy * c - dx * s), 0.0)
