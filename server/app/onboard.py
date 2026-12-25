import math
from types import SimpleNamespace
from uuid import uuid4

from .laser import Laser, MAX_AGE, STOP_MARGIN, departure_clear
from .navigation import PointGoal

ZERO = (0., 0., 0.)
LEASE = .5
HEARTBEAT_GRACE = 2.0


def number(v, limit):
    if type(v) not in (int, float) or not -limit <= v <= limit:
        raise ValueError('参数越界')
    return v


def point(p):
    return {k: number(p[k], 10000) for k in ('x', 'y')}


class Controller:
    def __init__(self, robot):
        self.robot = robot
        self.laser = Laser()
        self.pose = self.goal = None
        self.odom_at = self.stamp = self.still = None
        self.offset = math.inf
        self.conflict = True
        self.reset()

    def reset(self):
        self.epoch = uuid4().hex
        self.seq = -1
        self.armed = False
        self.manual = self.velocity = ZERO
        self.deadline = 0

    @property
    def active(self):
        return self.goal is not None and self.goal.status['active']

    def stop(self, reason, outcome='fault'):
        if self.active:
            self.goal.finish(reason, outcome)
        self.reset()
        return ZERO

    def odometry(self, pose, stamp, now):
        if (not all(math.isfinite(pose[k]) for k in ('x','y','yaw','vx','vy','wz'))
                or not math.isfinite(stamp) or stamp <= 0
                or (self.stamp is not None and stamp <= self.stamp)):
            return
        self.offset = min(self.offset, now-stamp)
        if now-stamp-self.offset > .15:
            return
        if self.odom_at is None or now-self.odom_at >= MAX_AGE:
            if self.active:
                self.stop('车端里程计超时')
            self.still = None
        if math.hypot(pose['vx'], pose['vy']) > .01 or abs(pose['wz']) > .03:
            self.still = None
        elif self.still is None:
            self.still = now
        self.pose, self.stamp, self.odom_at = pose, stamp, now

    def scan(self, data, now):
        if self.active and self.laser.problem(now):
            self.stop(self.laser.problem(now))
        self.laser.ingest(data, now)
        if self.active and self.laser.problem(now):
            self.stop(self.laser.problem(now))

    def problem(self, now):
        if self.conflict:
            return '请检查 /cmd_vel 发布者和底盘订阅'
        if self.odom_at is None or now-self.odom_at >= MAX_AGE:
            return '车端里程计超时'
        return self.laser.problem(now)

    def report(self, now):
        error = self.problem(now)
        if not self.active and not error:
            if self.laser.closest is None:
                error = '等待有效雷达回波'
            elif self.still is None or now-self.still < .5 or self.manual != ZERO:
                error = '等待车端停稳'
        return dict(robot=self.robot, epoch=self.epoch, issued=now, error=error, conflict=self.conflict,
                    heartbeatGrace=HEARTBEAT_GRACE, directMode=True, stopMargin=STOP_MARGIN, startMargin=STOP_MARGIN, rectangularPlan=True, fixedRoute=True, edgeStopOnly=True,
                    nav=self.goal.status if self.goal else None, velocity=self.velocity)

    def command(self, msg, now):
        if msg.get('robot') != self.robot:
            return
        op = msg.get('op')
        if op == 'stop':
            return self.stop('已取消导航', 'cancelled')
        # Echo Jetson monotonic time so queued packets cannot extend the lease.
        if (msg.get('epoch') != self.epoch or type(msg.get('seq')) is not int
                or msg['seq'] <= self.seq or not 0 <= now-msg['issued'] < LEASE):
            return
        self.seq = msg['seq']
        expired = (self.active or self.manual != ZERO) and now >= self.deadline
        if expired:
            self.expire_lease(now)
            # Only a new status echoed after expiry can restart this same run.
            if not self.active or msg['issued'] < self.deadline:
                return ZERO
        if op == 'manual' and not self.active and not self.conflict:
            x, y, z = msg['velocity']
            self.manual = number(x, 1), number(y, 1), number(z, 3)
            self.deadline = msg['issued'] + LEASE
        elif op == 'start' and not self.active and self.manual == ZERO:
            if self.report(now)['error'] or not 1 <= len(msg['points']) <= 64:
                return
            speed = number(msg['speed'], .25)
            avoidance = msg.get('avoidance', True)
            if type(avoidance) is not bool or speed < .05 or not isinstance(msg['runId'], str):
                return
            cfg = SimpleNamespace(offsetX=number(msg['offsetX'], 10000),
                                  offsetY=number(msg['offsetY'], 10000),
                                  offsetYawDeg=number(msg['offsetYawDeg'], 360),
                                  speedScale=number(msg['speedScale'], 1.5))
            if cfg.speedScale < .5:
                return
            origin = point(msg['origin']) if msg.get('origin') is not None else None
            self.goal = PointGoal(self.robot, [point(p) for p in msg['points']], cfg,
                                  now, speed, origin, self.laser if avoidance else None)
            self.goal.status.update(runId=msg['runId'], message='等待平台确认')
            error = self.goal.prepare((self.pose['x'], self.pose['y']))
            if error:
                return self.stop(error)
            if not avoidance:
                # Direct mode has no planner. Check its initial direction before arming.
                tx, ty = self.goal.route[0]
                dx, dy = tx-self.pose['x'], ty-self.pose['y']
                c, s = math.cos(self.pose['yaw']), math.sin(self.pose['yaw'])
                scale = min(1., .10 / max(math.hypot(dx, dy), 1e-9))
                ahead = (scale*(c*dx+s*dy), scale*(c*dy-s*dx))
                if not departure_clear(ahead, self.laser.points + self.laser.blind):
                    return self.stop('直线起步方向安全余量不足')
            self.deadline = msg['issued'] + LEASE
        elif op == 'pulse' and self.active and msg.get('runId') == self.goal.status['runId']:
            if expired:
                self.goal.progress_at += now - self.deadline
                self.goal.still_since = None
            self.armed = True
            self.goal.pulse = now
            self.deadline = msg['issued'] + LEASE
        if expired:
            return ZERO

    def expire_lease(self, now):
        if not self.active or not self.armed or now >= self.deadline + HEARTBEAT_GRACE:
            return self.stop('车端通信心跳超时')
        error = self.problem(now)
        if error:
            return self.stop(error)
        self.velocity = ZERO
        self.goal.status['message'] = '车端心跳超时，已请求停车，等待恢复（最多 2 秒）'
        return ZERO

    def tick(self, now):
        if self.conflict or now >= self.deadline:
            if self.active or self.manual != ZERO:
                return self.stop('底盘连接异常') if self.conflict else self.expire_lease(now)
            return ZERO
        if not self.active:
            self.velocity = self.manual
            return self.velocity
        error = self.problem(now)
        if error:
            return self.stop(error)
        if not self.armed:
            return ZERO
        self.goal.brake = False
        target = self.goal.step(self.pose, now, self.odom_at)
        if not self.active:
            self.reset()
        elif target == ZERO:
            self.velocity = ZERO
        else:
            delta = math.dist(target, self.velocity)
            ratio = min(1., .032 / delta) if delta else 1.
            self.velocity = tuple(a + ratio*(b-a) for a,b in zip(self.velocity, target))
        return self.velocity
