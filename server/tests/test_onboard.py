import asyncio
import json
import math
import sys
import time
from pathlib import Path
from unittest.mock import AsyncMock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from app.fleet import RobotSession
from app.models import RobotConfig
from app.onboard import Controller, ZERO
from app.laser import margin_for


def sensors(c, t, x=0., y=0., vx=0., vy=0.):
    c.odometry(dict(x=x, y=y, yaw=0., vx=vx, vy=vy, wz=0.), t+10, t)
    c.laser.update([(1.2-x, j*.035-y) for j in range(-6,7)], t)


def ready():
    c = Controller('m3-03')
    c.conflict = False
    for i in range(11):
        sensors(c, i*.1)
    return c


def packet(c, op, seq, t):
    return dict(op=op, seq=seq, robot=c.robot, issued=t, epoch=c.epoch, runId='r',
                points=[dict(x=2.4, y=0)], speed=.2, speedScale=1,
                offsetX=0, offsetY=0, offsetYawDeg=0)


def running():
    c = ready()
    c.command(packet(c, 'start', 1, 1), 1)
    assert c.active and c.tick(1) == ZERO
    c.command(packet(c, 'pulse', 2, 1), 1)
    assert c.tick(1) != ZERO
    return c


def test_local_detour_and_arrival():
    c = running()
    x = y = 0.
    assert len(c.goal.path) > 5
    for i in range(1, 1501):
        now = 1+i*.02
        vx, vy, _ = c.velocity
        x, y = x+vx*.02, y+vy*.02
        sensors(c, now, x, y, vx, vy)
        assert all(max(abs(px)-.125, abs(py)-.10) > margin_for(.2) for px, py in c.laser.points)
        if 1.0 < x < 1.4:
            assert math.isclose(math.hypot(vx, vy), .2, abs_tol=.001)
        if i % 6 == 0:
            c.command(packet(c, 'pulse', i, now), now)
        v = c.tick(now)
        assert math.hypot(*v) <= .200001 and v[2] == 0
        if not c.active:
            break
    assert c.goal.status['outcome'] == 'success' and v == ZERO
    assert c.goal.status['arrivals'][0]['error'] <= .05


def test_direct_keeps_emergency_stop():
    c = ready()
    c.command(dict(packet(c, 'start', 1, 1), avoidance=False), 1)
    c.command(packet(c, 'pulse', 2, 1), 1)
    vx, vy, wz = c.tick(1)
    assert vx > 0 and vy == wz == 0 and not c.goal.path
    assert c.goal.status['avoidance'] is False
    c.laser.update([(.176, 0)], 1.05)
    assert c.tick(1.05) != ZERO and c.active
    c.laser.update([(.175, 0)], 1.1)
    assert c.tick(1.1) == ZERO and not c.active
    assert '5 cm' in c.goal.status['message']


def waiting():
    c = running()
    sensors(c, 1.3)
    sensors(c, 1.5)
    assert c.tick(1.5) == ZERO and c.active
    assert '等待恢复' in c.goal.status['message']
    return c


def test_resume_same_route_before_deadline():
    c = waiting()
    epoch, goal, path = c.epoch, c.goal, c.goal.path.copy()
    for msg in (packet(c, 'pulse', 3, 1.49), packet(c, 'pulse', 2, 1.51),
                dict(packet(c, 'pulse', 4, 1.51), runId='wrong'),
                dict(packet(c, 'pulse', 5, 1.51), epoch='wrong')):
        c.command(msg, 1.52)
        assert c.tick(1.52) == ZERO and c.active and c.deadline == 1.5
    for i in range(16, 35):
        sensors(c, i/10)
        assert c.tick(i/10) == ZERO and c.active
    assert c.command(packet(c, 'pulse', 6, 3.48), 3.49) == ZERO
    assert 0 < math.hypot(*c.tick(3.49)) <= .032001
    assert c.epoch == epoch and c.goal is goal and goal.path == path


def test_grace_deadline_cannot_revive_run():
    for command_first in (True, False):
        c = waiting()
        late = packet(c, 'pulse', 3, 3.49)
        for i in range(16, 36):
            sensors(c, i/10)
        if command_first:
            c.command(late, 3.5)
        assert c.tick(3.5) == ZERO and not c.active
        assert c.goal.status['message'] == '车端通信心跳超时'
        c.command(late, 3.51)
        assert c.tick(3.52) == ZERO and not c.active


def test_grace_never_masks_fault_or_cancel():
    for kind in ('stop', 'conflict', 'near', 'odom', 'laser'):
        c = waiting()
        pulse = packet(c, 'pulse', 3, 1.85)
        if kind == 'stop':
            c.command(dict(op='stop', robot=c.robot), 1.51)
        elif kind == 'conflict':
            c.conflict = True
        elif kind == 'near':
            c.laser.update([(.17, 0)], 1.51)
        elif kind == 'odom':
            c.laser.update([(1., 0)], 1.7)
        else:
            c.odometry(c.pose, 11.7, 1.7)
        assert c.tick(1.86 if kind in ('odom', 'laser') else 1.52) == ZERO and not c.active
        c.command(pulse, 1.87)
        assert not c.active


def test_local_sensor_loss_obstacle_and_stop():
    for kind in ('laser', 'odom', 'near', 'stop', 'conflict'):
        c = running()
        if kind == 'laser':
            c.odometry(c.pose, 11.2, 1.2)
        elif kind == 'odom':
            c.laser.update([(2,0)], 1.2)
        elif kind == 'near':
            c.laser.update([(.17,0)], 1.2)
        elif kind == 'conflict':
            c.conflict = True
        else:
            c.command(dict(op='stop', robot=c.robot), 1.1)
        assert c.tick(1.36 if kind in ('laser','odom') else 1.21) == ZERO
        assert not c.active


def test_manual_exclusion_and_timeout():
    c = running()
    c.command(dict(packet(c, 'manual', 3, 1), velocity=[.5,0,0]), 1)
    assert c.manual == ZERO
    c.stop('test')
    c.command(dict(packet(c, 'manual', 4, 1), velocity=[.1,0,0]), 1)
    assert c.tick(1.1) == (.1,0,0) and c.tick(1.5) == ZERO


def test_gateway_handshake_no_direct_twist():
    async def check(avoidance):
        c = ready()
        cfg = RobotConfig(id=c.robot, name='car', upstreamSource='rosbridge', odomSource='odom_raw')
        s = RobotSession(cfg, None, lambda: 50, AsyncMock())
        a = s.adapter = s._build_adapter(cfg)
        a.connected = True
        a._send_json = AsyncMock()
        s.store.update_odom(**c.pose)
        args = ('web', [dict(x=2.4, y=0)])
        assert not s.navigate(*args)[0]
        def report(stamp=1.):
            a._handle_publish('/m3_nav/status', dict(data=json.dumps(c.report(stamp))))
        report()
        assert a.remote.pop('directMode')
        assert not s.navigate(*args, avoidance=False)[0]
        a.remote['directMode'] = True
        assert s.navigate(*args, avoidance=avoidance)[0]
        base = time.monotonic()
        for i, op in enumerate(('start','pulse')):
            await s._remote_tick(s.goal, base+i*.05)
            data = a._send_json.await_args.args[0]
            assert data['topic'] == '/m3_nav/command'
            cmd = json.loads(data['msg']['data'])
            assert cmd['op'] == op
            c.command(cmd, 1+i*.05)
            if i == 0:
                report(1.04)
                s.goal.pulse = base+.05
        assert c.tick(1.05) != ZERO
        assert c.goal.status['avoidance'] is avoidance
        assert (len(c.goal.path) > 1) is avoidance
        # A duplicate status must not consume the pending browser pulse.
        previous = a.remote_at
        report(1.04)
        report(1.01)
        assert a.remote_at == previous
        s.goal.pulse = base+.1
        await s._remote_tick(s.goal, base+.1)
        assert a._send_json.await_count == 2
        report(1.14)
        await s._remote_tick(s.goal, base+.14)
        assert a._send_json.await_count == 3
        assert json.loads(a._send_json.await_args.args[0]['msg']['data'])['issued'] == 1.14
        # No browser activity: never generate heartbeats from vehicle traffic alone.
        report(1.24)
        await s._remote_tick(s.goal, base+.24)
        assert a._send_json.await_count == 3
        c.stop('test')
        report(1.25)
        await s._remote_tick(s.goal, base+.25)
        assert not s.navigating and s.goal.status['message'] == 'test'
    asyncio.run(check(True))
    asyncio.run(check(False))


def test_start_margin_matches_edge_for_both_modes():
    for avoid in (True, False):
        for point, allowed in [((0., .15), False), ((0., .151), True),
                               ((-.175, 0.), False), ((-.176, 0.), True),
                               ((-.155, .14), False), ((-.156, .14), True)]:
            c = ready()
            c.laser.update([point], 1)
            c.command(dict(packet(c, 'start', 1, 1), avoidance=avoid), 1)
            c.command(packet(c, 'pulse', 2, 1), 1)
            assert (c.tick(1) != ZERO) == allowed, (avoid, point)


def test_direct_still_checks_departure_sweep():
    c = ready()
    c.laser.update([(.20, 0.)], 1)
    c.command(dict(packet(c, 'start', 1, 1), avoidance=False), 1)
    assert not c.active


def test_blocked_wait_resume_and_timeout():
    for remove in (True, False):
        c = ready()
        c.laser.update([(2.4, 0.)], 1)
        c.command(packet(c, 'start', 1, 1), 1)
        c.command(packet(c, 'pulse', 2, 1), 1)
        assert c.tick(1) == ZERO and c.active
        assert '停车等待' in c.goal.status['message']
        for i in range(1, 103):
            t = 1+i*.1
            sensors(c, t)
            c.laser.update([(4., 0.)] if remove and i >= 35 else [(2.4, 0.)], t)
            c.command(packet(c, 'pulse', 2+i, t), t)
            velocity = c.tick(t)
            if not c.active or velocity != ZERO:
                break
        if remove:
            assert c.active and velocity[0] > 0 and i >= 40
        else:
            assert not c.active and velocity == ZERO and '10 秒超时' in c.goal.status['message']


def test_wait_never_overrides_emergency_or_sensor_fault():
    for blocked in (True, False):
        c = ready()
        c.laser.update([(2.4, 0.)], 1)
        c.command(packet(c, 'start', 1, 1), 1)
        c.command(packet(c, 'pulse', 2, 1), 1)
        assert c.tick(1) == ZERO and c.active and c.goal.brake
        if blocked:
            c.laser.update([(0., .15)], 1.02)
            assert c.tick(1.02) == ZERO and not c.active
        else:
            c.odometry(c.pose, 11.2, 1.2)
            assert c.tick(1.37) == ZERO and not c.active


def test_fixed_route_only_stops_at_edge(monkeypatch):
    c = running()
    path = c.goal.path.copy()

    def unexpected_plan(*args):
        raise AssertionError('route already acquired')

    monkeypatch.setattr('app.navigation.plan', unexpected_plan)
    for i, x in enumerate((2.4, .28, .176), 1):
        t = 1 + i*.02
        c.laser.update([(x, 0.)], t)
        assert c.tick(t) != ZERO and c.goal.path == path
        assert c.goal.wait_since is None and c.goal.status['replans'] == 0
    c.laser.update([(.175, 0.)], 1.08)
    assert c.tick(1.08) == ZERO and not c.active
    assert '5 cm' in c.goal.status['message']
    sensors(c, 1.1)
    assert c.tick(1.1) == ZERO and not c.active


def test_cruise_in_passage_and_rotated_body():
    for yaw in (0., math.pi/2):
        c = ready()
        c.pose['yaw'] = yaw
        walls = [(x*.05, side*.30) for x in range(-5, 55) for side in (-1, 1)]
        if yaw:
            walls = [(y, -x) for x, y in walls]
        c.laser.update(walls, 1)
        c.command(packet(c, 'start', 1, 1), 1)
        c.command(packet(c, 'pulse', 2, 1), 1)
        for i in range(12):
            t = 1+i*.02
            c.laser.update(walls, t)
            velocity = c.tick(t)
        # 60 cm fits the width with this margin, but not the length.
        if yaw:
            assert velocity == ZERO and c.active
        else:
            assert math.isclose(math.hypot(*velocity), .2)
        assert c.goal.status['speed'] == .2


def test_gateway_grace():
    async def check(case):
        c = ready()
        cfg = RobotConfig(id=c.robot, name='car', upstreamSource='rosbridge', odomSource='odom_raw')
        s = RobotSession(cfg, None, lambda: 50, AsyncMock())
        a = s.adapter = s._build_adapter(cfg)
        a.connected = True
        a.onboard_send = AsyncMock()
        s.store.update_odom(**c.pose)
        a.remote, a.remote_at = c.report(1.), time.monotonic()
        if case == 'legacy':
            a.remote.pop('heartbeatGrace')
        assert s.navigate('web', [dict(x=2.4, y=0)])[0]
        g = s.goal
        t = g.pulse
        await s._remote_tick(g, t)
        a.remote.update(nav=dict(g.status), issued=1.1)
        g.pulse = t+.1
        await s._remote_tick(g, t+.1)
        assert a.onboard_send.await_count == 2
        a.connected = case == 'send'
        if case == 'send':
            a.remote_at = t+.7
            a.remote['issued'] = 1.7
            a.onboard_send.side_effect = ConnectionError()
        if case != 'browser':
            g.pulse = t+.7
        await s._remote_tick(g, t+.7)
        if case in ('legacy', 'browser'):
            assert not s.navigating
            return
        assert s.navigating and '等待' in g.status['message']
        assert g.last_echo_at == t+.1
        a.connected = True
        g.pulse = a.remote_at = t+(2.7 if case in ('timeout','send') else 2.)
        a.remote['issued'] = 3.
        if case == 'epoch':
            a.remote['epoch'] = 'new'
        await s._remote_tick(g, g.pulse)
        assert s.navigating == (case == 'resume')
        if s.navigating:
            a.onboard_send.assert_awaited_with('pulse', runId=g.status['runId'])
    for case in ('resume', 'timeout', 'epoch', 'legacy', 'browser', 'send'):
        asyncio.run(check(case))
