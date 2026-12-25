import math
import sys
import time
from pathlib import Path

from fastapi.testclient import TestClient

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from app.laser import Laser, clear, margin_for, plan, smooth_route
from app.main import create_app
from app.models import ConnectionConfig, RobotConfig
from app.navigation import PointGoal


def scan(stamp=1, frame='base_link'):
    return dict(header=dict(frame_id=frame, stamp=dict(sec=stamp,nanosec=0)),
                angle_min=0, angle_increment=math.tau/360, range_min=.05, range_max=12,
                ranges=[3.]*360)


def test_stop_zone_body_edges_corners_and_multiple_returns():
    laser = Laser()
    for sx in (-1, 1):
        for sy in (-1, 1):
            for x,y in ((.175, 0), (0, .15), (.155, .14)):
                laser.update([(sx*x, sy*y)], 1)
                assert '5 cm' in laser.problem(1)
                laser.update([(sx*(x+.001), sy*(y+.001))], 2)
                assert laser.problem(2) is None
    laser.update([(0, .16), (.175, 0)], 3)
    assert '5 cm' in laser.problem(3)


def test_laser_geometry_and_protection():
    laser = Laser()
    laser.ingest(scan(frame='laser'), 1)
    assert laser.problem(1)
    laser.static_tf({'transforms':[dict(header=dict(frame_id='base_link'),child_frame_id='laser',
        transform=dict(translation=dict(x=.1,y=.1), rotation=dict(x=0,y=0,z=2**-.5,w=2**-.5)))]})
    laser.ingest(scan(2, 'laser'), 2)
    assert not laser.problem(2)
    assert math.dist(laser.points[0],(.1,3.1)) < 1e-5
    assert laser.problem(2.36)
    laser.ingest(scan(2), 2.5)
    assert laser.problem(2.5)
    partial = scan(3)
    partial["ranges"][80:101] = [None]*21
    laser.ingest(partial, 3)
    assert not laser.problem(3) and laser.blind
    assert not clear((0,0), (0,1), laser.blind)
    for i, values in enumerate(([None]*360, [0]*360, [1.]*180, [float('inf')]*360, [.17]+[1.]*359),4):
        laser.ingest(dict(scan(i),ranges=values),i)
        assert laser.problem(i)


def test_astar_routes_around_wall_and_rejects_blockage():
    start, end = (0, 0), (2.4, 0)
    wall = [(1.2, i*.035) for i in range(-6,7)]
    path = plan(start,end,wall)
    assert len(path)>1 and path[-1]==end
    assert all(clear(a,b,wall) for a,b in zip([start]+path,path))
    assert not plan(start,(1.2,0),wall)
    ring = [(math.cos(i*.1), math.sin(i*.1)) for i in range(63)]
    assert not plan(start,end,ring)


def test_curve_reduces_length_and_heading_change_without_cutting_wall():
    start, bend, end = (0, 0), (1.2, .8), (2.4, 0)
    wall = [(1.2, i*.035) for i in range(-6,7)]
    route = [start] + plan(start, end, wall)
    assert len(route) > 5 and route[-1] == end
    assert math.fsum(map(math.dist, route, route[1:])) < 2*math.dist(start,bend)
    headings = [math.atan2(y2-y, x2-x) for (x,y),(x2,y2) in zip(route,route[1:])]
    assert max(abs(a-b) for a,b in zip(headings, headings[1:])) < .15
    assert all(clear(a,b,wall) for a,b in zip(route, route[1:]))
    assert plan(start, end, []) == [end]
    # A tight inside corner has no room for a blend. Keep the validated bend.
    bend, end = (1., 0.), (1., 1.)
    tight = [(.77, .205)]
    assert clear(start,bend,tight) and clear(bend,end,tight)
    assert smooth_route(start,[bend,end],tight) == [bend,end]


def test_replan_with_close_obstacle_and_one_side_blocked():
    start, end = (0., 0.), (2., 0.)
    wall = [(.46, j*.035) for j in range(-5, 6)]
    for sign in (-1, 1):
        obstacles = wall + [(x*.04, sign*.55) for x in range(-12, 55)]
        path = plan(start, end, obstacles)
        assert len(path) > 1 and path[-1] == end
        assert any(sign*y < -.375 for x,y in path)
        assert all(clear(a,b,obstacles) for a,b in zip([start]+path,path))


def test_mock_fixed_detour_at_rotated_map_origin(monkeypatch):
    from unittest.mock import Mock
    planner = Mock(wraps=plan)
    monkeypatch.setattr('app.navigation.plan', planner)
    app = create_app(ConnectionConfig(upstreamSource='mock'), config_path=None)
    session = app.state.runtime.fleet.get('m3-01')
    car = session._build_adapter(session.config)
    session.adapter = car
    car.connected = True
    car.mock_obstacles = [(1.2,j*.035) for j in range(-6,7)]
    car.step(.05)
    config = RobotConfig(id='m',name='m',offsetX=1,offsetY=1,offsetYawDeg=90)
    goal = PointGoal('test',[dict(x=1,y=3.4),dict(x=1.2,y=3.4)],config,0,.2,laser=car.laser)
    edge_gap = 100
    for i in range(700):
        now = i*.05
        car.step(.05)
        goal.pulse = now
        car.laser.at = session.store.odom_at = now
        cmd = session._step_goal(goal, now)
        if i==20:
            assert len(goal.status['path'])>1
        assert cmd[2]==0 and math.hypot(*cmd[:2])<.201
        car.target_vx,car.target_vy,_ = cmd
        for p in car.mock_obstacles:
            edge_gap = min(edge_gap, max(abs(p[0]-car.x)-.125, abs(p[1]-car.y)-.10))
        if not goal.status['active']:
            break
    assert goal.status['outcome']=='success' and edge_gap > margin_for(.2)
    assert planner.call_count == 2 and goal.status['replans'] == 0
    assert len(goal.status['arrivals'])==2
    assert math.dist((car.x,car.y),(2.4,-.2))<.05


def test_laser_loss_stops_and_releases():
    app = create_app(ConnectionConfig(upstreamSource='mock'), config_path=None)
    with TestClient(app) as client, client.websocket_connect('/ws') as ws:
        s = app.state.runtime.fleet.get('m3-01')
        ws.send_json(dict(type='navigate',robotId='m3-01',x=2.4,y=0,avoidance=True))
        time.sleep(.2)
        assert s.navigating and len(s.goal.path)>1
        s.adapter.laser.update = lambda *args: None
        for _ in range(10):
            ws.send_json(dict(type='nav_pulse',robotId='m3-01'))
            time.sleep(.06)
        assert not s.navigating and s.guard.holder_id is None
        assert '雷达断流' in s.goal.status['message']
        assert s.adapter.target_vx==s.adapter.target_vy==0
        assert not s.navigate('a',[dict(x=1,y=0)])[0]


def test_body_sweep_at_speed_and_diagonal():
    start = (0., 0.)
    assert clear(start, (1., 0.), [(.5, .21)])
    assert not clear(start, (0., 1.), [(.21, .5)])
    assert clear(start, (1., 1.), [(0., .5)])
    assert not clear(start, (1., 1.), [(0., .4)])
    assert margin_for(.2) > margin_for(.05) >= .10
    assert clear(start, (1., 0.), [(.5, .25)], margin_for(.05))
    assert not clear(start, (1., 0.), [(.5, .25)], margin_for(.2))
