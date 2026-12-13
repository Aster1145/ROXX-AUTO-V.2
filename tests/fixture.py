#!/usr/bin/env python3
"""Unit / loopback tests for the Preflight Home Lock & ENTER_MAZE workflow.

Run:            python3 tests/fixture.py           (unit tests, exit 0/1)
Loopback mode:  python3 tests/fixture.py --server [--port 18989]
                serves the real ``validate_preflight_home_lock`` over the
                repo's WebSocket bridge (ws_lite) so ``tests/sync.mjs`` can
                exercise the GCS-side protocol end to end.

Covers (per spec):
  * preflight_home_lock acceptance + P_home / P_entry math
  * rejection when the vehicle is armed or the mission state is not IDLE
  * rejection when the Holybro H-Flow lock is unhealthy (require_hflow_lock)
  * ENTER_MAZE -> EXPLORE transition (entry waypoint reached)
  * ASTAR_RTL routing via P_entry -> P_home before LAND
"""
import json
import math
import sys
import time
import types


# ------------------------------------------------------------- ROS stubs
class _Msg:
    def __init__(self, *a, **k):
        for key, val in k.items():
            setattr(self, key, val)

    def __getattr__(self, name):
        if name.startswith('__'):
            raise AttributeError(name)
        child = _Msg()
        setattr(self, name, child)
        return child

    def __call__(self, *a, **k):
        return _Msg(**k)


class _Pub:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


class _Logger:
    def info(self, *a, **k):
        pass

    def warning(self, *a, **k):
        pass

    def error(self, *a, **k):
        pass


def _stub(name, **attrs):
    mod = types.ModuleType(name)
    for k, v in attrs.items():
        setattr(mod, k, v)
    sys.modules[name] = mod
    return mod


_stub('rclpy', init=lambda **k: None, ok=lambda: True,
      shutdown=lambda: None, spin=lambda n: None)
_stub('rclpy.node', Node=object)
_stub('rclpy.qos', qos_profile_sensor_data=None)
_stub('geometry_msgs')
_stub('geometry_msgs.msg', Twist=_Msg, PoseStamped=_Msg,
      TransformStamped=_Msg, Vector3=_Msg)
_stub('nav_msgs')
_stub('nav_msgs.msg', OccupancyGrid=_Msg, Odometry=_Msg, Path=_Msg)
_stub('sensor_msgs')
_stub('sensor_msgs.msg', Image=_Msg, Imu=_Msg, LaserScan=_Msg,
      BatteryState=_Msg, NavSatFix=_Msg, Range=_Msg)
_stub('std_msgs')
_stub('std_msgs.msg', Bool=_Msg, String=_Msg, Header=_Msg)
_stub('std_srvs')
_stub('std_srvs.srv', Trigger=_Msg)
_stub('vision_msgs')
_stub('vision_msgs.msg', Detection3D=_Msg, Detection3DArray=_Msg,
      ObjectHypothesisWithPose=_Msg)
_stub('visualization_msgs')
_stub('visualization_msgs.msg', Marker=_Msg, MarkerArray=_Msg)
_stub('tf2_ros', TransformBroadcaster=_Msg)

import os  # noqa: E402
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..',
                                'src', 'airmouse_fc_bridge'))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..',
                                'src', 'airmouse_navigation'))

from airmouse_fc_bridge.gcs_telemetry_relay import (  # noqa: E402
    validate_preflight_home_lock)
from airmouse_navigation import mission_manager as mm  # noqa: E402


# ------------------------------------------------------------- fixtures
def make_manager(state=None, pose=(1.0, 2.0, 0.5, 0.0), hflow=True):
    m = mm.MissionManager.__new__(mm.MissionManager)
    m._mode = 'hw'
    m._auto_start = False
    m._takeoff_alt = 1.5
    m._takeoff_timeout = 25.0
    m._mission_timeout = 1500.0
    m._entry_reached_radius = 0.15
    m._entry_clearance_margin = 0.3
    m._entry_wait_timeout = 30.0
    m._entry_move_timeout = 45.0
    m._hflow_min_quality = 10.0
    m._hflow_max_age = 2.0
    m._cmd_pub = _Pub()
    m._state_pub = _Pub()
    m._surv_pub = _Pub()
    m._follower_pub = _Pub()
    m._planner_goal_pub = _Pub()
    m._state = state or mm.State.IDLE
    m._state_t = time.monotonic()
    m._mission_t0 = None
    m._pose = pose
    m._home = None
    m._fc = {'armed': False, 'mode': '', 'connected': True}
    m._exploration_complete = False
    m._rtl_goal_reached = False
    m._survivors = {}
    m._next_id_idx = 0
    m._det_candidates = []
    m._inspect = None
    m._lock = None
    m._scan = None
    m._flow = {'quality': 200} if hflow else {'quality': 1}
    m._flow_t = time.monotonic()
    m._tof = 1.2 if hflow else None
    m._tof_t = time.monotonic()
    m._entry_move_started = False
    m._entry_hold_t = 0.0
    m._rtl_phase = None
    m.get_logger = lambda: _Logger()
    m.get_clock = lambda: _Msg()
    return m


def lock_frame(**over):
    frame = {'type': 'preflight_home_lock', 'confirm_home': True,
             'entry_forward_m': 1.5, 'takeoff_alt_m': 1.2,
             'require_hflow_lock': True}
    frame.update(over)
    return _Msg(data=json.dumps(frame))


def state_payload(m):
    return json.loads(m._state_pub.sent[-1].data)


def goals(m):
    return [(g.pose.position.x, g.pose.position.y)
            for g in m._planner_goal_pub.sent]


# ------------------------------------------------------------- unit tests
def test_validate_rejects():
    ok, _, _ = validate_preflight_home_lock(
        {'confirm_home': True}, armed=True, mission_state='IDLE',
        hflow_healthy=True)
    assert not ok, 'must reject when armed'
    ok, reason, _ = validate_preflight_home_lock(
        {'confirm_home': True}, armed=False, mission_state='EXPLORE',
        hflow_healthy=True)
    assert not ok and 'IDLE' in reason, 'must reject non-IDLE mission state'
    ok, _, _ = validate_preflight_home_lock(
        {'confirm_home': True, 'require_hflow_lock': True}, armed=False,
        mission_state='IDLE', hflow_healthy=False)
    assert not ok, 'must reject unhealthy H-Flow when lock required'
    ok, _, _ = validate_preflight_home_lock(
        {'confirm_home': True, 'entry_forward_m': 3.0}, armed=False,
        mission_state='IDLE', hflow_healthy=True)
    assert not ok, 'must reject entry_forward_m > 2.0'
    ok, _, norm = validate_preflight_home_lock(
        {'confirm_home': True, 'entry_forward_m': 1.2}, armed=False,
        mission_state='IDLE', hflow_healthy=True)
    assert ok and norm['entry_forward_m'] == 1.0, \
        'must snap entry distance to selector values'
    # staged flow: stage 1 (home lock only, no entry)
    ok, _, norm = validate_preflight_home_lock(
        {'confirm_home': True}, armed=False, mission_state='IDLE',
        hflow_healthy=True)
    assert ok and norm['entry_forward_m'] is None, \
        'stage-1 home lock (no entry_forward_m) must be accepted'
    ok, _, norm = validate_preflight_home_lock(
        {'confirm_home': True, 'entry_forward_m': None}, armed=False,
        mission_state='IDLE', hflow_healthy=True)
    assert ok and norm['entry_forward_m'] is None, \
        'entry_forward_m null must mean home-lock-only'
    return True


def test_preflight_lock_math():
    m = make_manager(pose=(1.0, 2.0, 0.5, 0.0))
    m._on_preflight_lock(lock_frame())
    assert m._lock is not None, 'lock must be accepted when IDLE + healthy'
    hx, hy, yaw0 = m._lock['home']
    ex, ey, _ = m._lock['entry']
    assert (hx, hy, yaw0) == (1.0, 2.0, 0.0)
    assert abs(ex - 2.5) < 1e-9 and abs(ey - 2.0) < 1e-9, \
        'P_entry = P_home + 1.5 m along yaw0=0 must be +x'
    sp = state_payload(m)
    assert sp['home_locked'] is True and sp['entry_waypoint'][0] == ex

    m2 = make_manager(pose=(0.0, 0.0, 0.0, math.pi / 2))
    m2._on_preflight_lock(lock_frame())
    ex2, ey2, _ = m2._lock['entry']
    assert abs(ex2) < 1e-9 and abs(ey2 - 1.5) < 1e-9, \
        'P_entry along yaw0=pi/2 must be +y'

    # rejections
    m3 = make_manager(state=mm.State.EXPLORE)
    m3._on_preflight_lock(lock_frame())
    assert m3._lock is None, 'must reject when state != IDLE'
    m4 = make_manager(hflow=False)
    m4._on_preflight_lock(lock_frame())
    assert m4._lock is None, 'must reject unhealthy H-Flow when required'
    m5 = make_manager(hflow=False)
    m5._on_preflight_lock(lock_frame(require_hflow_lock=False))
    assert m5._lock is not None, 'must accept when require_hflow_lock=false'
    m6 = make_manager()
    m6._fc['armed'] = True
    m6._on_preflight_lock(lock_frame())
    assert m6._lock is None, 'must reject when armed'
    return True


def test_staged_flow():
    """lock home -> set entry point -> start mission (per-step gating)."""
    m = make_manager(pose=(1.0, 2.0, 0.5, 0.0))
    # stage 1: lock the home position only
    m._on_preflight_lock(lock_frame(entry_forward_m=None))
    assert m._lock is not None and m._lock['entry'] is None, \
        'stage 1 must lock home without projecting an entry'
    sp = state_payload(m)
    assert sp['home_locked'] is True and sp['entry_waypoint'] is None, \
        'telemetry must show home locked, entry pending'
    # start must be rejected until the entry point is set
    m._on_start(_Msg(data=True))
    assert m._state == mm.State.IDLE, \
        'START_MISSION must be rejected before the entry point is set'
    # stage 2: entry given later from a different pose -> keeps locked home
    m._pose = (9.0, 9.0, 0.0, 1.0)
    m._on_preflight_lock(lock_frame())
    hx, hy, yaw0 = m._lock['home']
    assert (hx, hy, yaw0) == (1.0, 2.0, 0.0), \
        'stage 2 must keep the previously locked home'
    ex, ey, _ = m._lock['entry']
    assert abs(ex - 2.5) < 1e-9 and abs(ey - 2.0) < 1e-9, \
        'entry must project from the locked home, not the current pose'
    sp = state_payload(m)
    assert sp['entry_waypoint'] == [2.5, 2.0, 0.0]
    # stage 3: with lock + entry the mission may start
    m._on_start(_Msg(data=True))
    assert m._state == mm.State.ARM_TAKEOFF, \
        'START_MISSION must arm after lock + entry'
    # re-locking home (stage 1) clears the entry again
    m2 = make_manager()
    m2._on_preflight_lock(lock_frame())
    m2._on_preflight_lock(lock_frame(entry_forward_m=None))
    assert m2._lock['entry'] is None, 're-lock must clear the entry point'
    # one-shot frame (lock + entry together) still supported
    m3 = make_manager(pose=(1.0, 2.0, 0.5, 0.0))
    m3._on_preflight_lock(lock_frame())
    assert m3._lock['entry'] == (2.5, 2.0, 0.0)
    return True


def test_enter_maze_to_explore():
    m = make_manager()
    m._on_preflight_lock(lock_frame())
    m._state = mm.State.ENTER_MAZE
    m._state_t = time.monotonic() - 2.0
    # forward LiDAR: clear corridor (5 m in every direction)
    m._scan = (-math.pi, math.radians(1.0), [5.0] * 360, time.monotonic())
    m._tick()
    assert m._entry_move_started, 'clearance ok -> entry move must start'
    assert goals(m) and abs(goals(m)[-1][0] - 2.5) < 1e-9, \
        'planner goal must target P_entry'
    # arrive at P_entry (within 0.15 m)
    m._pose = (2.45, 2.0, 1.2, 0.0)
    m._tick()
    assert m._state == mm.State.EXPLORE, 'within 0.15 m of P_entry -> EXPLORE'

    # blocked corridor -> waits, then explores in place after timeout
    m2 = make_manager()
    m2._on_preflight_lock(lock_frame())
    m2._state = mm.State.ENTER_MAZE
    m2._state_t = time.monotonic() - 31.0
    m2._scan = (-math.pi, math.radians(1.0), [0.4] * 360, time.monotonic())
    m2._tick()
    assert m2._state == mm.State.EXPLORE and not m2._entry_move_started, \
        'blocked past timeout -> EXPLORE in place'
    return True


def test_astar_rtl_via_entry():
    m = make_manager()
    m._on_preflight_lock(lock_frame())
    m._state = mm.State.ASTAR_RTL
    m._state_t = time.monotonic() - 1.0
    m._rtl_phase = None
    m._pose = (5.0, 5.0, 1.2, 0.0)          # somewhere in the maze
    m._tick()                                # phase entry: goal = P_entry
    assert m._rtl_phase == 'entry'
    assert goals(m)[-1] == (2.5, 2.0), 'first A* goal must be P_entry'
    m._rtl_goal_reached = True               # planner reports entry reached
    m._tick()
    assert m._rtl_phase == 'exit', 'entry reached -> exit phase'
    assert goals(m)[-1] == (1.0, 2.0), 'exit segment goal must be P_home'
    assert m._state == mm.State.ASTAR_RTL, 'must not land before P_home'
    m._pose = (1.05, 1.98, 1.2, 0.0)         # at P_home (within 0.5 m)
    m._tick()
    assert m._state == mm.State.LAND, 'P_home reached -> LAND'
    seq = goals(m)
    assert seq[0] == (2.5, 2.0) and seq[-1] == (1.0, 2.0), \
        'RTL routing must be P_entry -> P_home'
    return True


SCENARIOS = {
    'validate_rejects': test_validate_rejects,
    'preflight_lock_math': test_preflight_lock_math,
    'staged_flow': test_staged_flow,
    'enter_maze_to_explore': test_enter_maze_to_explore,
    'astar_rtl_via_entry': test_astar_rtl_via_entry,
}


# ------------------------------------------------------------- WS loopback
def run_server(port: int):
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..',
                                    'src', 'airmouse_fc_bridge'))
    from airmouse_fc_bridge.ws_lite import WebSocketServer

    flags = {'armed': False, 'mission_state': 'IDLE', 'hflow_healthy': True}
    results = {}
    for name, fn in SCENARIOS.items():
        try:
            results[name] = bool(fn())
        except AssertionError:
            results[name] = False

    def on_message(client, text):
        try:
            frame = json.loads(text)
        except (ValueError, TypeError):
            return
        ftype = frame.get('type')
        if ftype == 'set_sim_flags':
            flags.update({k: v for k, v in frame.items() if k != 'type'})
            server.send(client, json.dumps({'type': 'sim_flags', **flags}))
        elif ftype == 'get_scenario_results':
            server.send(client, json.dumps(
                {'type': 'scenario_results', 'results': results}))
        elif ftype == 'preflight_home_lock':
            ok, reason, norm = validate_preflight_home_lock(
                frame, bool(flags['armed']), str(flags['mission_state']),
                bool(flags['hflow_healthy']))
            ack = {'type': 'preflight_ack', 'accepted': bool(ok),
                   'reason': reason}
            if ok:
                x0, y0, yaw0 = 1.0, 2.0, 0.0   # deterministic test pose
                e = norm['entry_forward_m']
                ack['home_pose'] = {'x': x0, 'y': y0, 'yaw': yaw0}
                if e is not None:
                    ack['entry_waypoint'] = {
                        'x': x0 + e * math.cos(yaw0),
                        'y': y0 + e * math.sin(yaw0), 'yaw': yaw0}
                else:
                    ack['entry_waypoint'] = None   # stage 1: entry pending
                ack['normalized'] = norm
            server.send(client, json.dumps(ack))

    server = WebSocketServer('127.0.0.1', port, on_message)
    assert server.start(), 'ws server failed to start'
    print(f'fixture loopback server on ws://127.0.0.1:{port}', flush=True)
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        server.stop()


if __name__ == '__main__':
    if '--server' in sys.argv:
        port = 18989
        if '--port' in sys.argv:
            port = int(sys.argv[sys.argv.index('--port') + 1])
        run_server(port)
        sys.exit(0)
    failed = []
    for name, fn in SCENARIOS.items():
        try:
            fn()
            print('PASS', name)
        except AssertionError as exc:
            print('FAIL', name, f'({exc})')
            failed.append(name)
    print('ALL PASS' if not failed else f'FAILED: {failed}')
    sys.exit(0 if not failed else 1)
