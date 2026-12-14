#!/usr/bin/env python3
"""Pure-algorithm smoke test (no ROS required): maze, raycast, WFD, A*,
ENU<->NED conversions. Run: python3 tests/smoke_test.py"""
import math
import os
import sys
import types
import numpy as np

ROOT = os.path.join(os.path.dirname(__file__), '..')


def stub(name, **attrs):
    mod = types.ModuleType(name)
    for k, v in attrs.items():
        setattr(mod, k, v)
    sys.modules[name] = mod
    return mod


class _Any:
    def __init__(self, *a, **k):
        pass


stub('rclpy', init=lambda **k: None, ok=lambda: True,
     shutdown=lambda: None, spin=lambda n: None)
stub('rclpy.node', Node=object)
stub('rclpy.qos', qos_profile_sensor_data=None)
stub('geometry_msgs')
stub('geometry_msgs.msg', Twist=_Any, PoseStamped=_Any,
     TransformStamped=_Any, Vector3=_Any)
stub('nav_msgs')
stub('nav_msgs.msg', OccupancyGrid=_Any, Odometry=_Any, Path=_Any)
stub('sensor_msgs')
stub('sensor_msgs.msg', Image=_Any, Imu=_Any, LaserScan=_Any,
     BatteryState=_Any, NavSatFix=_Any, Range=_Any)
stub('std_msgs')
stub('std_msgs.msg', Bool=_Any, String=_Any, Header=_Any)
stub('std_srvs')
stub('std_srvs.srv', Trigger=_Any)
stub('vision_msgs')
stub('vision_msgs.msg', Detection3D=_Any, Detection3DArray=_Any,
     ObjectHypothesisWithPose=_Any)
stub('visualization_msgs')
stub('visualization_msgs.msg', Marker=_Any, MarkerArray=_Any)
stub('tf2_ros', TransformBroadcaster=_Any)

sys.path.insert(0, os.path.join(ROOT, 'src', 'airmouse_sim', 'airmouse_sim'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'airmouse_navigation',
                                'airmouse_navigation'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'airmouse_fc_bridge',
                                'airmouse_fc_bridge'))

import sim_maze_harness as smh            # noqa: E402
import wfd_astar_planner as wfd           # noqa: E402
import mavlink_bridge_node as mb          # noqa: E402

ok = True


def check(name, cond):
    global ok
    print(('PASS' if cond else 'FAIL'), name)
    ok = ok and cond


# ---- maze + raycast ---------------------------------------------------
segs = smh.generate_maze(42, 15.0)
check('maze segments generated', len(segs) >= 10)
surv = smh.place_survivors(42, segs, 6, 15.0)
check('6 survivors placed', len(surv) == 6)
check('survivors in arena', all(abs(x) < 7.5 and abs(y) < 7.5 for x, y in surv))

angles = np.linspace(-math.pi, math.pi, 720, endpoint=False)
ranges = smh.raycast(0.0, 0.0, angles, segs, 12.0)
check('raycast finite', np.all(ranges > 0.1) and np.all(ranges <= 12.0))
check('raycast hits walls', np.mean(ranges < 12.0) > 0.5)

los1 = smh.line_of_sight(0.0, 0.0, 0.3, 0.3, segs)
los2 = smh.line_of_sight(-7.0, 0.0, 7.0, 0.0, segs)
check('LOS near clear', los1 is True)
check('LOS across partitions blocked', los2 is False)

# ---- NED/ENU conversions ---------------------------------------------
q, yaw_e = smh.ned_to_enu_quat_rpy(0.0, 0.0, math.pi / 2)
check('NED yaw 90deg -> ENU yaw 0deg', abs(yaw_e) < 1e-6)
q2, yaw2 = smh.ned_to_enu_quat_rpy(0.0, 0.0, 0.0)
check('NED yaw 0 -> ENU yaw +90deg', abs(yaw2 - math.pi / 2) < 1e-6)

rpy = mb.enu_to_ned_rpy([0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4)])
check('ENU 90deg -> NED yaw 0', abs(rpy[2]) < 1e-6)
q3 = mb.ned_frd_rpy_to_enu_quat(0.1, -0.2, 0.3)
rpy3 = mb.enu_to_ned_rpy(q3)
check('RPY roundtrip', all(abs(a - b) < 1e-6 for a, b in
                           zip(rpy3, (0.1, -0.2, 0.3))))

# ---- grid / WFD / A* --------------------------------------------------
N = 240
grid = np.zeros((N, N), dtype=np.int16)
grid[0, :] = 100
grid[-1, :] = 100
grid[:, 0] = 100
grid[:, -1] = 100
grid[0:12, N - 12:N] = -1
info = types.SimpleNamespace(
    resolution=0.05,
    origin=types.SimpleNamespace(
        position=types.SimpleNamespace(x=0.0, y=0.0),
        orientation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)))

blocked = wfd.inflate_obstacles(grid, 0.05, 0.45)
check('inflation grows obstacles',
      int(blocked.sum()) > int((grid >= 50).sum()))
check('inflation radius ~0.45m', blocked[5, 12] and not blocked[20, 120])

robot = wfd.world_to_cell(6.0, 6.0, info)
clusters = wfd.wavefront_frontiers(grid, robot, min_size=4)
check('frontiers detected', len(clusters) >= 1)

start = robot
goal_cell = wfd.world_to_cell(11.0, 1.0, info)
blocked2 = blocked | (grid == -1)
path = wfd.astar(blocked2, start, goal_cell)
check('astar path found', path is not None and len(path) > 10)
if path:
    smooth = wfd.smooth_path(path, blocked2, 8)
    check('smoothing shortens', len(smooth) <= len(path))

cx, cy = wfd.cell_to_world(robot[0], robot[1], info)
check('cell/world roundtrip', abs(cx - 6.0) < 0.1 and abs(cy - 6.0) < 0.1)

print()
print('ALL PASS' if ok else 'SOME FAILED')
sys.exit(0 if ok else 1)
