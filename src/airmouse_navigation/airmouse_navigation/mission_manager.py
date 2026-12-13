#!/usr/bin/env python3
"""Mission state machine for the AirMouse search-and-mapping drone.

Implements the full autonomous mission loop for NIDAR / Team Roxx Air Vehicles:

    IDLE -> ARM_TAKEOFF -> ENTER_MAZE -> EXPLORE -> INSPECT -> ASTAR_RTL -> LAND

* **IDLE** — waits for ``/mission/start`` (``std_msgs/Bool``) or auto-starts
  (``auto_start``: true in sitl contest mode). Records the home pose.
* **ARM_TAKEOFF** — GUIDED mode + arm + takeoff to ``takeoff_alt`` via the
  MAVLink bridge command interface (``/fc/cmd`` JSON).
* **EXPLORE** — enables the WFD+A* frontier planner and the pure-pursuit
  follower. Monitors Spatial-YOLO ``/detections`` for survivor targets; on a
  new victim hit it switches to INSPECT. Ends on planner
  ``/planner/exploration_complete`` or ``mission_timeout``.
* **INSPECT** — breaks off to visually confirm a victim: points the camera at
  the estimated target, slowly approaches to ``inspect_distance``, hovers
  ``inspect_hold`` seconds, records the survivor (``S1``–``S6`` on
  ``/survivors`` for ROXX GCS), then resumes EXPLORE.
* **ASTAR_RTL** — instead of ArduPilot RTL (dangerous indoors), plans an A*
  path home through the maze (``/planner/goal`` = home) and follows it.
* **LAND** — guided landing; on disarmed/low altitude the mission is DONE.

Survivor world positions are estimated from the drone pose + the detection
bearing/range in ``oakd_frame`` (FLU) at detection time.
"""

import json
import math
import time
from enum import Enum

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import Bool, String
from vision_msgs.msg import Detection3DArray


class State(Enum):
    IDLE = 'IDLE'
    ARM_TAKEOFF = 'ARM_TAKEOFF'
    ENTER_MAZE = 'ENTER_MAZE'
    EXPLORE = 'EXPLORE'
    INSPECT = 'INSPECT'
    ASTAR_RTL = 'ASTAR_RTL'
    LAND = 'LAND'
    DONE = 'DONE'


class InspectPhase(Enum):
    POINT = 'POINT'
    APPROACH = 'APPROACH'
    HOLD = 'HOLD'
    FINISH = 'FINISH'


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def detection_label(det) -> str:
    for res in det.results:
        hyp = res.hypothesis
        if hasattr(hyp, 'class_id'):
            return str(hyp.class_id)
    return ''


class MissionManager(Node):

    def __init__(self):
        super().__init__('mission_manager')

        self.declare_parameter('mode', 'sitl')
        self.declare_parameter('auto_start', True)
        self.declare_parameter('takeoff_alt', 1.5)
        self.declare_parameter('takeoff_timeout', 25.0)
        self.declare_parameter('mission_timeout', 1500.0)
        self.declare_parameter('inspect_distance', 2.2)
        self.declare_parameter('inspect_approach', 1.2)
        self.declare_parameter('inspect_hold', 5.0)
        self.declare_parameter('survivor_ids', ['S1', 'S2', 'S3', 'S4', 'S5', 'S6'])
        self.declare_parameter('victim_labels',
                               ['survivor', 'soldier', 'person'])
        self.declare_parameter('detection_topic', '/detections')
        self.declare_parameter('pose_topic', '/vio/odom')
        self.declare_parameter('cmd_topic', '/fc/cmd')
        self.declare_parameter('state_topic', '/mission/state')
        self.declare_parameter('survivors_topic', '/survivors')
        self.declare_parameter('preflight_topic', '/gcs/preflight')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('flow_topic', '/fc/optical_flow')
        self.declare_parameter('rangefinder_topic', '/fc/rangefinder')
        self.declare_parameter('entry_reached_radius', 0.15)
        self.declare_parameter('entry_clearance_margin', 0.3)
        self.declare_parameter('entry_wait_timeout', 30.0)
        self.declare_parameter('entry_move_timeout', 45.0)
        self.declare_parameter('hflow_min_quality', 10.0)
        self.declare_parameter('hflow_max_age', 2.0)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self._mode = str(g('mode')).lower()
        self._auto_start = bool(g('auto_start'))
        self._takeoff_alt = float(g('takeoff_alt'))
        self._takeoff_timeout = float(g('takeoff_timeout'))
        self._mission_timeout = float(g('mission_timeout'))
        self._inspect_dist = float(g('inspect_distance'))
        self._inspect_step = float(g('inspect_approach'))
        self._inspect_hold = float(g('inspect_hold'))
        self._survivor_ids = [str(s) for s in g('survivor_ids')]
        self._victim_labels = {s.lower() for s in g('victim_labels')}
        # include the concrete S1..S6 ids as valid detection labels
        self._victim_labels |= {s.lower() for s in self._survivor_ids}
        self._entry_reached_radius = float(g('entry_reached_radius'))
        self._entry_clearance_margin = float(g('entry_clearance_margin'))
        self._entry_wait_timeout = float(g('entry_wait_timeout'))
        self._entry_move_timeout = float(g('entry_move_timeout'))
        self._hflow_min_quality = float(g('hflow_min_quality'))
        self._hflow_max_age = float(g('hflow_max_age'))

        # ---- I/O -----------------------------------------------------------
        self._cmd_pub = self.create_publisher(String, str(g('cmd_topic')), 10)
        self._state_pub = self.create_publisher(String, str(g('state_topic')), 10)
        self._surv_pub = self.create_publisher(String, str(g('survivors_topic')), 10)
        self._follower_pub = self.create_publisher(Bool, '/follower/enable', 10)
        self._planner_goal_pub = self.create_publisher(PoseStamped,
                                                       '/planner/goal', 10)

        self.create_subscription(Bool, '/mission/start', self._on_start, 10)
        self.create_subscription(Detection3DArray, str(g('detection_topic')),
                                 self._on_detections, 10)
        self.create_subscription(Odometry, str(g('pose_topic')), self._on_pose, 10)
        self.create_subscription(Bool, '/planner/exploration_complete',
                                 self._on_exploration_complete, 10)
        self.create_subscription(Bool, '/planner/goal_reached',
                                 self._on_goal_reached, 10)
        self.create_subscription(String, '/fc/heartbeat',
                                 self._on_fc_heartbeat, 10)
        self.create_subscription(String, str(g('preflight_topic')),
                                 self._on_preflight_lock, 10)
        self.create_subscription(LaserScan, str(g('scan_topic')),
                                 self._on_scan, 10)
        self.create_subscription(String, str(g('flow_topic')),
                                 self._on_flow, 10)
        self.create_subscription(Range, str(g('rangefinder_topic')),
                                 self._on_rangefinder, 10)

        # ---- mission state -------------------------------------------------
        self._state = State.IDLE
        self._state_t = time.monotonic()
        self._mission_t0 = None
        self._pose = None               # (x, y, z, yaw)
        self._home = None               # (x, y, z)
        self._fc = {'armed': False, 'mode': '', 'connected': False}
        self._exploration_complete = False
        self._rtl_goal_reached = False
        self._survivors = {}            # id -> dict(position, found, stamp)
        self._next_id_idx = 0
        self._det_candidates = []       # [(world_pos, label, stamp)]

        # INSPECT working state
        self._inspect = None            # dict(id, target_xy, phase, t, yaw0)

        # Preflight home lock / maze entry (NIDAR ENTER_MAZE workflow)
        self._lock = None               # {home(x,y,yaw), entry(x,y,yaw), ...}
        self._scan = None               # (angle_min, angle_increment, ranges, t)
        self._flow = None               # H-Flow optical flow sample
        self._flow_t = 0.0
        self._tof = None                # H-Flow downward ToF range [m]
        self._tof_t = 0.0
        self._entry_move_started = False
        self._entry_hold_t = 0.0
        self._rtl_phase = None          # 'entry' | 'exit' | None

        self.create_timer(0.2, self._tick)          # 5 Hz FSM
        self.create_timer(1.0, self._publish_state)
        self._set_state(State.IDLE)
        self.get_logger().info(
            f'mission manager up (mode={self._mode}, auto_start={self._auto_start})')

    # --------------------------------------------------------------- helpers
    def _set_state(self, state: State):
        if state != self._state:
            self.get_logger().info(f'MISSION: {self._state.value} -> {state.value}')
        self._state = state
        self._state_t = time.monotonic()
        self._publish_state()

    def _publish_state(self):
        msg = String()
        msg.data = json.dumps({
            'state': self._state.value,
            'mode': self._mode,
            'armed': self._fc['armed'],
            'fc_mode': self._fc['mode'],
            'home': list(self._home) if self._home else None,
            'survivors_found': sum(1 for s in self._survivors.values()
                                   if s['found']),
            'home_locked': self._lock is not None,
            'home_pose': list(self._lock['home']) if self._lock else None,
            'entry_waypoint': (list(self._lock['entry'])
                               if self._lock and self._lock['entry'] else None),
        })
        self._state_pub.publish(msg)

        surv = String()
        surv.data = json.dumps({
            'survivors': [
                {'id': sid, 'found': s['found'],
                 'position': s['position'], 'stamp': s['stamp']}
                for sid, s in sorted(self._survivors.items())]
        })
        self._surv_pub.publish(surv)

    def _send_cmd(self, payload: dict):
        msg = String()
        msg.data = json.dumps(payload)
        self._cmd_pub.publish(msg)

    def _enable_follower(self, on: bool):
        self._follower_pub.publish(Bool(data=on))

    def _on_start(self, msg: Bool):
        if msg.data and self._state == State.IDLE:
            if not (self._lock and self._lock.get('entry') is not None):
                self.get_logger().warning(
                    'START_MISSION rejected: lock the home position and set '
                    'the entry point first (preflight workflow)')
                return
            self.get_logger().info('mission start requested (/mission/start)')
            self._set_state(State.ARM_TAKEOFF)

    def _on_fc_heartbeat(self, msg: String):
        try:
            hb = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        self._fc['armed'] = bool(hb.get('armed', False))
        self._fc['mode'] = str(hb.get('mode', ''))
        self._fc['connected'] = bool(hb.get('connected', True))

    def _on_pose(self, msg: Odometry):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._pose = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                      msg.pose.pose.position.z, yaw)

    def _on_exploration_complete(self, msg: Bool):
        self._exploration_complete = bool(msg.data)

    def _on_goal_reached(self, msg: Bool):
        self._rtl_goal_reached = bool(msg.data)

    # --------------------------------------------- preflight / sensor input
    def _on_preflight_lock(self, msg: String):
        """GCS preflight home lock: store P_home / P_entry and confirm."""
        try:
            frame = json.loads(msg.data)
        except (ValueError, TypeError):
            self.get_logger().warning('preflight_home_lock: malformed frame')
            return
        if self._state != State.IDLE:
            self.get_logger().warning(
                f'preflight_home_lock rejected: mission state is '
                f'{self._state.value}, expected IDLE')
            return
        if self._fc['armed']:
            self.get_logger().warning(
                'preflight_home_lock rejected: vehicle armed')
            return
        if self._pose is None:
            self.get_logger().warning(
                'preflight_home_lock rejected: no pose (VIO) available')
            return
        if frame.get('require_hflow_lock', True) and not self._hflow_healthy():
            self.get_logger().warning(
                'preflight_home_lock rejected: H-Flow lock unhealthy '
                '(optical flow quality / rangefinder invalid)')
            return
        entry_raw = frame.get('entry_forward_m', None)
        takeoff_alt_m = float(frame.get('takeoff_alt_m', 1.2))
        takeoff_alt_m = min(max(takeoff_alt_m, 0.5), 2.2)
        x0, y0, _, yaw0 = self._pose
        entry_forward_m = None
        entry = None
        if entry_raw is None:
            # Stage 1: lock the home position only. The entry point is a
            # separate step; any previously projected entry is cleared so
            # the flow is always lock-home -> set-entry -> start.
            pass
        else:
            entry_forward_m = float(entry_raw)
            entry_forward_m = min(max(entry_forward_m, 1.0), 2.0)
            if self._lock is not None and self._lock.get('home') is not None:
                # Stage 2: keep the previously locked home
                x0, y0, yaw0 = self._lock['home']
            entry = (x0 + entry_forward_m * math.cos(yaw0),
                     y0 + entry_forward_m * math.sin(yaw0), yaw0)
        self._lock = {
            'home': (x0, y0, yaw0),
            'entry': entry,
            'entry_forward_m': entry_forward_m,
            'takeoff_alt_m': takeoff_alt_m,
            't': time.monotonic(),
        }
        self._home = (x0, y0, self._pose[2])
        self._takeoff_alt = takeoff_alt_m
        if entry is None:
            self.get_logger().info(
                f'HOME LOCKED: P_home=({x0:.2f}, {y0:.2f}, {yaw0:.2f}) '
                f'takeoff {takeoff_alt_m} m — awaiting entry point')
        else:
            self.get_logger().info(
                f'HOME LOCKED: P_home=({x0:.2f}, {y0:.2f}, {yaw0:.2f}) '
                f'P_entry=({entry[0]:.2f}, {entry[1]:.2f}) '
                f'entry {entry_forward_m} m, takeoff {takeoff_alt_m} m')
        self._publish_state()

    def _on_scan(self, msg: LaserScan):
        self._scan = (msg.angle_min, msg.angle_increment,
                      list(msg.ranges), time.monotonic())

    def _on_flow(self, msg: String):
        try:
            self._flow = json.loads(msg.data)
            self._flow_t = time.monotonic()
        except (ValueError, TypeError):
            pass

    def _on_rangefinder(self, msg: Range):
        if math.isfinite(msg.range) and msg.range > 0.0:
            self._tof = float(msg.range)
            self._tof_t = time.monotonic()

    def _hflow_healthy(self) -> bool:
        now = time.monotonic()
        flow_ok = (self._flow is not None
                   and now - self._flow_t < self._hflow_max_age
                   and float(self._flow.get('quality', 0))
                   >= self._hflow_min_quality)
        tof_ok = self._tof is not None and now - self._tof_t < self._hflow_max_age
        return bool(flow_ok and tof_ok)

    def _forward_clearance(self):
        """Minimum LiDAR range within +/-30 deg of body forward (None = no scan)."""
        if self._scan is None:
            return None
        angle_min, inc, ranges, _ = self._scan
        best = None
        for i, r in enumerate(ranges):
            ang = angle_min + i * inc
            if abs(wrap_angle(ang)) <= math.radians(30.0) and \
                    math.isfinite(r) and r > 0.05:
                best = r if best is None else min(best, r)
        return best

    # ------------------------------------------------------------ detections
    def _on_detections(self, msg: Detection3DArray):
        if self._pose is None:
            return
        px, py, pz, yaw = self._pose
        now = time.monotonic()
        for det in msg.detections:
            label = detection_label(det)
            if label.lower() not in self._victim_labels:
                continue
            if not det.results:
                continue
            # center in oakd_frame (FLU): x forward, y left
            cx = det.results[0].pose.pose.position.x
            cy = det.results[0].pose.pose.position.y
            dist = math.hypot(cx, cy)
            if dist > 8.0:
                continue
            bearing = math.atan2(cy, cx)
            wx = px + dist * math.cos(yaw + bearing)
            wy = py + dist * math.sin(yaw + bearing)
            self._det_candidates.append(((wx, wy), label, now))
        # keep the candidate list short and fresh
        self._det_candidates = [c for c in self._det_candidates
                                if now - c[2] < 5.0][-8:]

    def _allocate_survivor_id(self, label: str, pos) -> str:
        # a label like 'S3' keeps its identity; generic labels get S1..S6
        if label.upper() in {s.upper() for s in self._survivor_ids} \
                and label.upper() not in self._survivors:
            sid = label.upper()
        else:
            used = set(self._survivors)
            sid = None
            for cand in self._survivor_ids:
                if cand not in used:
                    sid = cand
                    break
            if sid is None:
                sid = f'S?{len(self._survivors) + 1}'
        self._survivors[sid] = {'position': [round(pos[0], 2), round(pos[1], 2), 0.0],
                                'found': False, 'stamp': time.time()}
        return sid

    # ------------------------------------------------------------------- FSM
    def _tick(self):
        now = time.monotonic()
        st = self._state

        if st == State.IDLE:
            if self._auto_start and self._pose is not None:
                self.get_logger().info('auto-starting mission')
                self._set_state(State.ARM_TAKEOFF)

        elif st == State.ARM_TAKEOFF:
            if now - self._state_t < 1.0:
                return
            if self._home is None:
                if self._pose is None:
                    return
                self._home = (self._pose[0], self._pose[1], self._pose[2])
                self._send_cmd({'command': 'mode', 'mode': 'GUIDED'})
                self._send_cmd({'command': 'arm'})
                self._send_cmd({'command': 'takeoff',
                                'altitude': self._takeoff_alt})
                self.get_logger().info(
                    f'takeoff to {self._takeoff_alt} m (home={self._home})')
            if self._pose is not None and \
                    self._pose[2] - self._home[2] >= 0.85 * self._takeoff_alt:
                if self._lock is not None and \
                        self._lock.get('entry') is not None:
                    # hold hover at P_home; ENTER_MAZE issues the entry move
                    self._entry_move_started = False
                    self._set_state(State.ENTER_MAZE)
                else:
                    self._enable_follower(True)
                    self._set_state(State.EXPLORE)
            elif now - self._state_t > self._takeoff_timeout:
                self.get_logger().error('takeoff timeout — aborting to LAND')
                self._set_state(State.LAND)

        elif st == State.ENTER_MAZE:
            if self._lock is None or self._lock.get('entry') is None:
                self._enable_follower(True)
                self._set_state(State.EXPLORE)
                return
            ex, ey, _ = self._lock['entry']
            hx, hy, _ = self._lock['home']
            entry_dist = math.hypot(ex - hx, ey - hy)
            if self._pose is not None:
                d = math.hypot(self._pose[0] - ex, self._pose[1] - ey)
                if d <= self._entry_reached_radius:
                    self.get_logger().info(
                        f'entry waypoint reached ({d:.2f} m) — EXPLORE')
                    self._set_state(State.EXPLORE)
                    return
            if not self._entry_move_started:
                # position-hold at P_home while checking forward LiDAR clearance
                if now - self._entry_hold_t > 1.0 and self._pose is not None:
                    self._entry_hold_t = now
                    self._send_cmd({'command': 'goto', 'x': hx, 'y': hy,
                                    'z': self._home[2] + self._takeoff_alt
                                    if self._home else self._takeoff_alt,
                                    'yaw': self._lock['home'][2]})
                clear = self._forward_clearance()
                if clear is not None and \
                        clear >= entry_dist + self._entry_clearance_margin:
                    self.get_logger().info(
                        f'forward LiDAR clear ({clear:.2f} m) — entering maze '
                        f'to ({ex:.2f}, {ey:.2f})')
                    self._entry_move_started = True
                    self._enable_follower(True)
                elif clear is not None and now - self._state_t > \
                        self._entry_wait_timeout:
                    self.get_logger().warning(
                        'forward path never cleared — exploring in place')
                    self._enable_follower(True)
                    self._set_state(State.EXPLORE)
                elif clear is None and now - self._state_t > \
                        self._entry_wait_timeout:
                    self.get_logger().warning(
                        'no LiDAR clearance data — exploring in place')
                    self._enable_follower(True)
                    self._set_state(State.EXPLORE)
            if self._entry_move_started:
                goal = PoseStamped()
                goal.header.stamp = self.get_clock().now().to_msg()
                goal.header.frame_id = 'map'
                goal.pose.position.x = ex
                goal.pose.position.y = ey
                goal.pose.orientation.z = math.sin(self._lock['entry'][2] / 2.0)
                goal.pose.orientation.w = math.cos(self._lock['entry'][2] / 2.0)
                self._planner_goal_pub.publish(goal)
                if now - self._state_t > self._entry_move_timeout:
                    self.get_logger().warning(
                        'entry move timeout — proceeding to EXPLORE')
                    self._set_state(State.EXPLORE)

        elif st == State.EXPLORE:
            if self._mission_t0 is None:
                self._mission_t0 = now
            # survivor detected? -> inspect the nearest fresh candidate
            if self._det_candidates and self._pose is not None:
                px, py, _, _ = self._pose
                cand = min(self._det_candidates,
                           key=lambda c: math.hypot(c[0][0] - px,
                                                    c[0][1] - py))
                known = any(math.hypot(cand[0][0] - s['position'][0],
                                       cand[0][1] - s['position'][1]) < 1.5
                            for s in self._survivors.values())
                if not known:
                    sid = self._allocate_survivor_id(cand[1], cand[0])
                    self._inspect = {'id': sid, 'target': cand[0],
                                     'phase': InspectPhase.POINT, 't': now}
                    self._det_candidates.clear()
                    self._enable_follower(False)
                    self._set_state(State.INSPECT)
                    return
            if self._exploration_complete:
                self.get_logger().info('exploration complete — A* return-to-launch')
                self._enable_follower(False)
                self._set_state(State.ASTAR_RTL)
            elif self._mission_t0 is not None and \
                    now - self._mission_t0 > self._mission_timeout:
                self.get_logger().warning('mission timeout — A* return-to-launch')
                self._enable_follower(False)
                self._set_state(State.ASTAR_RTL)

        elif st == State.INSPECT:
            self._tick_inspect(now)

        elif st == State.ASTAR_RTL:
            # Exit routing (locked home): A* to P_entry (inside the entrance),
            # then the straight exit segment P_entry -> P_home, then LAND.
            if self._lock is not None and self._rtl_phase is None:
                # entry phase only when an entry point was set (staged flow)
                self._rtl_phase = ('entry'
                                   if self._lock.get('entry') is not None
                                   else 'exit')
                self._rtl_goal_reached = False
            goal_xy = None
            if self._lock is not None:
                if self._rtl_phase == 'entry' and \
                        self._lock.get('entry') is not None:
                    goal_xy = self._lock['entry'][:2]
                    at_entry = self._rtl_goal_reached or (
                        self._pose is not None and
                        math.hypot(self._pose[0] - goal_xy[0],
                                   self._pose[1] - goal_xy[1]) < 0.5)
                    if at_entry:
                        self.get_logger().info(
                            'P_entry reached — exiting straight to P_home')
                        self._rtl_phase = 'exit'
                        self._rtl_goal_reached = False
                if self._rtl_phase == 'exit':
                    goal_xy = self._lock['home'][:2]
            elif self._home is not None:
                goal_xy = (self._home[0], self._home[1])
            if goal_xy is not None and not self._rtl_goal_reached:
                goal = PoseStamped()
                goal.header.stamp = self.get_clock().now().to_msg()
                goal.header.frame_id = 'map'
                goal.pose.position.x = goal_xy[0]
                goal.pose.position.y = goal_xy[1]
                goal.pose.orientation.w = 1.0
                self._planner_goal_pub.publish(goal)
            if now - self._state_t < 0.5:
                self._enable_follower(True)
            if self._lock is not None:
                home_reached = self._rtl_phase == 'exit' and (
                    self._rtl_goal_reached or
                    (self._pose is not None and goal_xy is not None and
                     math.hypot(self._pose[0] - goal_xy[0],
                                self._pose[1] - goal_xy[1]) < 0.5))
            else:
                home_reached = self._rtl_goal_reached
            if home_reached:
                self.get_logger().info('home reached — landing')
                self._enable_follower(False)
                self._rtl_phase = None
                self._set_state(State.LAND)
            elif now - self._state_t > 180.0:
                self.get_logger().warning('RTL timeout — landing in place')
                self._enable_follower(False)
                self._rtl_phase = None
                self._set_state(State.LAND)

        elif st == State.LAND:
            if now - self._state_t < 0.5:
                self._send_cmd({'command': 'land'})
            if self._pose is not None and self._home is not None and \
                    (not self._fc['armed'] or
                     self._pose[2] - self._home[2] < 0.25):
                self.get_logger().info('landed — mission complete')
                found = [sid for sid, s in self._survivors.items() if s['found']]
                self.get_logger().info(f'survivors confirmed: {found}')
                self._set_state(State.DONE)
            elif now - self._state_t > 45.0:
                self.get_logger().error('land timeout — forcing DONE')
                self._send_cmd({'command': 'disarm'})
                self._set_state(State.DONE)

        elif st == State.DONE:
            pass

    # ------------------------------------------------------------ INSPECT
    def _tick_inspect(self, now: float):
        ins = self._inspect
        if ins is None or self._pose is None:
            self._set_state(State.EXPLORE)
            return
        px, py, _, yaw = self._pose
        tx, ty = ins['target']
        dist = math.hypot(tx - px, ty - py)
        bearing = math.atan2(ty - py, tx - px)
        yaw_err = wrap_angle(bearing - yaw)

        if ins['phase'] == InspectPhase.POINT:
            # rotate towards the victim at the current position
            self._send_cmd({'command': 'yaw', 'yaw': bearing})
            if abs(yaw_err) < 0.15 or now - ins['t'] > 6.0:
                ins['phase'] = InspectPhase.APPROACH
                ins['t'] = now
                self.get_logger().info(
                    f"INSPECT {ins['id']}: approaching ({dist:.1f} m)")

        elif ins['phase'] == InspectPhase.APPROACH:
            if dist > self._inspect_dist:
                # step forward toward the standoff distance
                step = min(self._inspect_step, dist - self._inspect_dist)
                gx = px + step * math.cos(bearing)
                gy = py + step * math.sin(bearing)
                self._send_cmd({'command': 'goto', 'x': gx, 'y': gy,
                                'z': self._home[2] + self._takeoff_alt
                                if self._home else self._takeoff_alt,
                                'yaw': bearing})
            if dist <= self._inspect_dist + 0.25 or now - ins['t'] > 15.0:
                ins['phase'] = InspectPhase.HOLD
                ins['t'] = now
                self.get_logger().info(f"INSPECT {ins['id']}: holding "
                                       f"{self._inspect_hold}s for confirmation")

        elif ins['phase'] == InspectPhase.HOLD:
            self._send_cmd({'command': 'goto', 'x': px, 'y': py,
                            'z': self._pose[2], 'yaw': bearing})
            if now - ins['t'] >= self._inspect_hold:
                self._survivors[ins['id']]['found'] = True
                self._survivors[ins['id']]['stamp'] = time.time()
                self._publish_state()
                self.get_logger().info(
                    f"SURVIVOR CONFIRMED: {ins['id']} at "
                    f"{self._survivors[ins['id']]['position']}")
                ins['phase'] = InspectPhase.FINISH
                ins['t'] = now

        elif ins['phase'] == InspectPhase.FINISH:
            self._inspect = None
            self._enable_follower(True)
            self._set_state(State.EXPLORE)


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
