#!/usr/bin/env python3
"""ROXX GCS telemetry relay for the AirMouse drone — ROXX GCS V.2 compatible.

Talks to the **ROXX GCS V.2** desktop app (Tauri + React, "MAVLink 2 / ROS 2
WebSocket Bridge") over the 5 GHz offline Wi-Fi LAN.

Primary interface — **WebSocket bridge on port 8765** (default GCS URL
``ws://192.168.0.10:8765``):

* Emits plain-JSON telemetry patches (the GCS ``IncomingTelemetryPatch``
  schema) at ``telemetry_rate``. Plain JSON bodies are accepted by **both**
  GCS protocol adapters (``mavlink_ws_json`` raw mode *and* ``rosbridge_v2``
  frames), so no adapter-specific framing is required. rosbridge
  ``{"op": "subscribe", ...}`` frames are accepted and ignored gracefully.
* Accepts GCS flight commands (both raw ``{"type": "MAV_CMD", ...}`` and
  rosbridge ``/airmouse/gcs_command`` publishes) and forwards them to the
  flight-controller bridge on ``/fc/cmd``: ``SET_MODE``, ``GOTO`` (ENU),
  ``HOLD``, ``LAND``, ``ARM`` / ``ARM_TOGGLE``, ``KILL``,
  ``MAV_CMD_COMPONENT_ARM_DISARM``, ``MAV_CMD_DO_FLIGHTTERMINATION``.

Patch fields (GCS schema, ENU: x East, y North, z Up, yawRad CCW from +X)::

    {"pose": {"x","y","z","yawRad","vx","vy","vz","rollDeg","pitchDeg"},
     "mode": "GUIDED", "armed": true,
     "voltage": ..., "current": ..., "percentage": ...,
     "vioActive": true, "tofRangeM": ..., "oakdFps": ...,
     "detections": [{"x1","y1","x2","y2","label","conf","depthM"}],
     "statusText": "..."}

Secondary interface — **UDP JSON datagrams** (legacy / custom tools):

* ``telemetry`` datagrams: drone pose, mission state, survivors ``S1``–``S6``
* ``map`` datagrams: slam_toolbox occupancy grid, zlib+base64 int8 cells

MAVLink telemetry for the GCS's native Rust backend comes straight from
ArduPilot (SITL ``udp:127.0.0.1:14550``; on hardware via mavlink-router —
see README.md). MJPEG video is served by ``oakd_bridge_node.py`` on ``:8080``
(the GCS default stream URL: ``http://<drone>:8080/stream?topic=/oak/annotated``).
"""

import base64
import json
import math
import socket
import time
import zlib

import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import BatteryState, Imu, Range
from std_msgs.msg import Bool, String
from vision_msgs.msg import Detection3DArray

from airmouse_fc_bridge.ws_lite import WebSocketServer


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


ENTRY_FORWARD_CHOICES = (1.0, 1.5, 2.0)


def validate_preflight_home_lock(frame, armed, mission_state, hflow_healthy=None):
    """Validate a GCS ``preflight_home_lock`` frame (shared with tests).

    Returns ``(ok, reason, normalized)``. Rejects when the vehicle is armed
    or in flight (anything but ``IDLE``), when ``confirm_home`` is not set,
    when the H-Flow lock is required but unhealthy, or when the entry /
    takeoff values are outside bounds. The normalized frame snaps
    ``entry_forward_m`` to the GCS selector values.
    """
    if not isinstance(frame, dict):
        return False, 'malformed frame', None
    if armed:
        return False, 'vehicle armed or in flight', None
    if str(mission_state or 'IDLE').upper() != 'IDLE':
        return False, f'mission state is {mission_state}, expected IDLE', None
    if not frame.get('confirm_home', False):
        return False, 'confirm_home not set', None
    if frame.get('require_hflow_lock', True) and hflow_healthy is False:
        return False, ('H-Flow lock unhealthy '
                       '(optical flow quality / rangefinder invalid)'), None
    try:
        entry_raw = frame.get('entry_forward_m', None)
    except (TypeError, ValueError):
        return False, 'entry_forward_m must be a number', None
    entry = None
    if entry_raw is not None:
        # Stage 2 (entry point): optional per-step, must match the GCS
        # selector values when given. Absent entry_forward_m = stage 1
        # (home lock only).
        try:
            entry = float(entry_raw)
        except (TypeError, ValueError):
            return False, 'entry_forward_m must be a number', None
        if not (ENTRY_FORWARD_CHOICES[0] - 1e-6 <= entry
                <= ENTRY_FORWARD_CHOICES[-1] + 1e-6):
            return False, 'entry_forward_m outside [1.0, 2.0]', None
        entry = min(ENTRY_FORWARD_CHOICES, key=lambda v: abs(v - entry))
    try:
        alt = float(frame.get('takeoff_alt_m', 1.2))
    except (TypeError, ValueError):
        return False, 'takeoff_alt_m must be a number', None
    if not (0.5 <= alt <= 2.2):
        return False, 'takeoff_alt_m outside [0.5, 2.2]', None
    return True, '', {
        'type': 'preflight_home_lock',
        'confirm_home': True,
        'entry_forward_m': entry,
        'takeoff_alt_m': round(alt, 2),
        'require_hflow_lock': bool(frame.get('require_hflow_lock', True)),
    }


class GcsTelemetryRelay(Node):

    def __init__(self):
        super().__init__('gcs_telemetry_relay')

        # ---- WebSocket bridge (primary, ROXX GCS V.2) ----------------------
        self.declare_parameter('ws_enabled', True)
        self.declare_parameter('ws_port', 8765)
        self.declare_parameter('telemetry_rate', 5.0)

        # ---- legacy UDP JSON ----------------------------------------------
        self.declare_parameter('udp_enabled', True)
        self.declare_parameter('gcs_host', '192.168.0.20')
        self.declare_parameter('gcs_port', 15000)
        self.declare_parameter('map_rate', 0.5)

        # ---- topics / frames ------------------------------------------------
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('pose_topic', '/vio/odom')
        self.declare_parameter('survivors_topic', '/survivors')
        self.declare_parameter('detections_topic', '/detections')
        self.declare_parameter('mission_state_topic', '/mission/state')
        self.declare_parameter('heartbeat_topic', '/fc/heartbeat')
        self.declare_parameter('battery_topic', '/fc/battery')
        self.declare_parameter('attitude_topic', '/fc/attitude')
        self.declare_parameter('local_position_topic', '/fc/local_position')
        self.declare_parameter('statustext_topic', '/fc/statustext')
        self.declare_parameter('oakd_status_topic', '/oakd/status')
        self.declare_parameter('vio_status_topic', '/vio/status')
        self.declare_parameter('flow_topic', '/fc/optical_flow')
        self.declare_parameter('rangefinder_topic', '/fc/rangefinder')
        self.declare_parameter('preflight_topic', '/gcs/preflight')
        self.declare_parameter('mission_start_topic', '/mission/start')
        self.declare_parameter('hflow_min_quality', 10.0)
        self.declare_parameter('hflow_max_age', 2.0)
        # NIDAR 1 m x 1 m reference grid (arena spans [ox, ox+15) x [oy, oy+15))
        self.declare_parameter('grid_origin_x', -7.5)
        self.declare_parameter('grid_origin_y', -7.5)

        # camera model for 2D-box projection of spatial detections
        self.declare_parameter('image_width', 640)
        self.declare_parameter('image_height', 400)
        self.declare_parameter('camera_hfov', 1.22173)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self._host = str(g('gcs_host'))
        self._port = int(g('gcs_port'))
        self._map_frame = str(g('map_frame'))
        self._telemetry_rate = float(g('telemetry_rate'))
        self._map_rate = float(g('map_rate'))
        self._img_w = float(g('image_width'))
        self._img_h = float(g('image_height'))
        self._hfov = float(g('camera_hfov'))
        self._vfov = 2.0 * math.atan(math.tan(self._hfov / 2.0)
                                     * self._img_h / self._img_w)
        self._ku = 1.0 / (2.0 * math.tan(self._hfov / 2.0))
        self._kv = 1.0 / (2.0 * math.tan(self._vfov / 2.0))

        # ---- state ----------------------------------------------------------
        self._map = None
        self._pose = None            # (x, y, z, yaw)
        self._twist = (0.0, 0.0, 0.0)
        self._rpy_deg = (0.0, 0.0)
        self._survivors = '[]'
        self._mission_state = '{}'
        self._detections = []        # GCS LiveVisionDetection dicts
        self._fc = {'connected': False, 'armed': False, 'mode': ''}
        self._battery = None         # (voltage, current, percentage)
        self._status_text = ''
        self._oakd_fps = 0.0
        self._oakd_frames_seen = 0
        self._oakd_frames_t = time.monotonic()
        self._vio_active = False
        self._last_vio_t = 0.0
        self._last_local_z = None
        self._flow = None            # Holybro H-Flow optical flow sample
        self._flow_t = 0.0
        self._tof_range = None       # downward ToF range [m]
        self._tof_t = 0.0
        self._hflow_min_quality = float(g('hflow_min_quality'))
        self._hflow_max_age = float(g('hflow_max_age'))
        self._grid_origin = (float(g('grid_origin_x')), float(g('grid_origin_y')))
        self._tag_notices = []       # (t, "SURVIVOR S3 TAGGED - GRID G7")
        self._seen_found = set()

        # ---- UDP socket (legacy) -------------------------------------------
        self._sock = None
        if bool(g('udp_enabled')):
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

        # ---- WebSocket server (primary) ------------------------------------
        self._ws = None
        if bool(g('ws_enabled')):
            self._ws = WebSocketServer('0.0.0.0', int(g('ws_port')),
                                       self._on_ws_message,
                                       logger=self.get_logger())
            self._ws.start()

        # ---- subscriptions ---------------------------------------------------
        self.create_subscription(OccupancyGrid, str(g('map_topic')),
                                 self._on_map, 10)
        self.create_subscription(Odometry, str(g('pose_topic')),
                                 self._on_pose, 10)
        self.create_subscription(String, str(g('survivors_topic')),
                                 self._on_survivors, 10)
        self.create_subscription(String, str(g('mission_state_topic')),
                                 self._on_mission_state, 10)
        self.create_subscription(Detection3DArray, str(g('detections_topic')),
                                 self._on_detections, 10)
        self.create_subscription(String, str(g('heartbeat_topic')),
                                 self._on_heartbeat, 10)
        self.create_subscription(BatteryState, str(g('battery_topic')),
                                 self._on_battery, 10)
        self.create_subscription(Imu, str(g('attitude_topic')),
                                 self._on_attitude, 10)
        self.create_subscription(Odometry, str(g('local_position_topic')),
                                 self._on_local_position, 10)
        self.create_subscription(String, str(g('statustext_topic')),
                                 self._on_statustext, 10)
        self.create_subscription(String, str(g('oakd_status_topic')),
                                 self._on_oakd_status, 10)
        self.create_subscription(String, str(g('vio_status_topic')),
                                 self._on_vio_status, 10)
        self.create_subscription(String, str(g('flow_topic')),
                                 self._on_optical_flow, 10)
        self.create_subscription(Range, str(g('rangefinder_topic')),
                                 self._on_rangefinder, 10)

        self._gcs_cmd_pub = self.create_publisher(String, '/fc/cmd', 10)
        self._preflight_pub = self.create_publisher(String,
                                                    str(g('preflight_topic')), 10)
        self._mission_start_pub = self.create_publisher(Bool,
                                                        str(g('mission_start_topic')), 10)

        self.create_timer(1.0 / self._telemetry_rate, self._tx_telemetry)
        self.create_timer(1.0 / self._map_rate, self._tx_map)
        self.get_logger().info(
            f'ROXX GCS V.2 relay up: ws://0.0.0.0:{g("ws_port")} '
            f'(primary) · udp://{self._host}:{self._port} (legacy)')

    # ------------------------------------------------------------- handlers
    def _on_map(self, msg: OccupancyGrid):
        self._map = msg

    def _on_pose(self, msg: Odometry):
        q = msg.pose.pose.orientation
        self._pose = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                      msg.pose.pose.position.z, yaw_from_quat(q))
        self._twist = (msg.twist.twist.linear.x, msg.twist.twist.linear.y,
                       msg.twist.twist.linear.z)
        self._last_vio_t = time.monotonic()

    def _on_survivors(self, msg: String):
        self._survivors = self._annotate_survivors(msg.data)

    _GRID_COLS = 'ABCDEFGHIJKLMNO'

    def _annotate_survivors(self, raw: str) -> str:
        """Attach 1 m x 1 m grid references to each survivor.

        NIDAR 2027 scoring item 1 (240 pts) requires each survivor location
        to be marked with the correct grid reference on the 1 m x 1 m
        reference grid. The ``gridRef`` field plus a ``statusText`` notice
        make the tag visible on the ROXX GCS without GCS-side changes.
        """
        try:
            data = json.loads(raw)
        except (ValueError, TypeError):
            return raw
        items = data.get('survivors') if isinstance(data, dict) else data
        if not isinstance(items, list):
            return raw
        ox, oy = self._grid_origin
        for s in items:
            if not isinstance(s, dict):
                continue
            pos = s.get('position') or {}
            try:
                ix = int(math.floor(float(pos['x']) - ox))
                iy = int(math.floor(float(pos['y']) - oy))
            except (KeyError, TypeError, ValueError):
                continue
            if 0 <= ix < len(self._GRID_COLS) and iy >= 0:
                s['gridRef'] = f'{self._GRID_COLS[ix]}{iy + 1}'
            sid = str(s.get('id', '?'))
            if s.get('found') and sid not in self._seen_found:
                self._seen_found.add(sid)
                self._tag_notices.append(
                    (time.monotonic(),
                     f'SURVIVOR {sid} TAGGED - GRID {s.get("gridRef", "?")}'))
        if isinstance(data, dict):
            data['survivors'] = items
        return json.dumps(data)

    def _on_mission_state(self, msg: String):
        self._mission_state = msg.data

    def _on_heartbeat(self, msg: String):
        try:
            hb = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        self._fc['connected'] = bool(hb.get('connected', False))
        self._fc['armed'] = bool(hb.get('armed', False))
        self._fc['mode'] = str(hb.get('mode', ''))

    def _on_battery(self, msg: BatteryState):
        self._battery = (msg.voltage, msg.current, msg.percentage)

    def _on_attitude(self, msg: Imu):
        q = msg.orientation
        sinr = 2.0 * (q.w * q.x + q.y * q.z)
        cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        roll = math.degrees(math.atan2(sinr, cosr))
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, sinp))))
        self._rpy_deg = (roll, pitch)

    def _on_local_position(self, msg: Odometry):
        self._last_local_z = msg.pose.pose.position.z

    def _on_statustext(self, msg: String):
        self._status_text = msg.data

    def _on_oakd_status(self, msg: String):
        try:
            st = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        frames = st.get('stats', {}).get('frames', 0)
        now = time.monotonic()
        dt = now - self._oakd_frames_t
        if dt >= 1.0 and frames >= self._oakd_frames_seen:
            self._oakd_fps = round((frames - self._oakd_frames_seen) / dt, 1)
            self._oakd_frames_seen = frames
            self._oakd_frames_t = now

    def _on_vio_status(self, msg: String):
        self._vio_active = True    # any status frame means the VIO pipeline runs

    def _on_optical_flow(self, msg: String):
        try:
            self._flow = json.loads(msg.data)
            self._flow_t = time.monotonic()
        except (ValueError, TypeError):
            pass

    def _on_rangefinder(self, msg: Range):
        if math.isfinite(msg.range) and msg.range > 0.0:
            self._tof_range = float(msg.range)
            self._tof_t = time.monotonic()

    def _hflow_healthy(self) -> bool:
        """H-Flow lock health: fresh optical flow with usable quality and a
        valid downward ToF reading (Holybro H-Flow DroneCAN/MAVLink stream)."""
        now = time.monotonic()
        flow_ok = (self._flow is not None
                   and now - self._flow_t < self._hflow_max_age
                   and float(self._flow.get('quality', 0)) >= self._hflow_min_quality)
        tof_ok = (self._tof_range is not None
                  and now - self._tof_t < self._hflow_max_age)
        return bool(flow_ok and tof_ok)

    # ------------------------------------------------------- GCS detections
    def _on_detections(self, msg: Detection3DArray):
        """Project spatial detections to the GCS normalized 2D-box schema."""
        out = []
        for det in msg.detections[:12]:
            if not det.results:
                continue
            res = det.results[0]
            hyp = res.hypothesis
            label = str(getattr(hyp, 'class_id', 'Target'))
            conf = float(getattr(hyp, 'score', 0.0))
            cx = res.pose.pose.position.x     # oakd_frame FLU: x forward
            cy = res.pose.pose.position.y     # y left
            cz = res.pose.pose.position.z     # z up
            depth = cx if cx > 0.1 else 0.1
            u = 0.5 - (cy / depth) * self._ku
            v = 0.5 - (cz / depth) * self._kv
            w = (det.bbox.size.x if det.bbox.size.x > 0 else 0.6) / depth * self._ku
            h = (det.bbox.size.z if det.bbox.size.z > 0 else 1.8) / depth * self._kv
            x1 = max(0.0, min(1.0, u - w / 2.0))
            y1 = max(0.0, min(1.0, v - h / 2.0))
            x2 = max(0.0, min(1.0, u + w / 2.0))
            y2 = max(0.0, min(1.0, v + h / 2.0))
            out.append({'x1': round(x1, 4), 'y1': round(y1, 4),
                        'x2': round(x2, 4), 'y2': round(y2, 4),
                        'label': label, 'conf': round(conf, 3),
                        'depthM': round(depth, 2)})
        self._detections = out

    # ============================ WebSocket bridge (GCS V.2) =================
    def _on_ws_message(self, client, text: str):
        try:
            frame = json.loads(text)
        except (ValueError, TypeError):
            return
        if not isinstance(frame, dict):
            return
        op = frame.get('op')
        if op in ('subscribe', 'unsubscribe', 'advertise', 'unadvertise',
                  'publish', 'call_service', 'action'):
            if op == 'publish' and str(frame.get('topic', '')) == '/airmouse/gcs_command':
                inner = frame.get('msg', {})
                payload = inner.get('data') if isinstance(inner, dict) else None
                if isinstance(payload, str):
                    self._handle_gcs_command(json.loads(payload)
                                             if payload.startswith('{') else {})
            return
        if frame.get('type') == 'preflight_home_lock':
            self._handle_preflight_home_lock(frame)
            return
        if frame.get('type') == 'MAV_CMD' or 'command' in frame:
            self._handle_gcs_command(frame)

    def _handle_preflight_home_lock(self, frame: dict):
        """Validate the GCS preflight home-lock request and forward it to the
        mission manager (``/gcs/preflight``) on success."""
        try:
            mission_state = str(json.loads(self._mission_state).get('state',
                                                                    'IDLE'))
        except (ValueError, TypeError):
            mission_state = 'IDLE'
        ok, reason, norm = validate_preflight_home_lock(
            frame, bool(self._fc['armed']), mission_state, self._hflow_healthy())
        if not ok:
            self._status_text = f'PREFLIGHT HOME LOCK REJECTED: {reason}'
            self.get_logger().warning(self._status_text)
            return
        msg = String()
        msg.data = json.dumps(norm)
        self._preflight_pub.publish(msg)
        if norm['entry_forward_m'] is None:
            self._status_text = ('PREFLIGHT HOME LOCK CONFIRMED — now set '
                                 'the maze entry point')
        else:
            self._status_text = (f'PREFLIGHT ENTRY SET: entry '
                                 f'{norm["entry_forward_m"]} m forward, takeoff '
                                 f'{norm["takeoff_alt_m"]} m AGL')
        self.get_logger().info(self._status_text)

    def _handle_gcs_command(self, cmd: dict):
        """Map ROXX GCS commands onto the /fc/cmd JSON interface."""
        name = str(cmd.get('command', '')).upper()
        params = cmd.get('params') or {}
        if isinstance(params, str):
            try:
                params = json.loads(params)
            except (ValueError, TypeError):
                params = {}
        out = None
        if name == 'START_MISSION':
            self._mission_start_pub.publish(Bool(data=True))
            self.get_logger().info('GCS mission start forwarded to /mission/start')
            return
        if name == 'PREFLIGHT_HOME_LOCK':
            self._handle_preflight_home_lock(
                {'type': 'preflight_home_lock', **params})
            return
        if name == 'SET_MODE':
            mode = str(params.get('mode', 'LOITER')).upper()
            out = {'command': 'mode', 'mode': mode}
        elif name == 'GOTO':
            yaw = self._pose[3] if self._pose else 0.0
            out = {'command': 'goto',
                   'x': float(params.get('x', 0.0)),
                   'y': float(params.get('y', 0.0)),
                   'z': float(params.get('z', 0.0)),
                   'yaw': float(yaw)}
        elif name in ('HOLD', 'LOITER'):
            out = {'command': 'mode', 'mode': 'LOITER'}
        elif name == 'LAND':
            out = {'command': 'land'}
        elif name in ('RTL', 'SMART_RTL'):
            out = {'command': 'mode', 'mode': name}
        elif name == 'ARM':
            out = {'command': 'arm'}
        elif name == 'DISARM':
            out = {'command': 'disarm',
                   'force': float(params.get('param2', 0)) == 21196.0}
        elif name == 'ARM_TOGGLE':
            out = {'command': 'disarm' if self._fc['armed'] else 'arm'}
        elif name in ('KILL', 'MAV_CMD_DO_FLIGHTTERMINATION'):
            out = {'command': 'kill'}
        elif name == 'MAV_CMD_COMPONENT_ARM_DISARM':
            if float(params.get('param1', 0)) >= 0.5:
                out = {'command': 'arm'}
            else:
                out = {'command': 'disarm',
                       'force': float(params.get('param2', 0)) == 21196.0}
        else:
            self.get_logger().warning(f'unknown GCS command: {name}')
            return
        if out is not None:
            msg = String()
            msg.data = json.dumps(out)
            self._gcs_cmd_pub.publish(msg)
            self.get_logger().info(f'GCS command forwarded: {out}')

    # ----------------------------------------------------------- GCS patch
    def _build_patch(self) -> dict:
        pose = None
        if self._pose is not None:
            x, y, z, yaw = self._pose
            pose = {'x': round(x, 3), 'y': round(y, 3), 'z': round(z, 3),
                    'yawRad': round(yaw, 4),
                    'vx': round(self._twist[0], 3),
                    'vy': round(self._twist[1], 3),
                    'vz': round(self._twist[2], 3),
                    'rollDeg': round(self._rpy_deg[0], 2),
                    'pitchDeg': round(self._rpy_deg[1], 2)}
        patch = {
            'pose': pose,
            'mode': self._fc['mode'],
            'armed': self._fc['armed'],
            'vioActive': (time.monotonic() - self._last_vio_t) < 1.0,
            'oakdFps': self._oakd_fps,
            'detections': self._detections,
        }
        # Holybro H-Flow: optical flow + downward ToF (GCS FLOW_TOF fallback UI)
        if self._flow:
            patch['flowQuality'] = int(self._flow.get('quality', 0))
            patch['flowVx'] = round(float(self._flow.get('flow_comp_m_x', 0.0)), 3)
            patch['flowVy'] = round(float(self._flow.get('flow_comp_m_y', 0.0)), 3)
        if self._battery is not None:
            v, c, p = self._battery
            patch['voltage'] = round(float(v), 2)
            patch['current'] = round(float(c), 2)
            patch['percentage'] = round(float(p) * 100.0
                                        if p <= 1.0 else float(p), 1)
        if self._tof_range is not None:
            patch['tofRangeM'] = round(self._tof_range, 3)      # real H-Flow ToF
        elif self._last_local_z is not None and self._last_local_z > 0:
            patch['tofRangeM'] = round(self._last_local_z, 2)   # altitude stand-in
        patch['survivors'] = self._safe_json(self._survivors)
        try:
            ms = json.loads(self._mission_state)
        except (ValueError, TypeError):
            ms = {}
        patch['missionState'] = str(ms.get('state', 'IDLE'))
        patch['hflowHealthy'] = self._hflow_healthy()
        patch['homeLocked'] = bool(ms.get('home_locked', False))
        hp = ms.get('home_pose')
        if isinstance(hp, (list, tuple)) and len(hp) >= 3:
            patch['homePose'] = {'x': round(float(hp[0]), 3),
                                 'y': round(float(hp[1]), 3),
                                 'yaw': round(float(hp[2]), 4)}
        ep = ms.get('entry_waypoint')
        if isinstance(ep, (list, tuple)) and len(ep) >= 3:
            patch['entryWaypoint'] = {'x': round(float(ep[0]), 3),
                                      'y': round(float(ep[1]), 3),
                                      'yaw': round(float(ep[2]), 4)}
        text = self._status_text
        now = time.monotonic()
        self._tag_notices = [(t, n) for t, n in self._tag_notices
                             if now - t < 20.0]
        if self._tag_notices:
            notice = self._tag_notices[-1][1]
            text = f'{text} | {notice}' if text else notice
        if text:
            patch['statusText'] = text
        return patch

    def _tx_telemetry(self):
        patch = self._build_patch()
        if self._ws is not None and self._ws.client_count() > 0:
            self._ws.broadcast(json.dumps(patch))
        if self._sock is not None:
            self._send_udp({'type': 'telemetry', 't': time.time(), **patch,
                            'mission_state': self._safe_json(self._mission_state),
                            'survivors': self._safe_json(self._survivors),
                            'fc': dict(self._fc)})

    @staticmethod
    def _safe_json(text):
        try:
            return json.loads(text)
        except (ValueError, TypeError):
            return text

    # ------------------------------------------------- legacy UDP datagrams
    def _send_udp(self, payload: dict):
        if self._sock is None:
            return
        try:
            self._sock.sendto(json.dumps(payload).encode('utf-8'),
                              (self._host, self._port))
        except OSError as exc:
            self.get_logger().warning(f'GCS UDP send failed: {exc}',
                                      throttle_duration_sec=10.0)

    def _tx_map(self):
        if self._map is None:
            return
        info = self._map.info
        cells = np.frombuffer(bytes(self._map.data), dtype=np.int8)
        packed = base64.b64encode(zlib.compress(cells.tobytes(), 6))
        self._send_udp({
            'type': 'map',
            't': time.time(),
            'frame': self._map_frame,
            'width': info.width,
            'height': info.height,
            'resolution': info.resolution,
            'origin': {'x': info.origin.position.x,
                       'y': info.origin.position.y,
                       'yaw': yaw_from_quat(info.origin.orientation)},
            'encoding': 'zlib+base64|int8',
            'data': packed.decode('ascii'),
        })

    def destroy_node(self):
        if self._ws is not None:
            self._ws.stop()
        if self._sock is not None:
            self._sock.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = GcsTelemetryRelay()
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
