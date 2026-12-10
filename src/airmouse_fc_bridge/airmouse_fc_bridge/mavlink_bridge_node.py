#!/usr/bin/env python3
"""pymavlink 2 bridge between ROS 2 and the ArduPilot flight controller.

Connects to the **Zerodrag Strix H7** (ArduPilot) over serial UART
(``/dev/ttyHS1`` @ 921600) in ``hw`` mode, or to **ArduPilot SITL** over UDP
(``udpin:0.0.0.0:14551``, fed by MAVProxy ``--out``) in ``sitl`` mode.

Capabilities:

* GUIDED-mode command interface on ``/fc/cmd`` (``std_msgs/String`` JSON):
  ``arm``, ``disarm``, ``takeoff {altitude}``, ``mode {mode}``, ``land``,
  ``rtl``, ``yaw {yaw}``, ``goto {x, y, z, yaw}``  (+ ``/fc/arm``,
  ``/fc/disarm`` Trigger services).
* Setpoint output at ``setpoint_rate`` (20 Hz) as MAVLink
  ``SET_POSITION_TARGET_LOCAL_NED``: body-frame velocity + yaw-rate from
  ``/cmd_vel`` (pure-pursuit follower), or local position + yaw setpoints from
  ``/setpoint/pose`` / ``goto`` commands. Body-frame velocities are rotated
  into local NED using the current yaw; all ENU<->NED conversions follow the
  standard (x_n = y_e, y_n = x_e, z_n = -z_e) mapping.
* ``VISION_POSITION_ESTIMATE`` forwarding at ``vision_rate`` (30 Hz) from
  ``/vio/vision_estimate`` (Basalt VIO) — the single UART link is owned here,
  so the VIO feed is relayed through this node in ``hw`` mode.
* Telemetry in: HEARTBEAT (armed/mode), ATTITUDE, LOCAL_POSITION_NED,
  GLOBAL_POSITION_INT, SYS_STATUS/BATTERY_STATUS, STATUSTEXT, HOME_POSITION.

Published topics: ``/fc/connected``, ``/fc/heartbeat`` (JSON),
``/fc/attitude`` (sensor_msgs/Imu, ENU), ``/fc/battery``
(sensor_msgs/BatteryState), ``/fc/local_position`` (nav_msgs/Odometry, ENU),
``/fc/gps`` (sensor_msgs/NavSatFix), ``/fc/statustext`` (std_msgs/String).
"""

import json
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, Imu, NavSatFix, Range
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

try:
    from pymavlink import mavutil
    MAVLINK_AVAILABLE = True
except ImportError:
    mavutil = None
    MAVLINK_AVAILABLE = False

# ArduPilot Copter custom modes — verified against ArduCopter/mode.h
# (Mode::Number; note LAND = 9, not 8).
COPTER_MODES = {
    'STABILIZE': 0, 'ACRO': 1, 'ALT_HOLD': 2, 'AUTO': 3, 'GUIDED': 4,
    'LOITER': 5, 'RTL': 6, 'CIRCLE': 7, 'LAND': 9, 'DRIFT': 11, 'SPORT': 13,
    'FLIP': 14, 'AUTOTUNE': 15, 'POSHOLD': 16, 'BRAKE': 17, 'THROW': 18,
    'AVOID_ADSB': 19, 'GUIDED_NOGPS': 20, 'SMART_RTL': 21, 'FLOWHOLD': 22,
    'FOLLOW': 23, 'ZIGZAG': 24, 'SYSTEMID': 25, 'AUTOROTATE': 26,
    'AUTO_RTL': 27, 'TURTLE': 28,
}
MODE_BY_ID = {v: k for k, v in COPTER_MODES.items()}

# SET_POSITION_TARGET_LOCAL_NED type masks (common.xml)
MASK_POS_YAW = (0x0008 | 0x0010 | 0x0020 | 0x0040 | 0x0080 | 0x0100 |
                0x0800)                                    # use pos + yaw
MASK_VEL_YAWRATE = (0x0001 | 0x0002 | 0x0004 | 0x0040 | 0x0080 | 0x0100 |
                    0x0400)                                # use vel + yaw_rate

R_NED_ENU = np.array([[0.0, 1.0, 0.0],
                      [1.0, 0.0, 0.0],
                      [0.0, 0.0, -1.0]])
R_FLU_FRD = np.diag([1.0, -1.0, -1.0])


def enu_to_ned_pos(p):
    return (p[1], p[0], -p[2])


def ned_to_enu_pos(p):
    return (p[1], p[0], -p[2])


def quat_to_rot(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rot_to_quat(R):
    tr = np.trace(R)
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s,
                (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        return [0.25 * s, (R[0, 1] + R[1, 0]) / s,
                (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s]
    if R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        return [(R[0, 1] + R[1, 0]) / s, 0.25 * s,
                (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s]
    s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
    return [(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s,
            0.25 * s, (R[1, 0] - R[0, 1]) / s]


def enu_to_ned_rpy(q_enu_flu):
    """ENU/FLU quaternion -> NED/FRD aerospace (roll, pitch, yaw)."""
    R_ned_frd = R_NED_ENU @ quat_to_rot(q_enu_flu) @ R_FLU_FRD
    pitch = math.asin(max(-1.0, min(1.0, -R_ned_frd[2, 0])))
    roll = math.atan2(R_ned_frd[2, 1], R_ned_frd[2, 2])
    yaw = math.atan2(R_ned_frd[1, 0], R_ned_frd[0, 0])
    return roll, pitch, yaw


def ned_frd_rpy_to_enu_quat(roll, pitch, yaw):
    """NED/FRD aerospace RPY -> ENU/FLU quaternion [x, y, z, w]."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    R_ned_frd = np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])
    R_enu_flu = R_NED_ENU.T @ R_ned_frd @ R_FLU_FRD
    return rot_to_quat(R_enu_flu)


class MavlinkBridge(Node):

    def __init__(self):
        super().__init__('mavlink_bridge')

        self.declare_parameter('connection', 'udpin:0.0.0.0:14551')
        self.declare_parameter('baud', 921600)
        self.declare_parameter('source_system', 255)
        self.declare_parameter('target_system', 0)   # 0 = autodetect
        self.declare_parameter('heartbeat_rate', 1.0)
        self.declare_parameter('setpoint_rate', 20.0)
        self.declare_parameter('vision_rate', 30.0)
        self.declare_parameter('cmd_timeout', 0.6)
        self.declare_parameter('publish_fc_odom', True)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self._url = str(g('connection'))
        self._baud = int(g('baud'))
        self._src_sys = int(g('source_system'))
        self._target_sys = int(g('target_system'))
        self._setpoint_rate = float(g('setpoint_rate'))
        self._vision_rate = float(g('vision_rate'))
        self._cmd_timeout = float(g('cmd_timeout'))
        self._odom_frame = str(g('odom_frame'))
        self._base_frame = str(g('base_frame'))

        # ---- shared state --------------------------------------------------
        self._tx_lock = threading.Lock()
        self._lock = threading.Lock()
        self._master = None
        self._link_ready = False
        self._target_component = mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1 \
            if MAVLINK_AVAILABLE else 1
        self._attitude_q = [0.0, 0.0, 0.0, 1.0]
        self._yaw = 0.0
        self._yaw_rate = 0.0
        self._local_pos_ned = (0.0, 0.0, 0.0)
        self._local_vel_ned = (0.0, 0.0, 0.0)
        self._have_local_pos = False
        self._armed = False
        self._mode_id = -1
        self._battery = None
        self._last_cmd_vel = None       # (Twist, stamp monotonic)
        self._last_vision = None        # (Odometry, stamp monotonic)
        self._pose_setpoint = None      # (x, y, z, yaw) ENU local + monotonic
        self._stop = threading.Event()

        # ---- ROS I/O -------------------------------------------------------
        self._connected_pub = self.create_publisher(Bool, '/fc/connected', 10)
        self._heartbeat_pub = self.create_publisher(String, '/fc/heartbeat', 10)
        self._att_pub = self.create_publisher(Imu, '/fc/attitude', 10)
        self._batt_pub = self.create_publisher(BatteryState, '/fc/battery', 10)
        self._odom_pub = self.create_publisher(Odometry, '/fc/local_position', 10)
        self._gps_pub = self.create_publisher(NavSatFix, '/fc/gps', 10)
        self._statustext_pub = self.create_publisher(String, '/fc/statustext', 10)
        # Holybro H-Flow (optical flow + downward ToF rangefinder)
        self._flow_pub = self.create_publisher(String, '/fc/optical_flow', 10)
        self._rangefinder_pub = self.create_publisher(Range, '/fc/rangefinder', 10)

        self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)
        self.create_subscription(PoseStamped, '/setpoint/pose',
                                 self._on_pose_setpoint, 10)
        self.create_subscription(Odometry, '/vio/vision_estimate',
                                 self._on_vision, 10)
        self.create_subscription(String, '/fc/cmd', self._on_command, 10)

        self.create_service(Trigger, '/fc/arm', self._srv_arm)
        self.create_service(Trigger, '/fc/disarm', self._srv_disarm)

        self.create_timer(1.0 / self._setpoint_rate, self._tx_setpoints)
        self.create_timer(1.0 / self._vision_rate, self._tx_vision)
        self.create_timer(1.0, self._tx_heartbeat)
        self.create_timer(1.0, self._publish_connected)

        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True,
                                           name='mavlink-rx')
        self._rx_thread.start()
        self.get_logger().info(f'mavlink_bridge up ({self._url})')

    # ------------------------------------------------------------ link mgmt
    def _connect(self):
        if not MAVLINK_AVAILABLE:
            self.get_logger().error('pymavlink not installed — cannot talk to '
                                    'the flight controller')
            return False
        try:
            kwargs = {'source_system': self._src_sys}
            if not self._url.startswith(('udp', 'tcp', 'udpin', 'udpout')):
                kwargs['baud'] = self._baud
            self._master = mavutil.mavlink_connection(self._url, **kwargs)
            self.get_logger().info(f'MAVLink connected: {self._url}')
            return True
        except Exception as exc:
            self.get_logger().warning(f'MAVLink connect failed: {exc}')
            self._master = None
            return False

    def _rx_loop(self):
        while not self._stop.is_set() and rclpy.ok():
            if self._master is None:
                if not self._connect():
                    time.sleep(2.0)
                    continue
            try:
                msg = self._master.recv_match(blocking=True, timeout=1.0)
            except Exception as exc:
                self.get_logger().warning(f'MAVLink rx error: {exc}; reconnecting')
                self._master = None
                self._link_ready = False
                time.sleep(1.0)
                continue
            if msg is None:
                continue
            self._link_ready = True
            try:
                self._dispatch(msg)
            except Exception as exc:
                self.get_logger().error(f'message dispatch error: {exc}')

    def _dispatch(self, msg):
        t = msg.get_type()
        if t == 'BAD_DATA':
            return
        if t == 'HEARTBEAT':
            if msg.type == mavutil.mavlink.MAV_TYPE_GCS:
                return
            if self._target_sys == 0:
                self._target_sys = msg.get_srcSystem()
            with self._lock:
                self._armed = bool(msg.base_mode &
                                   mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self._mode_id = int(msg.custom_mode) & 0xFF
        elif t == 'ATTITUDE':
            with self._lock:
                self._yaw_rate = float(msg.yawspeed)
                self._yaw = float(msg.yaw)
                self._attitude_q = ned_frd_rpy_to_enu_quat(
                    msg.roll, msg.pitch, msg.yaw)
            self._publish_attitude(msg)
        elif t == 'LOCAL_POSITION_NED':
            with self._lock:
                self._local_pos_ned = (msg.x, msg.y, msg.z)
                self._local_vel_ned = (msg.vx, msg.vy, msg.vz)
                self._have_local_pos = True
            self._publish_local_position(msg)
        elif t == 'SYS_STATUS':
            self._publish_battery(msg.voltage_battery / 1000.0,
                                  msg.current_battery / 100.0
                                  if msg.current_battery >= 0 else float('nan'),
                                  msg.battery_remaining / 100.0)
        elif t == 'BATTERY_STATUS':
            volt = msg.voltages[0] / 1000.0 if msg.voltages else float('nan')
            self._publish_battery(volt, float('nan'),
                                  msg.battery_remaining / 100.0
                                  if msg.battery_remaining >= 0 else float('nan'))
        elif t == 'GLOBAL_POSITION_INT':
            gps = NavSatFix()
            gps.header.stamp = self.get_clock().now().to_msg()
            gps.header.frame_id = 'gps'
            gps.latitude = msg.lat / 1e7
            gps.longitude = msg.lon / 1e7
            gps.altitude = msg.alt / 1000.0
            self._gps_pub.publish(gps)
        elif t == 'STATUSTEXT':
            st = String()
            st.data = msg.text
            self._statustext_pub.publish(st)
            self.get_logger().info(f'FC: {msg.text}')
        elif t == 'OPTICAL_FLOW':
            flow = String()
            flow.data = json.dumps({
                'quality': int(msg.quality),
                'flow_x': float(msg.flow_x),
                'flow_y': float(msg.flow_y),
                'flow_comp_m_x': float(msg.flow_comp_m_x),
                'flow_comp_m_y': float(msg.flow_comp_m_y),
                'ground_distance_m': float(msg.ground_distance),
            })
            self._flow_pub.publish(flow)
        elif t == 'DISTANCE_SENSOR':
            # downward ToF (MAV_SENSOR_ROTATION_PITCH_270 = 25); accept any
            # single-sensor rig as well so bench setups still light up GCS
            rng = Range()
            rng.header.stamp = self.get_clock().now().to_msg()
            rng.header.frame_id = 'rangefinder_down'
            rng.radiation_type = Range.INFRARED
            rng.field_of_view = 0.06
            rng.min_range = msg.min_distance / 100.0
            rng.max_range = msg.max_distance / 100.0
            rng.range = msg.current_distance / 100.0
            self._rangefinder_pub.publish(rng)
        elif t == 'HOME_POSITION':
            pass  # reserved for RTL planning fallback

    # ------------------------------------------------------- topic handlers
    def _on_cmd_vel(self, msg: Twist):
        with self._lock:
            self._last_cmd_vel = (msg, time.monotonic())
            self._pose_setpoint = None    # velocity commands take priority

    def _on_pose_setpoint(self, msg: PoseStamped):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self._lock:
            self._pose_setpoint = (msg.pose.pose.position.x,
                                   msg.pose.pose.position.y,
                                   msg.pose.pose.position.z, yaw,
                                   time.monotonic())
            self._last_cmd_vel = None

    def _on_vision(self, msg: Odometry):
        with self._lock:
            self._last_vision = (msg, time.monotonic())

    def _on_command(self, msg: String):
        try:
            cmd = json.loads(msg.data)
        except (ValueError, TypeError) as exc:
            self.get_logger().warning(f'bad /fc/cmd JSON: {exc}')
            return
        name = str(cmd.get('command', '')).lower()
        if name == 'arm':
            self._arm(True)
        elif name == 'disarm':
            self._arm(False, force=bool(cmd.get('force', False)))
        elif name == 'kill':
            # ROXX GCS emergency KILL: force-disarm (magic 21196) +
            # MAV_CMD_DO_FLIGHTTERMINATION — cuts all ESC outputs.
            self._kill()
        elif name == 'hold':
            self._set_mode('LOITER')
        elif name == 'takeoff':
            self._takeoff(float(cmd.get('altitude', 1.5)))
        elif name == 'mode':
            self._set_mode(str(cmd.get('mode', 'GUIDED')).upper())
        elif name == 'land':
            self._set_mode('LAND')
        elif name == 'rtl':
            self._set_mode('RTL')
        elif name == 'yaw':
            yaw = float(cmd.get('yaw', 0.0))
            with self._lock:
                px, py, pz = self._local_pos_ned if self._have_local_pos \
                    else (0.0, 0.0, 0.0)
            x, y, z = ned_to_enu_pos((px, py, pz))
            with self._lock:
                self._pose_setpoint = (x, y, z, yaw, time.monotonic())
                self._last_cmd_vel = None
        elif name == 'goto':
            yaw = float(cmd.get('yaw', 0.0))
            with self._lock:
                self._pose_setpoint = (float(cmd.get('x', 0.0)),
                                       float(cmd.get('y', 0.0)),
                                       float(cmd.get('z', 0.0)),
                                       yaw, time.monotonic())
                self._last_cmd_vel = None
        else:
            self.get_logger().warning(f'unknown /fc/cmd: {name}')

    def _srv_arm(self, req, res):
        self._arm(True)
        res.success = True
        res.message = 'arm requested'
        return res

    def _srv_disarm(self, req, res):
        self._arm(False)
        res.success = True
        res.message = 'disarm requested'
        return res

    # ----------------------------------------------------------- FC commands
    def _send(self, fn, *args):
        with self._tx_lock:
            if self._master is None or not self._link_ready:
                return False
            try:
                fn(*args)
                return True
            except Exception as exc:
                self.get_logger().warning(f'MAVLink tx failed: {exc}')
                return False

    def _arm(self, arm: bool, force: bool = False):
        # param2 = 21196 forces disarm past interlocks (ArduPilot convention)
        ok = self._send(self._master.mav.command_long_send,
                        self._target_sys, self._target_component,
                        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                        0, 1.0 if arm else 0.0,
                        21196.0 if (force and not arm) else 0.0,
                        0, 0, 0, 0, 0)
        self.get_logger().info(f'{"arm" if arm else "disarm"}'
                               f'{" (force)" if force and not arm else ""}'
                               f' -> {ok}')

    def _kill(self):
        """Emergency kill: force-disarm + flight termination (ESC outputs cut)."""
        self._arm(False, force=True)
        ok = self._send(self._master.mav.command_long_send,
                        self._target_sys, self._target_component,
                        mavutil.mavlink.MAV_CMD_DO_FLIGHTTERMINATION,
                        0, 1.0, 0, 0, 0, 0, 0, 0)
        self.get_logger().error(f'EMERGENCY KILL sent (flight_termination={ok})')

    def _set_mode(self, mode_name: str):
        mode_id = COPTER_MODES.get(mode_name.upper())
        if mode_id is None:
            self.get_logger().warning(f'unknown copter mode {mode_name}')
            return False
        ok = self._send(self._master.mav.set_mode_send,
                        self._target_sys,
                        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                        mode_id)
        self.get_logger().info(f'set mode {mode_name}({mode_id}) -> {ok}')
        return ok

    def _takeoff(self, altitude: float):
        self._set_mode('GUIDED')
        time.sleep(0.3)
        self._arm(True)
        time.sleep(0.3)
        ok = self._send(self._master.mav.command_long_send,
                        self._target_sys, self._target_component,
                        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                        0, 0, 0, 0, 0, 0, 0, float(altitude))
        self.get_logger().info(f'takeoff {altitude} m -> {ok}')

    # ----------------------------------------------------------- tx streams
    def _tx_heartbeat(self):
        if MAVLINK_AVAILABLE:
            self._send(self._master.mav.heartbeat_send,
                       mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                       mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)

    def _tx_setpoints(self):
        if self._master is None or not self._link_ready:
            return
        now = time.monotonic()
        boot_ms = self._master.time_boot_ms() if self._master else 0
        with self._lock:
            cmd_vel = self._last_cmd_vel
            pose_sp = self._pose_setpoint
        if pose_sp is not None:
            x, y, z, yaw, t = pose_sp
            if now - t < 30.0:   # position setpoints persist (guided hold)
                nx, ny, nz = enu_to_ned_pos((x, y, z))
                self._send(self._master.mav.set_position_target_local_ned_send,
                           boot_ms, self._target_sys, self._target_component,
                           mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                           MASK_POS_YAW, nx, ny, nz, 0, 0, 0, 0, 0, 0,
                           math.pi / 2.0 - yaw, 0.0)
                return
        if cmd_vel is not None:
            twist, t = cmd_vel
            if now - t <= self._cmd_timeout:
                # body FLU -> body FRD, then rotate into local NED by yaw
                v_frd = np.array([twist.linear.x, -twist.linear.y,
                                  -twist.linear.z])
                with self._lock:
                    yaw_ned = self._yaw   # FC ATTITUDE yaw is already NED heading
                c, s = math.cos(yaw_ned), math.sin(yaw_ned)
                vn = c * v_frd[0] - s * v_frd[1]
                ve = s * v_frd[0] + c * v_frd[1]
                vd = v_frd[2]
                yaw_rate_ned = -twist.angular.z   # ENU CCW -> NED CW
                self._send(self._master.mav.set_position_target_local_ned_send,
                           boot_ms, self._target_sys, self._target_component,
                           mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                           MASK_VEL_YAWRATE, 0, 0, 0, vn, ve, vd, 0, 0, 0,
                           0.0, yaw_rate_ned)
            else:
                # stale velocity command -> brake to zero velocity once
                with self._lock:
                    self._last_cmd_vel = None
                self._send(self._master.mav.set_position_target_local_ned_send,
                           boot_ms, self._target_sys, self._target_component,
                           mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                           MASK_VEL_YAWRATE, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                           0.0, 0.0)

    def _tx_vision(self):
        with self._lock:
            vis = self._last_vision
        if vis is None or self._master is None or not self._link_ready:
            return
        odom, _ = vis
        q = (odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
             odom.pose.pose.orientation.z, odom.pose.pose.orientation.w)
        roll, pitch, yaw = enu_to_ned_rpy(q)
        nx, ny, nz = enu_to_ned_pos((odom.pose.pose.position.x,
                                     odom.pose.pose.position.y,
                                     odom.pose.pose.position.z))
        usec = int(time.time() * 1e6)
        try:
            self._send(self._master.mav.vision_position_estimate_send,
                       usec, nx, ny, nz, roll, pitch, yaw, [0.0] * 21)
        except TypeError:
            self._send(self._master.mav.vision_position_estimate_send,
                       usec, nx, ny, nz, roll, pitch, yaw)

    # ---------------------------------------------------------- ROS publish
    def _publish_connected(self):
        self._connected_pub.publish(
            Bool(data=self._master is not None and self._link_ready))
        with self._lock:
            armed, mode_id = self._armed, self._mode_id
        hb = String()
        hb.data = json.dumps({
            'connected': self._master is not None and self._link_ready,
            'armed': armed,
            'mode': MODE_BY_ID.get(mode_id, str(mode_id)),
        })
        self._heartbeat_pub.publish(hb)

    def _publish_attitude(self, msg):
        imu = Imu()
        imu.header.stamp = self.get_clock().now().to_msg()
        imu.header.frame_id = self._base_frame
        with self._lock:
            q = list(self._attitude_q)
        imu.orientation.x, imu.orientation.y = q[0], q[1]
        imu.orientation.z, imu.orientation.w = q[2], q[3]
        # body FRD rates -> body FLU
        imu.angular_velocity.x = float(msg.rollspeed)
        imu.angular_velocity.y = -float(msg.pitchspeed)
        imu.angular_velocity.z = -float(msg.yawspeed)
        imu.orientation_covariance[0] = 0.02
        self._att_pub.publish(imu)

    def _publish_local_position(self, msg):
        if not self.get_parameter('publish_fc_odom').value:
            return
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = self._odom_frame
        odom.child_frame_id = self._base_frame
        x, y, z = ned_to_enu_pos((msg.x, msg.y, msg.z))
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = z
        with self._lock:
            q = list(self._attitude_q)
        odom.pose.pose.orientation.x = q[0]
        odom.pose.pose.orientation.y = q[1]
        odom.pose.pose.orientation.z = q[2]
        odom.pose.pose.orientation.w = q[3]
        vx, vy, vz = ned_to_enu_pos((msg.vx, msg.vy, msg.vz))
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.linear.z = vz
        self._odom_pub.publish(odom)

    def _publish_battery(self, voltage, current, percentage):
        bat = BatteryState()
        bat.header.stamp = self.get_clock().now().to_msg()
        bat.voltage = float(voltage)
        bat.current = float(current)
        bat.percentage = float(percentage)
        self._batt_pub.publish(bat)

    # -------------------------------------------------------------- teardown
    def destroy_node(self):
        self._stop.set()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MavlinkBridge()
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
