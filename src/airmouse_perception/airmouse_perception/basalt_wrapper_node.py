#!/usr/bin/env python3
"""Basalt VIO wrapper for the AirMouse drone (NIDAR / Team Roxx Air Vehicles).

Publishes 6-DoF visual-inertial odometry on ``/vio/odom`` and feeds ArduPilot's
EKF3 with ``VISION_POSITION_ESTIMATE`` (MAVLink) so the Zerodrag Strix H7 fuses
the OAK-D Lite VIO solution.

Pose sources, selected by configuration:

* **Basalt process** (``hw``): spawns the Basalt VIO binary with the user
  calibration config and tails its TUM-format trajectory output
  (``basalt_result``) at 10 Hz. Enable with ``basalt_executable`` +
  ``basalt_config``.
* **External VIO passthrough**: set ``input_odom_topic`` (e.g. a ``basalt_ros``
  node, or the simulator mock stream ``/sim/vio/odom`` in ``sitl`` mode).
* **IMU dead-reckoning fallback** (``hw`` only, when Basalt is not installed):
  a crude accel/gyro integrator that keeps the full autonomy loop alive on the
  bench — clearly logged as degraded.

MAVLink vision output paths (both end up as ``VISION_POSITION_ESTIMATE``):

* ``mavlink_endpoint`` set (``sitl``: ``udpin:0.0.0.0:14552``) — this node
  owns a direct MAVLink link and sends vision frames itself.
* ``mavlink_endpoint`` empty (``hw``) — the single UART to the flight
  controller is owned by ``mavlink_bridge_node.py``, which forwards
  ``/vio/vision_estimate`` (published here) at the configured vision rate.
"""

import math
import os
import shutil
import subprocess
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

try:
    from pymavlink import mavutil
    MAVLINK_AVAILABLE = True
except ImportError:
    mavutil = None
    MAVLINK_AVAILABLE = False

# World-frame rotation helpers (ENU/FLU  <->  NED/FRD aerospace convention).
R_NED_ENU = np.array([[0.0, 1.0, 0.0],
                      [1.0, 0.0, 0.0],
                      [0.0, 0.0, -1.0]])
R_FLU_FRD = np.diag([1.0, -1.0, -1.0])


def quat_to_rot(q):
    """geometry_msgs quaternion [x, y, z, w] -> 3x3 rotation matrix."""
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rot_to_quat(R):
    """3x3 rotation matrix -> [x, y, z, w]."""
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
    """ENU/FLU attitude quaternion -> (roll, pitch, yaw) of NED/FRD aerospace."""
    R_enu_flu = quat_to_rot(q_enu_flu)
    R_ned_frd = R_NED_ENU @ R_enu_flu @ R_FLU_FRD
    pitch = math.asin(max(-1.0, min(1.0, -R_ned_frd[2, 0])))
    roll = math.atan2(R_ned_frd[2, 1], R_ned_frd[2, 2])
    yaw = math.atan2(R_ned_frd[1, 0], R_ned_frd[0, 0])
    return roll, pitch, yaw


def enu_to_ned_pos(p_enu):
    x, y, z = p_enu
    return (y, x, -z)


class BasaltRunner:
    """Spawns the Basalt binary and tail-reads its TUM trajectory output."""

    def __init__(self, node: 'BasaltWrapper', executable: str, config: str,
                 result_path: str, extra_args):
        self._node = node
        self._result_path = result_path
        cmd = [executable]
        if config:
            cmd += ['--config', config]
        cmd += list(extra_args)
        if '--result' not in cmd:
            cmd += ['--result', result_path]
        self._cmd = cmd
        self._proc = None
        self._thread = None
        self._stop = threading.Event()
        self._poses = []          # (t, x, y, z, qx, qy, qz, qw)
        self._lock = threading.Lock()

    def start(self):
        try:
            self._proc = subprocess.Popen(
                self._cmd, stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE, text=True)
        except OSError as exc:
            self._node.get_logger().error(f'failed to spawn Basalt: {exc}')
            return False
        self._thread = threading.Thread(target=self._run, daemon=True,
                                        name='basalt-runner')
        self._thread.start()
        self._node.get_logger().info(f'Basalt started: {" ".join(self._cmd)}')
        return True

    def _run(self):
        # Tail the TUM trajectory file (x y z qx qy qz qw timestamp).
        pos = 0
        while not self._stop.is_set():
            try:
                with open(self._result_path, 'r') as fh:
                    fh.seek(pos)
                    for line in fh:
                        pos = fh.tell()
                        parts = line.split()
                        if len(parts) < 8:
                            continue
                        try:
                            vals = [float(v) for v in parts[:8]]
                        except ValueError:
                            continue
                        with self._lock:
                            self._poses.append(vals)
                            if len(self._poses) > 200:
                                self._poses.pop(0)
            except OSError:
                pass
            if self._proc is not None and self._proc.poll() is not None:
                err = (self._proc.stderr.read() or '')[-400:] \
                    if self._proc.stderr else ''
                self._node.get_logger().error(f'Basalt exited '
                                              f'({self._proc.returncode}): {err}')
                break
            time.sleep(0.1)

    def latest_pose(self):
        with self._lock:
            return self._poses[-1] if self._poses else None

    def stop(self):
        self._stop.set()
        if self._proc is not None and self._proc.poll() is None:
            self._proc.terminate()
            try:
                self._proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self._proc.kill()


class MavlinkVisionSender:
    """Direct MAVLink link that streams VISION_POSITION_ESTIMATE to ArduPilot."""

    def __init__(self, node: 'BasaltWrapper', endpoint: str, rate: float):
        self._node = node
        self._endpoint = endpoint
        self._rate = rate
        self._stop = threading.Event()
        self._thread = None
        self._master = None
        self._latest = None       # (x, y, z, roll, pitch, yaw)
        self._lock = threading.Lock()

    def start(self):
        if not MAVLINK_AVAILABLE:
            self._node.get_logger().error('pymavlink not installed — cannot send '
                                          'direct VISION_POSITION_ESTIMATE')
            return False
        self._thread = threading.Thread(target=self._run, daemon=True,
                                        name='vision-mavlink')
        self._thread.start()
        return True

    def update(self, ned_pose):
        with self._lock:
            self._latest = ned_pose

    def _run(self):
        while not self._stop.is_set() and rclpy.ok():
            try:
                self._master = mavutil.mavlink_connection(
                    self._endpoint, source_system=254)
                self._node.get_logger().info(
                    f'vision link up: {self._endpoint}')
                last_hb = 0.0
                while not self._stop.is_set() and rclpy.ok():
                    now = time.monotonic()
                    if now - last_hb > 1.0:
                        self._master.mav.heartbeat_send(
                            mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                            mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                        last_hb = now
                    with self._lock:
                        pose = self._latest
                    if pose is not None:
                        self._send_vision(pose)
                    time.sleep(1.0 / self._rate)
            except Exception as exc:
                self._node.get_logger().warning(
                    f'vision link error ({exc}); retrying in 2 s')
                time.sleep(2.0)

    def _send_vision(self, pose):
        x, y, z, roll, pitch, yaw = pose
        usec = int(time.time() * 1e6)
        try:  # newer pymavlink/dialects accept a 21-entry covariance array
            self._master.mav.vision_position_estimate_send(
                usec, x, y, z, roll, pitch, yaw, [0.0] * 21)
        except TypeError:
            self._master.mav.vision_position_estimate_send(
                usec, x, y, z, roll, pitch, yaw)

    def stop(self):
        self._stop.set()


class BasaltWrapper(Node):

    def __init__(self):
        super().__init__('basalt_wrapper')

        self.declare_parameter('mode', 'hw')
        self.declare_parameter('imu_topic', '/oakd/imu')
        self.declare_parameter('image_topic', '/oakd/rgb/image_raw')
        self.declare_parameter('input_odom_topic', '')
        self.declare_parameter('basalt_executable', 'basalt')
        self.declare_parameter('basalt_config', '')
        self.declare_parameter('basalt_args', [''])
        self.declare_parameter('basalt_result', '/tmp/airmouse_basalt_result.tum')
        self.declare_parameter('imu_sink', '')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('vision_rate', 30.0)
        self.declare_parameter('mavlink_endpoint', '')
        self.declare_parameter('fallback_integrate_imu', True)
        self.declare_parameter('fallback_z_hold', 1.5)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self._mode = str(g('mode')).lower()
        self._odom_frame = str(g('odom_frame'))
        self._base_frame = str(g('base_frame'))
        self._publish_tf = bool(g('publish_tf'))
        self._vision_rate = float(g('vision_rate'))
        self._fallback_z = float(g('fallback_z_hold'))
        self._use_fallback = bool(g('fallback_integrate_imu'))

        self._odom_pub = self.create_publisher(Odometry, '/vio/odom', 10)
        self._vision_pub = self.create_publisher(Odometry, '/vio/vision_estimate',
                                                 10)
        self._status_pub = self.create_publisher(String, '/vio/status', 10)
        self._tf_broadcaster = TransformBroadcaster(self) if self._publish_tf else None

        # Latest pose in ENU (position m, quaternion [x,y,z,w], velocities).
        self._pose_lock = threading.Lock()
        self._pose = None
        self._source = 'none'

        # ---- pose source wiring --------------------------------------------
        input_odom = str(g('input_odom_topic'))
        if input_odom:
            self._source = f'passthrough({input_odom})'
            self.create_subscription(Odometry, input_odom, self._on_input_odom, 10)
            self.get_logger().info(f'VIO passthrough from {input_odom}')
        elif self._mode == 'hw':
            exe = str(g('basalt_executable'))
            cfg = str(g('basalt_config'))
            if exe and shutil.which(exe) and cfg and os.path.isfile(cfg):
                args = [str(a) for a in g('basalt_args') if str(a)]
                self._basalt = BasaltRunner(self, exe, cfg,
                                            str(g('basalt_result')), args)
                if self._basalt.start():
                    self._source = f'basalt({exe})'
                    self.create_timer(0.1, self._poll_basalt)
                else:
                    self._basalt = None
            else:
                self._basalt = None
                self.get_logger().warning(
                    'Basalt executable/config not found '
                    f'(exe={exe!r}, config={cfg!r}) — '
                    'falling back to IMU dead-reckoning (DEGRADED, bench use '
                    'only). Install Basalt or set input_odom_topic.')
            if self._source == 'none' and self._use_fallback:
                self._source = 'imu-dead-reckoning'
                self._imu_state = {'p': np.zeros(3), 'v': np.zeros(3),
                                   'q': [0.0, 0.0, 0.0, 1.0], 'yaw': 0.0,
                                   't': None}
                self.create_subscription(Imu, str(g('imu_topic')),
                                         self._on_imu_fallback,
                                         qos_profile_sensor_data)
        else:
            self.get_logger().warning(
                f"mode={self._mode} without input_odom_topic — no VIO source")

        # ---- MAVLink vision output ------------------------------------------
        endpoint = str(g('mavlink_endpoint'))
        self._vision_sender = None
        if endpoint:
            self._vision_sender = MavlinkVisionSender(self, endpoint,
                                                      self._vision_rate)
            self._vision_sender.start()
        else:
            self.get_logger().info(
                'mavlink_endpoint empty: /vio/vision_estimate is forwarded to '
                'the FC by mavlink_bridge_node.py (shared UART ownership)')

        self.create_timer(1.0, self._publish_status)
        self.get_logger().info(f'basalt_wrapper up (source={self._source})')

    # ------------------------------------------------------------ sources
    def _on_input_odom(self, msg: Odometry):
        self._set_pose_from_odom(msg)

    def _set_pose_from_odom(self, msg: Odometry):
        with self._pose_lock:
            self._pose = {
                'x': msg.pose.pose.position.x,
                'y': msg.pose.pose.position.y,
                'z': msg.pose.pose.position.z,
                'q': [msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
                      msg.pose.pose.orientation.z, msg.pose.pose.orientation.w],
                'vx': msg.twist.twist.linear.x,
                'vy': msg.twist.twist.linear.y,
                'vz': msg.twist.twist.linear.z,
            }
        self._emit()

    def _poll_basalt(self):
        pose = self._basalt.latest_pose() if self._basalt else None
        if pose is None:
            return
        # TUM trajectory line: x y z qx qy qz qw timestamp (ENU, base in world)
        with self._pose_lock:
            self._pose = {'x': pose[0], 'y': pose[1], 'z': pose[2],
                          'q': [pose[3], pose[4], pose[5], pose[6]],
                          'vx': 0.0, 'vy': 0.0, 'vz': 0.0}
        self._emit()

    def _on_imu_fallback(self, msg: Imu):
        """Crude strapdown integration so the loop stays alive without Basalt."""
        st = self._imu_state
        now = time.monotonic()
        if st['t'] is None:
            st['t'] = now
            return
        dt = min(0.05, now - st['t'])
        st['t'] = now
        yaw = st['yaw'] + msg.angular_velocity.z * dt
        st['yaw'] = math.atan2(math.sin(yaw), math.cos(yaw))
        cy, sy = math.cos(st['yaw']), math.sin(st['yaw'])
        ax = msg.linear_acceleration.x * cy - msg.linear_acceleration.y * sy
        ay = msg.linear_acceleration.x * sy + msg.linear_acceleration.y * cy
        st['v'][:2] += np.array([ax, ay]) * dt
        st['v'] *= 0.985                      # leaky integrator limits drift
        st['p'] += st['v'] * dt
        st['p'][2] = self._fallback_z        # height hold stand-in
        q = [0.0, 0.0, math.sin(st['yaw'] / 2.0), math.cos(st['yaw'] / 2.0)]
        with self._pose_lock:
            self._pose = {'x': float(st['p'][0]), 'y': float(st['p'][1]),
                          'z': float(st['p'][2]), 'q': q,
                          'vx': float(st['v'][0]), 'vy': float(st['v'][1]),
                          'vz': 0.0}
        self._emit()

    # ------------------------------------------------------------- outputs
    def _emit(self):
        with self._pose_lock:
            pose = dict(self._pose) if self._pose else None
        if pose is None:
            return
        stamp = self.get_clock().now().to_msg()

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self._odom_frame
        odom.child_frame_id = self._base_frame
        odom.pose.pose.position.x = pose['x']
        odom.pose.pose.position.y = pose['y']
        odom.pose.pose.position.z = pose['z']
        odom.pose.pose.orientation.x = pose['q'][0]
        odom.pose.pose.orientation.y = pose['q'][1]
        odom.pose.pose.orientation.z = pose['q'][2]
        odom.pose.pose.orientation.w = pose['q'][3]
        odom.twist.twist.linear.x = pose['vx']
        odom.twist.twist.linear.y = pose['vy']
        odom.twist.twist.linear.z = pose['vz']
        for i in range(3):
            odom.pose.covariance[i * 7] = 0.04      # 0.2 m sigma
            odom.pose.covariance[(i + 3) * 7] = 0.02
        self._odom_pub.publish(odom)
        self._vision_pub.publish(odom)

        if self._tf_broadcaster is not None:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self._odom_frame
            tf.child_frame_id = self._base_frame
            tf.transform.translation.x = pose['x']
            tf.transform.translation.y = pose['y']
            tf.transform.translation.z = pose['z']
            tf.transform.rotation.x = pose['q'][0]
            tf.transform.rotation.y = pose['q'][1]
            tf.transform.rotation.z = pose['q'][2]
            tf.transform.rotation.w = pose['q'][3]
            self._tf_broadcaster.sendTransform(tf)

        if self._vision_sender is not None:
            roll, pitch, yaw = enu_to_ned_rpy(pose['q'])
            nx, ny, nz = enu_to_ned_pos((pose['x'], pose['y'], pose['z']))
            self._vision_sender.update((nx, ny, nz, roll, pitch, yaw))

    def _publish_status(self):
        msg = String()
        import json
        msg.data = json.dumps({'source': self._source,
                               'vision_sender': self._vision_sender is not None})
        self._status_pub.publish(msg)

    def destroy_node(self):
        if getattr(self, '_basalt', None) is not None:
            self._basalt.stop()
        if self._vision_sender is not None:
            self._vision_sender.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BasaltWrapper()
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
