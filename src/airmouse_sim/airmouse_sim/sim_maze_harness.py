#!/usr/bin/env python3
"""Simulation maze harness for the AirMouse drone (no flight hardware needed).

Generates a deterministic **15 m x 15 m wooden-partition maze** with hidden
survivor targets ``S1``–``S6`` (seeded by ``maze_seed``) around the SITL home
position, and mimics every sensor the real airframe provides:

* ``/scan`` (``sensor_msgs/LaserScan``) — raycast 2D LiDAR from the true drone
  pose against the wooden partitions (Gaussian range noise).
* ``/sim/vio/odom`` (``nav_msgs/Odometry``) — mock VIO: true pose + white
  noise + slow random-walk drift, consumed by ``basalt_wrapper_node.py``
  exactly like a real VIO stream.
* ``/sim/detections`` (``vision_msgs/Detection3DArray``) — mock Spatial-YOLO:
  a survivor produces a detection in ``oakd_frame`` (FLU) when it is inside
  the camera FOV + ``detection_range`` with line of sight through the maze.
* ``/oakd/rgb/image_raw`` (``sensor_msgs/Image``) — synthetic top-down camera
  feed rendered with OpenCV (served as MJPEG by ``oakd_bridge_node.py``).
* ``/sim/ground_truth/pose``, ``/sim/ground_truth/survivors``,
  ``/sim/ground_truth/map`` — ground truth for scoring/debug.

Ground-truth pose comes from ArduPilot SITL over MAVLink
(``udpin:0.0.0.0:14553``, fed by MAVProxy ``--out``), so the real ArduPilot
firmware flies the drone and the harness only mimics the *world and sensors*.
With ``pose_source: cmd_vel`` the harness integrates ``/cmd_vel`` itself for
standalone testing without SITL.
"""

import json
import math
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

try:
    from pymavlink import mavutil
    MAVLINK_AVAILABLE = True
except ImportError:
    mavutil = None
    MAVLINK_AVAILABLE = False

R_NED_ENU = np.array([[0.0, 1.0, 0.0],
                      [1.0, 0.0, 0.0],
                      [0.0, 0.0, -1.0]])
R_FLU_FRD = np.diag([1.0, -1.0, -1.0])


# ======================================================================
# Pure world-model helpers (unit-testable without ROS)
# ======================================================================

def generate_maze(seed: int, size_m: float) -> list:
    """Deterministic wooden-partition maze as wall segments [(x1,y1,x2,y2)].

    Outer boundary + jittered internal partition lines (3 vertical, 3
    horizontal) each broken by two door gaps — a walkable, maze-like arena.
    """
    rng = np.random.default_rng(seed)
    half = size_m / 2.0
    segs = [(-half, -half, half, -half), (half, -half, half, half),
            (half, half, -half, half), (-half, half, -half, -half)]

    def add_partition(axis: int):
        pos = rng.uniform(-half + size_m * 0.15, half - size_m * 0.15)
        if axis == 0:      # vertical wall at x = pos
            cuts = sorted(rng.uniform(-half + 1.0, half - 1.0, 2))
            gaps = [(cuts[0] - rng.uniform(0.6, 1.0), cuts[0] + rng.uniform(0.6, 1.0)),
                    (cuts[1] - rng.uniform(0.6, 1.0), cuts[1] + rng.uniform(0.6, 1.0))]
            pieces = [(-half, gaps[0][0]), (gaps[0][1], gaps[1][0]),
                      (gaps[1][1], half)]
            for a, b in pieces:
                if b - a > 0.4:
                    segs.append((pos, a, pos, b))
        else:              # horizontal wall at y = pos
            cuts = sorted(rng.uniform(-half + 1.0, half - 1.0, 2))
            gaps = [(cuts[0] - rng.uniform(0.6, 1.0), cuts[0] + rng.uniform(0.6, 1.0)),
                    (cuts[1] - rng.uniform(0.6, 1.0), cuts[1] + rng.uniform(0.6, 1.0))]
            pieces = [(-half, gaps[0][0]), (gaps[0][1], gaps[1][0]),
                      (gaps[1][1], half)]
            for a, b in pieces:
                if b - a > 0.4:
                    segs.append((a, pos, b, pos))

    for _ in range(3):
        add_partition(0)
        add_partition(1)

    for i in range(len(segs)):
        x1, y1, x2, y2 = segs[i]
        segs[i] = (float(x1), float(y1), float(x2), float(y2))
    return segs


def place_survivors(seed: int, segments: list, n: int, size_m: float,
                    min_clearance: float = 1.2) -> list:
    """Random survivor positions: inside the arena, away from walls and home."""
    rng = np.random.default_rng(seed + 777)
    half = size_m / 2.0 - 1.0
    pts = []
    attempts = 0
    while len(pts) < n and attempts < 2000:
        attempts += 1
        x = float(rng.uniform(-half, half))
        y = float(rng.uniform(-half, half))
        if math.hypot(x, y) < 1.8:          # keep clear of home/takeoff
            continue
        if any(point_segment_distance(x, y, *s) < min_clearance for s in segments):
            continue
        if any(math.hypot(x - px, y - py) < 1.5 for px, py in pts):
            continue
        pts.append((x, y))
    while len(pts) < n:                      # deterministic fallback
        pts.append((float(rng.uniform(-half, half)),
                    float(rng.uniform(-half, half))))
    return pts


def point_segment_distance(px, py, x1, y1, x2, y2) -> float:
    dx, dy = x2 - x1, y2 - y1
    L2 = dx * dx + dy * dy
    if L2 < 1e-12:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / L2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def raycast(px: float, py: float, angles: np.ndarray, segments: list,
            max_range: float) -> np.ndarray:
    """Distances from (px, py) along each angle to the nearest wall segment."""
    ranges = np.full(len(angles), max_range, dtype=np.float32)
    cos_a = np.cos(angles)
    sin_a = np.sin(angles)
    for (x1, y1, x2, y2) in segments:
        sx, sy = x2 - x1, y2 - y1
        for i in range(len(angles)):
            dx, dy = cos_a[i], sin_a[i]
            denom = dx * sy - dy * sx
            if abs(denom) < 1e-12:
                continue
            t = ((x1 - px) * sy - (y1 - py) * sx) / denom
            u = ((x1 - px) * dy - (y1 - py) * dx) / denom
            if 0.0 <= u <= 1.0 and 0.05 < t < ranges[i]:
                ranges[i] = t
    return ranges


def line_of_sight(px: float, py: float, tx: float, ty: float,
                  segments: list) -> bool:
    """True when no wall segment blocks the straight line (px,py)->(tx,ty)."""
    dx, dy = tx - px, ty - py
    L2 = dx * dx + dy * dy
    if L2 < 1e-12:
        return True
    for (x1, y1, x2, y2) in segments:
        sx, sy = x2 - x1, y2 - y1
        denom = dx * sy - dy * sx
        if abs(denom) < 1e-12:
            continue
        t = ((x1 - px) * sy - (y1 - py) * sx) / denom
        u = ((x1 - px) * dy - (y1 - py) * dx) / denom
        if 0.0 < t < 1.0 and 0.0 <= u <= 1.0:
            return False
    return True


def ned_to_enu_quat_rpy(roll, pitch, yaw):
    """NED/FRD RPY -> (ENU/FLU quaternion [x,y,z,w], ENU yaw)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    R_ned_frd = np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])
    R_enu_flu = R_NED_ENU.T @ R_ned_frd @ R_FLU_FRD
    tr = np.trace(R_enu_flu)
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [(R_enu_flu[2, 1] - R_enu_flu[1, 2]) / s,
             (R_enu_flu[0, 2] - R_enu_flu[2, 0]) / s,
             (R_enu_flu[1, 0] - R_enu_flu[0, 1]) / s, 0.25 * s]
    else:
        q = [0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)]
    yaw_enu = math.atan2(2.0 * (q[3] * q[2] + q[0] * q[1]),
                         1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]))
    return q, yaw_enu


# ======================================================================
# ROS 2 node
# ======================================================================

class SimMazeHarness(Node):

    def __init__(self):
        super().__init__('sim_maze_harness')

        self.declare_parameter('mode', 'sitl')
        self.declare_parameter('maze_seed', 42)
        self.declare_parameter('arena_size_m', 15.0)
        self.declare_parameter('wall_thickness_m', 0.12)
        self.declare_parameter('num_survivors', 6)
        self.declare_parameter('survivor_ids', ['S1', 'S2', 'S3', 'S4', 'S5', 'S6'])
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('scan_rays', 720)
        self.declare_parameter('scan_rate', 10.0)
        self.declare_parameter('max_range', 12.0)
        self.declare_parameter('range_noise_std', 0.012)
        self.declare_parameter('odom_topic', '/sim/vio/odom')
        self.declare_parameter('odom_rate', 30.0)
        self.declare_parameter('odom_noise_pos', 0.01)
        self.declare_parameter('odom_drift_per_s', 0.0015)
        self.declare_parameter('detections_topic', '/sim/detections')
        self.declare_parameter('detection_rate', 5.0)
        self.declare_parameter('detection_range', 6.0)
        self.declare_parameter('camera_hfov', 1.22173)
        self.declare_parameter('image_topic', '/oakd/rgb/image_raw')
        self.declare_parameter('image_rate', 10.0)
        self.declare_parameter('mavlink_url', 'udpin:0.0.0.0:14553')
        self.declare_parameter('pose_source', 'mavlink')
        self.declare_parameter('standalone_rate', 50.0)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self._size = float(g('arena_size_m'))
        self._seed = int(g('maze_seed'))
        self._max_range = float(g('max_range'))
        self._noise = float(g('range_noise_std'))
        self._odom_noise = float(g('odom_noise_pos'))
        self._drift_rate = float(g('odom_drift_per_s'))
        self._det_range = float(g('detection_range'))
        self._hfov = float(g('camera_hfov'))
        self._ids = [str(s) for s in g('survivor_ids')]
        self._pose_source = str(g('pose_source')).lower()

        # ---- world --------------------------------------------------------
        self._segments = generate_maze(self._seed, self._size)
        self._survivors = place_survivors(self._seed, self._segments,
                                          int(g('num_survivors')), self._size)
        self.get_logger().info(
            f'sim maze seeded ({self._seed}): {len(self._segments)} wall '
            f'segments, survivors: '
            f'{[(self._ids[i] if i < len(self._ids) else f"S?{i}", round(p[0], 1), round(p[1], 1)) for i, p in enumerate(self._survivors)]}')

        # ---- truth pose state --------------------------------------------
        self._lock = threading.Lock()
        self._pose = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0, 'q': [0, 0, 0, 1]}
        self._drift = np.zeros(2)
        self._rng = np.random.default_rng(self._seed + 1)
        self._stop = threading.Event()
        self._mav = None

        # ---- publishers ---------------------------------------------------
        self._scan_pub = self.create_publisher(LaserScan, str(g('scan_topic')),
                                               qos_profile_sensor_data)
        self._odom_pub = self.create_publisher(Odometry, str(g('odom_topic')), 10)
        self._gt_pose_pub = self.create_publisher(PoseStamped,
                                                  '/sim/ground_truth/pose', 10)
        self._gt_surv_pub = self.create_publisher(String,
                                                  '/sim/ground_truth/survivors', 10)
        self._gt_map_pub = self.create_publisher(OccupancyGrid,
                                                 '/sim/ground_truth/map', 10)
        self._det_pub = self.create_publisher(Detection3DArray,
                                              str(g('detections_topic')), 10)
        self._image_pub = self.create_publisher(String, '/sim/status', 10)

        # image topic (synthetic camera) — direct Image publisher
        from sensor_msgs.msg import Image
        self._img_pub = self.create_publisher(Image, str(g('image_topic')), 10)

        # ---- pose source ---------------------------------------------------
        if self._pose_source == 'mavlink':
            if MAVLINK_AVAILABLE:
                threading.Thread(target=self._mavlink_pose_loop,
                                 args=(str(g('mavlink_url')),),
                                 daemon=True, name='sim-mavlink').start()
            else:
                self.get_logger().error('pymavlink missing — falling back to '
                                        'cmd_vel pose integration')
                self._pose_source = 'cmd_vel'
        if self._pose_source == 'cmd_vel':
            self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)
            self.create_timer(1.0 / float(g('standalone_rate')),
                              self._integrate_cmd_vel)
            self._cmd = Twist()

        # ---- sensor timers -------------------------------------------------
        angles = np.linspace(-math.pi, math.pi, int(g('scan_rays')),
                             endpoint=False)
        self._scan_angles = angles
        self.create_timer(1.0 / float(g('scan_rate')), self._publish_scan)
        self.create_timer(1.0 / float(g('odom_rate')), self._publish_odom)
        self.create_timer(1.0 / float(g('detection_rate')), self._publish_detections)
        self.create_timer(1.0 / float(g('image_rate')), self._publish_image)
        self.create_timer(2.0, self._publish_ground_truth_map)
        self.create_timer(1.0, self._publish_gt_survivors)

        # Holybro H-Flow mimic: optical flow + downward ToF @ 10 Hz
        self._last_flow_pose = None
        self._flow_pub_ros = None
        self._rng_pub_ros = None
        if self._pose_source != 'mavlink':
            # standalone mode has no MAVLink peer -> publish ROS topics directly
            from std_msgs.msg import String as _String
            self._flow_pub_ros = self.create_publisher(_String,
                                                       '/fc/optical_flow', 10)
            from sensor_msgs.msg import Range as _Range
            self._rng_pub_ros = self.create_publisher(_Range,
                                                      '/fc/rangefinder', 10)
        self.create_timer(0.1, self._publish_flow_tof)

        self.get_logger().info(
            f'sim harness up (pose_source={self._pose_source}, '
            f'arena={self._size}m, segments={len(self._segments)})')

    # -------------------------------------------------------- pose sources
    def _mavlink_pose_loop(self, url: str):
        while not self._stop.is_set() and rclpy.ok():
            try:
                self._mav = mavutil.mavlink_connection(url, source_system=253)
                self.get_logger().info(f'sim pose link up: {url}')
                while not self._stop.is_set() and rclpy.ok():
                    msg = self._mav.recv_match(blocking=True, timeout=1.0)
                    if msg is None:
                        continue
                    t = msg.get_type()
                    if t == 'LOCAL_POSITION_NED':
                        with self._lock:
                            self._pose['x'] = msg.y       # NED -> ENU
                            self._pose['y'] = msg.x
                            self._pose['z'] = -msg.z
                    elif t == 'ATTITUDE_QUATERNION':
                        q = [msg.q1, msg.q2, msg.q3, msg.q4]
                        # NED/FRD quaternion -> RPY
                        R = self._quat_to_rot(q)
                        pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
                        roll = math.atan2(R[2, 1], R[2, 2])
                        yaw_ned = math.atan2(R[1, 0], R[0, 0])
                        qe, yaw_enu = ned_to_enu_quat_rpy(roll, pitch, yaw_ned)
                        with self._lock:
                            self._pose['q'] = qe
                            self._pose['yaw'] = yaw_enu
            except Exception as exc:
                self.get_logger().warning(f'sim pose link error: {exc}; retry')
                time.sleep(2.0)

    @staticmethod
    def _quat_to_rot(q):
        x, y, z, w = q
        return np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ])

    def _on_cmd_vel(self, msg: Twist):
        self._cmd = msg

    def _integrate_cmd_vel(self):
        dt = 1.0 / 50.0
        with self._lock:
            yaw = self._pose['yaw']
            vx = self._cmd.linear.x * math.cos(yaw) \
                - self._cmd.linear.y * math.sin(yaw)
            vy = self._cmd.linear.x * math.sin(yaw) \
                + self._cmd.linear.y * math.cos(yaw)
            self._pose['x'] += vx * dt
            self._pose['y'] += vy * dt
            self._pose['z'] += self._cmd.linear.z * dt
            yaw += self._cmd.angular.z * dt
            self._pose['yaw'] = math.atan2(math.sin(yaw), math.cos(yaw))
            self._pose['q'] = [0.0, 0.0,
                               math.sin(self._pose['yaw'] / 2.0),
                               math.cos(self._pose['yaw'] / 2.0)]

    def _get_pose(self):
        with self._lock:
            return dict(self._pose)

    # ------------------------------------------------------------ sensors
    def _publish_scan(self):
        pose = self._get_pose()
        # raycast from the LiDAR mount offset (matches static_tf: 0.12, 0, 0.06)
        lx = pose['x'] + 0.12 * math.cos(pose['yaw'])
        ly = pose['y'] + 0.12 * math.sin(pose['yaw'])
        # rays are expressed in laser_frame (yaw-aligned with base_link + 0.12 m fwd)
        ranges = raycast(lx, ly, self._scan_angles, self._segments,
                         self._max_range)
        if self._noise > 0:
            ranges = ranges + self._rng.normal(0.0, self._noise,
                                               ranges.shape).astype(np.float32)
            ranges = np.clip(ranges, 0.12, self._max_range)
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = 'laser_frame'
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = 2.0 * math.pi / len(self._scan_angles)
        scan.time_increment = 0.0
        scan.scan_time = 0.1
        scan.range_min = 0.15
        scan.range_max = self._max_range
        scan.ranges = [float(r) for r in ranges]
        self._scan_pub.publish(scan)

    def _publish_odom(self):
        pose = self._get_pose()
        # slow random-walk drift on top of the truth (mimics VIO drift)
        self._drift += self._rng.normal(0.0, self._drift_rate, 2)
        noise = self._rng.normal(0.0, self._odom_noise, 2)

        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = pose['x'] + noise[0] + self._drift[0]
        odom.pose.pose.position.y = pose['y'] + noise[1] + self._drift[1]
        odom.pose.pose.position.z = pose['z']
        q = pose['q']
        odom.pose.pose.orientation.x = q[0]
        odom.pose.pose.orientation.y = q[1]
        odom.pose.pose.orientation.z = q[2]
        odom.pose.pose.orientation.w = q[3]
        for i in range(3):
            odom.pose.covariance[i * 7] = 0.02
            odom.pose.covariance[(i + 3) * 7] = 0.01
        self._odom_pub.publish(odom)

        gt = PoseStamped()
        gt.header.stamp = odom.header.stamp
        gt.header.frame_id = 'map'
        gt.pose.position.x = pose['x']
        gt.pose.position.y = pose['y']
        gt.pose.position.z = pose['z']
        gt.pose.orientation.x = q[0]
        gt.pose.orientation.y = q[1]
        gt.pose.orientation.z = q[2]
        gt.pose.orientation.w = q[3]
        self._gt_pose_pub.publish(gt)

    def _publish_detections(self):
        pose = self._get_pose()
        yaw = pose['yaw']
        out = Detection3DArray()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'oakd_frame'
        for i, (sx, sy) in enumerate(self._survivors):
            dx, dy = sx - pose['x'], sy - pose['y']
            dist = math.hypot(dx, dy)
            if dist > self._det_range:
                continue
            bearing = math.atan2(dy, dx) - yaw
            bearing = math.atan2(math.sin(bearing), math.cos(bearing))
            if abs(bearing) > self._hfov / 2.0:
                continue
            if not line_of_sight(pose['x'], pose['y'], sx, sy, self._segments):
                continue
            # detection center in oakd_frame (FLU): x forward, y left
            d3 = Detection3D()
            d3.header = out.header
            hyp = ObjectHypothesisWithPose()
            if hasattr(hyp.hypothesis, 'class_id'):
                hyp.hypothesis.class_id = self._ids[i] if i < len(self._ids) \
                    else f'S?{i}'
            if hasattr(hyp.hypothesis, 'score'):
                hyp.hypothesis.score = float(self._rng.uniform(0.72, 0.96))
            cx = dist * math.cos(bearing)
            cy = dist * math.sin(bearing)
            hyp.pose.pose.position.x = cx
            hyp.pose.pose.position.y = cy
            hyp.pose.pose.position.z = -1.2          # survivor torso below camera
            d3.results.append(hyp)
            d3.bbox.center.position.x = cx
            d3.bbox.center.position.y = cy
            d3.bbox.center.position.z = -1.2
            d3.bbox.size.x = 0.6
            d3.bbox.size.y = 0.6
            d3.bbox.size.z = 1.8
            out.detections.append(d3)
        if out.detections:
            self._det_pub.publish(out)

    def _publish_image(self):
        """Synthetic top-down camera view (served as MJPEG by oakd_bridge)."""
        pose = self._get_pose()
        canvas = 480
        img = np.zeros((canvas, canvas, 3), dtype=np.uint8)
        img[:] = (28, 26, 24)
        scale = canvas / (self._size + 2.0)

        def to_px(x, y):
            return (int((x + self._size / 2.0 + 1.0) * scale),
                    int(canvas - (y + self._size / 2.0 + 1.0) * scale))

        for (x1, y1, x2, y2) in self._segments:
            cv2.line(img, to_px(x1, y1), to_px(x2, y2), (150, 130, 110), 3)

        for i, (sx, sy) in enumerate(self._survivors):
            sid = self._ids[i] if i < len(self._ids) else f'S{i}'
            dx, dy = sx - pose['x'], sy - pose['y']
            dist = math.hypot(dx, dy)
            bearing = math.atan2(dy, dx) - pose['yaw']
            bearing = math.atan2(math.sin(bearing), math.cos(bearing))
            visible = (dist <= self._det_range and abs(bearing) <= self._hfov / 2
                       and line_of_sight(pose['x'], pose['y'], sx, sy,
                                         self._segments))
            color = (0, 220, 90) if visible else (60, 60, 200)
            cv2.circle(img, to_px(sx, sy), 8, color, -1)
            cv2.putText(img, sid, (to_px(sx, sy)[0] + 8, to_px(sx, sy)[1] - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)

        # drone + FOV wedge
        px, py = to_px(pose['x'], pose['y'])
        yaw = pose['yaw']
        for s in np.linspace(-self._hfov / 2, self._hfov / 2, 12):
            ex, ey = pose['x'] + 3.0 * math.cos(yaw + s), \
                pose['y'] + 3.0 * math.sin(yaw + s)
            cv2.line(img, (px, py), to_px(ex, ey), (70, 70, 70), 1)
        tip = (px + int(14 * math.cos(yaw)), py - int(14 * math.sin(yaw)))
        cv2.circle(img, (px, py), 6, (0, 200, 255), -1)
        cv2.line(img, (px, py), tip, (0, 200, 255), 2)

        cv2.rectangle(img, (0, 0), (canvas, 30), (10, 10, 10), -1)
        cv2.putText(img, f'AIRMOUSE SITL MIMIC - TOP-DOWN GT VIEW  '
                         f'seed={self._seed}', (8, 21),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.52, (240, 240, 240), 1,
                    cv2.LINE_AA)
        cv2.putText(img, f'pose=({pose["x"]:+.2f},{pose["y"]:+.2f}) '
                         f'yaw={math.degrees(yaw):+.0f}deg',
                    (8, canvas - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (200, 200, 200), 1, cv2.LINE_AA)

        from sensor_msgs.msg import Image
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'oakd_frame'
        msg.height, msg.width, _ = img.shape
        msg.encoding = 'bgr8'
        msg.step = msg.width * 3
        msg.data = np.ascontiguousarray(img).tobytes()
        self._img_pub.publish(msg)

    def _publish_flow_tof(self):
        """Mimic a Holybro H-Flow: OPTICAL_FLOW + downward DISTANCE_SENSOR.

        Sent as MAVLink on the sim-pose link so mavproxy fans it out to
        ArduPilot SITL (fuse with FLOW_TYPE=5/10) and to the ROXX GCS native
        telemetry (flow gauge + ToF readout). Standalone mode publishes the
        ROS topics directly instead.
        """
        pose = self._get_pose()
        now = time.monotonic()
        prev = self._last_flow_pose
        self._last_flow_pose = (pose['x'], pose['y'], pose['yaw'], now)

        # ToF: true height above the floor (H-Flow spec: 0.08 - 30 m)
        tof_m = max(0.08, min(30.0, pose['z'] + float(
            self._rng.normal(0.0, 0.01))))
        # Flow: body-frame horizontal velocity (m/s), quality decays with height
        v_fwd = v_left = 0.0
        if prev is not None:
            dt = max(1e-3, now - prev[3])
            vx = (pose['x'] - prev[0]) / dt
            vy = (pose['y'] - prev[1]) / dt
            cy, sy = math.cos(pose['yaw']), math.sin(pose['yaw'])
            v_fwd = vx * cy + vy * sy
            v_left = -vx * sy + vy * cy
        quality = int(max(0, min(255, 255 - pose['z'] * 25)))

        if self._mav is not None:
            try:
                self._mav.mav.distance_sensor_send(
                    int(now * 1000) & 0xFFFFFFFF,
                    8, 3000, int(tof_m * 100),   # min/max/current [cm]
                    1, 0, 25, 255)               # IR, id0, DOWN, cov unknown
                self._mav.mav.optical_flow_send(
                    int(now * 1e6) & 0xFFFFFFFFFFFFFFFF,
                    0, 0, 0,                     # sensor_id, raw flow (rad)
                    float(v_fwd), float(v_left), # flow-compensated velocity m/s
                    quality, tof_m)
            except Exception:
                pass
        elif self._flow_pub_ros is not None:
            import json as _json
            flow = String()
            flow.data = _json.dumps({
                'quality': quality, 'flow_x': 0, 'flow_y': 0,
                'flow_comp_m_x': round(v_fwd, 3),
                'flow_comp_m_y': round(v_left, 3),
                'ground_distance_m': round(tof_m, 3)})
            self._flow_pub_ros.publish(flow)
            from sensor_msgs.msg import Range as _Range
            rng = _Range()
            rng.header.stamp = self.get_clock().now().to_msg()
            rng.header.frame_id = 'rangefinder_down'
            rng.radiation_type = _Range.INFRARED
            rng.field_of_view = 0.06
            rng.min_range = 0.08
            rng.max_range = 30.0
            rng.range = tof_m
            self._rng_pub_ros.publish(rng)

    def _publish_gt_survivors(self):
        msg = String()
        msg.data = json.dumps({
            'survivors': [
                {'id': self._ids[i] if i < len(self._ids) else f'S?{i}',
                 'x': round(p[0], 3), 'y': round(p[1], 3)}
                for i, p in enumerate(self._survivors)]
        })
        self._gt_surv_pub.publish(msg)

    def _publish_ground_truth_map(self):
        res = 0.05
        n = int(self._size / res) + 40
        grid = np.zeros((n, n), dtype=np.int8)
        thick = max(1, int(round(float(self.get_parameter('wall_thickness_m').value)
                                 / res)))
        for (x1, y1, x2, y2) in self._segments:
            p1 = (int((x1 + self._size / 2.0 + 1.0) / res),
                  int((y1 + self._size / 2.0 + 1.0) / res))
            p2 = (int((x2 + self._size / 2.0 + 1.0) / res),
                  int((y2 + self._size / 2.0 + 1.0) / res))
            cv2.line(grid, p1, p2, 100, thick)
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.info.resolution = res
        msg.info.width = n
        msg.info.height = n
        msg.info.origin.position.x = -self._size / 2.0 - 1.0
        msg.info.origin.position.y = -self._size / 2.0 - 1.0
        msg.info.origin.orientation.w = 1.0
        # grid rows are y (row index = y from the origin) -> matches OccupancyGrid
        msg.data = grid.astype(np.int8).flatten().tolist()
        self._gt_map_pub.publish(msg)

    def destroy_node(self):
        self._stop.set()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SimMazeHarness()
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
