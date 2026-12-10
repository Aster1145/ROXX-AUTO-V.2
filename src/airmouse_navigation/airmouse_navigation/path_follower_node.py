#!/usr/bin/env python3
"""Pure-pursuit path follower for the AirMouse drone.

Follows ``nav_msgs/Path`` plans (from ``wfd_astar_planner``) and generates
velocity + yaw-rate setpoints for the ArduPilot GUIDED controller via
``mavlink_bridge_node.py``:

* ``/cmd_vel`` (``geometry_msgs/Twist``) — **body frame** (x forward, y left,
  z up) linear velocity + ``angular.z`` yaw rate [rad/s]. The bridge rotates
  these into MAVLink ``SET_POSITION_TARGET_LOCAL_NED`` local-NED velocity
  commands at 20 Hz.
* ``/follower/reached`` (``std_msgs/Bool``) — set when the path end is within
  ``goal_tolerance`` (used by the mission FSM for state transitions).

Pure-pursuit details: the lookahead point scales with speed
(``lookahead_time``) and is clamped to ``[v_min * lookahead_time, lookahead]``;
curvature-limited speed ``v <= sqrt(a_lat / |k|)`` keeps lateral acceleration
inside ``a_lat``; yaw tracks the lookahead bearing with a proportional law
clamped to ``yaw_rate_max``. Speed tapers inside ``slow_radius`` of the final
waypoint. The follower is gated by ``/follower/enable`` and publishes a zero
velocity once when disabled (the bridge additionally watchdogs stale commands).
"""

import math
import threading

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class PathFollower(Node):

    def __init__(self):
        super().__init__('path_follower')

        self.declare_parameter('path_topic', '/planned_path')
        self.declare_parameter('odom_topic', '/vio/odom')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('enable_topic', '/follower/enable')
        self.declare_parameter('lookahead', 0.7)
        self.declare_parameter('lookahead_time', 1.2)
        self.declare_parameter('v_max', 0.7)
        self.declare_parameter('v_min', 0.15)
        self.declare_parameter('a_lat', 0.8)
        self.declare_parameter('yaw_rate_max', 1.2)
        self.declare_parameter('kp_yaw', 1.8)
        self.declare_parameter('goal_tolerance', 0.35)
        self.declare_parameter('slow_radius', 1.2)
        self.declare_parameter('rate', 20.0)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self._lookahead = float(g('lookahead'))
        self._lookahead_time = float(g('lookahead_time'))
        self._v_max = float(g('v_max'))
        self._v_min = float(g('v_min'))
        self._a_lat = float(g('a_lat'))
        self._yaw_rate_max = float(g('yaw_rate_max'))
        self._kp_yaw = float(g('kp_yaw'))
        self._goal_tol = float(g('goal_tolerance'))
        self._slow_r = float(g('slow_radius'))

        self._lock = threading.Lock()
        self._waypoints = None       # np.ndarray (N, 2) in the odom/plan frame
        self._pose = None            # (x, y, yaw)
        self._enabled = False
        self._reached = True

        self._cmd_pub = self.create_publisher(Twist, str(g('cmd_vel_topic')), 10)
        self._reached_pub = self.create_publisher(Bool, '/follower/reached', 10)

        self.create_subscription(Path, str(g('path_topic')), self._on_path, 10)
        self.create_subscription(Odometry, str(g('odom_topic')), self._on_pose, 10)
        self.create_subscription(Bool, str(g('enable_topic')), self._on_enable, 10)

        self.create_timer(1.0 / float(g('rate')), self._tick)
        self.create_timer(0.5, self._publish_reached)
        self.get_logger().info('pure-pursuit path follower up')

    # -------------------------------------------------------------- inputs
    def _on_path(self, msg: Path):
        wps = np.array([[ps.pose.position.x, ps.pose.position.y]
                        for ps in msg.poses], dtype=float)
        with self._lock:
            self._waypoints = wps if len(wps) >= 2 else None
            if self._waypoints is not None and self._reached:
                self._reached = False   # a new plan re-arms the follower

    def _on_pose(self, msg: Odometry):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self._lock:
            self._pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def _on_enable(self, msg: Bool):
        self._enabled = bool(msg.data)
        self.get_logger().info(f'follower {"enabled" if self._enabled else "disabled"}')
        if not self._enabled:
            self._stop()

    # -------------------------------------------------------------- outputs
    def _publish_reached(self):
        with self._lock:
            reached = self._reached
        self._reached_pub.publish(Bool(data=reached))

    def _stop(self):
        self._cmd_pub.publish(Twist())

    # -------------------------------------------------------------- control
    def _tick(self):
        with self._lock:
            if not self._enabled or self._reached or self._waypoints is None \
                    or self._pose is None:
                return
            wps = self._waypoints
            x, y, yaw = self._pose

        # --- progress along the path: nearest segment + projection ----------
        d2 = np.sum((wps - np.array([x, y])) ** 2, axis=1)
        seg = int(np.argmin(d2))
        # lookahead arc length along the polyline from the projection point
        goal_x, goal_y = wps[-1]
        dist_goal = math.hypot(goal_x - x, goal_y - y)

        if dist_goal < self._goal_tol:
            with self._lock:
                self._reached = True
            self._stop()
            self.get_logger().info('path end reached')
            return

        # --- pick lookahead point ------------------------------------------
        Ld = min(self._lookahead,
                 max(self._v_min * self._lookahead_time,
                     self._v_max * self._lookahead_time))
        # walk forward along the polyline until arc distance >= Ld
        acc = 0.0
        lx, ly = goal_x, goal_y
        for i in range(seg, len(wps) - 1):
            ax, ay = wps[i]
            bx, by = wps[i + 1]
            seg_len = math.hypot(bx - ax, by - ay)
            if acc + seg_len >= Ld:
                t = (Ld - acc) / max(seg_len, 1e-6)
                lx, ly = ax + (bx - ax) * t, ay + (by - ay) * t
                break
            acc += seg_len

        # --- pure pursuit law ----------------------------------------------
        dx, dy = lx - x, ly - y
        dist = math.hypot(dx, dy)
        if dist < 1e-3:
            return
        bearing = math.atan2(dy, dx)
        alpha = wrap_angle(bearing - yaw)
        # curvature of the pursuit circle: k = 2 sin(alpha) / Ld
        kappa = 2.0 * math.sin(alpha) / max(dist, 0.05)

        v = self._v_max
        if abs(kappa) > 1e-4:
            v = min(v, math.sqrt(self._a_lat / abs(kappa)))
        # taper near the goal
        if dist_goal < self._slow_r:
            v = min(v, max(self._v_min,
                           self._v_max * dist_goal / self._slow_r))
        v = max(self._v_min, min(self._v_max, v))

        # keep moving forward (never reverse mid-pursuit)
        v_forward = v if abs(alpha) < math.pi / 2 else 0.0

        yaw_rate = max(-self._yaw_rate_max,
                       min(self._yaw_rate_max, self._kp_yaw * alpha))

        cmd = Twist()
        cmd.linear.x = float(v_forward)
        cmd.linear.y = 0.0
        cmd.linear.z = 0.0
        cmd.angular.z = float(yaw_rate)
        self._cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = PathFollower()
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
