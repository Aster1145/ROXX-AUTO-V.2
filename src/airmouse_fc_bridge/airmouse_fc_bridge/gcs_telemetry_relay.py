#!/usr/bin/env python3
"""ROXX GCS telemetry relay for the AirMouse drone.

Broadcasts the situational-awareness feed to the ROXX GCS desktop station over
UDP (5 GHz offline Wi-Fi LAN, TP-Link Archer C6; default port 15000):

* **telemetry datagrams** (``telemetry_rate``, default 5 Hz) — drone pose
  (map frame), mission state, survivor list ``S1``–``S6`` (JSON, from
  ``/survivors``), Spatial-YOLO detection summary and FC status::

      {"type": "telemetry", "t": ..., "pose": {"x","y","z","yaw"},
       "mission_state": ..., "survivors": [...], "detections": [...],
       "fc": {...}}

* **map datagrams** (``map_rate``, default 0.5 Hz) — the slam_toolbox
  occupancy grid as zlib+base64-compressed int8 cells::

      {"type": "map", "width", "height", "resolution",
       "origin": {"x","y","yaw"}, "encoding": "zlib+base64|int8",
       "data": "..."}

MAVLink telemetry for the GCS comes straight from ArduPilot (SITL
``udp:127.0.0.1:14550``; on hardware via mavlink-router — see README.md).
MJPEG video is served by ``oakd_bridge_node.py`` on ``:8080``.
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
from std_msgs.msg import String
from vision_msgs.msg import Detection3DArray


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class GcsTelemetryRelay(Node):

    def __init__(self):
        super().__init__('gcs_telemetry_relay')

        self.declare_parameter('gcs_host', '192.168.0.20')
        self.declare_parameter('gcs_port', 15000)
        self.declare_parameter('telemetry_rate', 5.0)
        self.declare_parameter('map_rate', 0.5)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('pose_topic', '/vio/odom')
        self.declare_parameter('survivors_topic', '/survivors')
        self.declare_parameter('detections_topic', '/detections')
        self.declare_parameter('mission_state_topic', '/mission/state')
        self.declare_parameter('heartbeat_topic', '/fc/heartbeat')

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self._host = str(g('gcs_host'))
        self._port = int(g('gcs_port'))
        self._map_frame = str(g('map_frame'))

        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

        self._map = None
        self._pose = None            # (x, y, z, yaw)
        self._survivors = '[]'
        self._mission_state = '{}'
        self._detections = []
        self._fc = '{}'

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

        self.create_timer(1.0 / float(g('telemetry_rate')), self._tx_telemetry)
        self.create_timer(1.0 / float(g('map_rate')), self._tx_map)
        self.get_logger().info(
            f'GCS relay up -> udp://{self._host}:{self._port} '
            f'(telemetry {g("telemetry_rate")} Hz, map {g("map_rate")} Hz)')

    # ------------------------------------------------------------- handlers
    def _on_map(self, msg: OccupancyGrid):
        self._map = msg

    def _on_pose(self, msg: Odometry):
        self._pose = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                      msg.pose.pose.position.z,
                      yaw_from_quat(msg.pose.pose.orientation))

    def _on_survivors(self, msg: String):
        self._survivors = msg.data

    def _on_mission_state(self, msg: String):
        self._mission_state = msg.data

    def _on_heartbeat(self, msg: String):
        self._fc = msg.data

    def _on_detections(self, msg: Detection3DArray):
        out = []
        for det in msg.detections[:12]:
            label, score = '', 0.0
            for res in det.results:
                hyp = res.hypothesis
                label = str(getattr(hyp, 'class_id', ''))
                score = float(getattr(hyp, 'score', 0.0))
                break
            out.append({
                'label': label,
                'score': round(score, 3),
                'x': round(det.results[0].pose.pose.position.x, 2)
                if det.results else 0.0,
                'y': round(det.results[0].pose.pose.position.y, 2)
                if det.results else 0.0,
                'z': round(det.results[0].pose.pose.position.z, 2)
                if det.results else 0.0,
            })
        self._detections = out

    # ------------------------------------------------------------- transmit
    def _send(self, payload: dict):
        try:
            data = json.dumps(payload).encode('utf-8')
            self._sock.sendto(data, (self._host, self._port))
        except OSError as exc:
            self.get_logger().warning(f'GCS send failed: {exc}',
                                      throttle_duration_sec=10.0)

    def _tx_telemetry(self):
        try:
            survivors = json.loads(self._survivors)
        except (ValueError, TypeError):
            survivors = []
        try:
            mission = json.loads(self._mission_state)
        except (ValueError, TypeError):
            mission = {}
        try:
            fc = json.loads(self._fc)
        except (ValueError, TypeError):
            fc = {}
        pose = None
        if self._pose is not None:
            pose = {'x': round(self._pose[0], 3), 'y': round(self._pose[1], 3),
                    'z': round(self._pose[2], 3),
                    'yaw': round(self._pose[3], 4)}
        self._send({
            'type': 'telemetry',
            't': time.time(),
            'pose': pose,
            'mission_state': mission,
            'survivors': survivors,
            'detections': self._detections,
            'fc': fc,
        })

    def _tx_map(self):
        if self._map is None:
            return
        info = self._map.info
        cells = np.frombuffer(bytes(self._map.data), dtype=np.int8)
        packed = base64.b64encode(zlib.compress(cells.tobytes(), 6))
        self._send({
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
