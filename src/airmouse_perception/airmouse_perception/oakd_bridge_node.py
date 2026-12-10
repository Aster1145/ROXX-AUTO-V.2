#!/usr/bin/env python3
"""OAK-D Lite bridge for the AirMouse drone (NIDAR / Team Roxx Air Vehicles).

A single DepthAI host process that owns the OAK-D Lite on the Radxa Dragon
Q6A's USB 3.1 port and publishes:

* ``/oakd/rgb/image_raw``  — ``sensor_msgs/Image`` preview stream
* ``/oakd/depth``          — ``sensor_msgs/Image`` (16UC1) aligned stereo depth
* ``/oakd/imu``            — ``sensor_msgs/Imu`` @ 200 Hz (accel + gyro, FLU)
* ``/detections``          — ``vision_msgs/Detection3DArray`` Spatial-YOLO hits
                             with 3-D coordinates in ``oakd_frame`` (FLU)
* ``/oakd/status``         — ``std_msgs/String`` JSON health/model report
* MJPEG HTTP stream on ``:8080`` for ROXX GCS video

Modes (ROS parameter ``mode``):

* ``hw``   — real DepthAI pipeline (stereo + IMU + SpatialDetectionNetwork).
  If the YOLO ``.blob`` is a placeholder (see ``models/README.md``) or the
  ``depthai`` package is unavailable, degrades gracefully to camera-only /
  sim-relay operation instead of crashing the mission.
* ``sitl`` — simulation relay: consumes the harness's ``/oakd/rgb/image_raw``
  and ``/sim/detections`` (mock Spatial-YOLO), republishes detections on
  ``/detections`` and serves the same MJPEG endpoint, so the GCS and the
  mission FSM behave identically in simulation and on hardware.
"""

import json
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import String
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

try:  # DepthAI is a pip dependency; the node must still start without it.
    import depthai as dai
    DEPTHAI_AVAILABLE = True
except ImportError:
    dai = None
    DEPTHAI_AVAILABLE = False

# DepthAI .blob files start with these magic bytes.
BLOB_MAGIC = b'ADAT'
MIN_BLOB_SIZE = 50_000

# OAK-D camera frame (x right, y down, z forward) -> oakd_frame FLU body.
# x_fwd = z_cam, y_left = -x_cam, z_up = -y_cam
CAM_HFOV = 1.22173  # rad (~70 deg RGB) — used for detection HUD projection


def cam_to_flu(x: float, y: float, z: float):
    return (z, -x, -y)


class MjpegStream:
    """Tiny multipart MJPEG HTTP server fed by the latest encoded frame."""

    class _Handler(BaseHTTPRequestHandler):
        server_version = 'AirMouseMjpeg/1.0'

        def do_GET(self):  # noqa: N802 (http.server API)
            # Accept web_video_server-style URLs used by ROXX GCS V.2, e.g.
            #   http://<drone>:8080/stream?topic=/oak/annotated
            # Query strings are ignored — every GET path serves the MJPEG feed
            # (annotation boxes are baked into the frames by oakd_bridge).
            path = self.path.split('?', 1)[0].split('#', 1)[0]
            if path in ('/favicon.ico',):
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Age', '0')
            self.send_header('Cache-Control', 'no-cache, private')
            self.send_header('Pragma', 'no-cache')
            self.send_header('Content-Type',
                             'multipart/x-mixed-replace; boundary=frame')
            self.end_headers()
            try:
                while not self.server.stopped.is_set():
                    with self.server.jpeg_lock:
                        jpeg = self.server.latest_jpeg
                    if jpeg is not None:
                        self.wfile.write(
                            b'--frame\r\nContent-Type: image/jpeg\r\n'
                            b'Content-Length: ' + str(len(jpeg)).encode() +
                            b'\r\n\r\n' + jpeg + b'\r\n')
                        self.wfile.flush()
                    time.sleep(1.0 / max(1.0, self.server.fps))
            except (BrokenPipeError, ConnectionResetError):
                pass

        def log_message(self, fmt, *args):  # silence default stderr spam
            pass

    def __init__(self, port: int, fps: float, logger):
        self.port = port
        self.fps = fps
        self.latest_jpeg = None
        self.jpeg_lock = threading.Lock()
        self.stopped = threading.Event()
        self._logger = logger
        self._httpd = None
        self._thread = None

    def start(self):
        try:
            self._httpd = ThreadingHTTPServer(('0.0.0.0', self.port), self._Handler)
        except OSError as exc:
            self._logger.error(f'MJPEG server could not bind :{self.port} ({exc}); '
                               f'GCS video will be unavailable')
            return
        # The handler reads these attributes off the server object.
        self._httpd.latest_jpeg = self.latest_jpeg
        self._httpd.jpeg_lock = self.jpeg_lock
        self._httpd.fps = self.fps
        self._httpd.stopped = self.stopped
        self._thread = threading.Thread(target=self._httpd.serve_forever,
                                        name='mjpeg-http', daemon=True)
        self._thread.start()
        self._logger.info(f'MJPEG stream on http://0.0.0.0:{self.port} '
                          f'(paths: / , /stream)')

    def push(self, jpeg_bytes: bytes):
        with self.jpeg_lock:
            self.latest_jpeg = jpeg_bytes
            if self._httpd is not None:
                self._httpd.latest_jpeg = jpeg_bytes

    def stop(self):
        self.stopped.set()
        if self._httpd is not None:
            self._httpd.shutdown()
            self._httpd.server_close()


def numpy_to_image_msg(array: np.ndarray, frame_id: str, stamp, encoding: str):
    """Convert a numpy array to sensor_msgs/Image without cv_bridge."""
    msg = Image()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    if array.ndim == 2:
        msg.height, msg.width = array.shape
        msg.step = msg.width * array.dtype.itemsize
    else:
        msg.height, msg.width, _ = array.shape
        msg.step = msg.width * 3
    msg.encoding = encoding
    msg.is_bigendian = 0
    msg.data = np.ascontiguousarray(array).tobytes()
    return msg


def _set_hypothesis(hyp, label: str, score: float):
    """vision_msgs ObjectHypothesis field names changed across ROS 2 distros."""
    if hasattr(hyp, 'class_id'):
        hyp.class_id = str(label)
    elif hasattr(hyp, 'id'):
        hyp.id = 0
    if hasattr(hyp, 'score'):
        hyp.score = float(score)


class OakdBridge(Node):

    def __init__(self):
        super().__init__('oakd_bridge')

        self.declare_parameter('mode', 'hw')
        self.declare_parameter('model_path', 'models/soldier_yolov8n.blob')
        self.declare_parameter('model_confidence', 0.55)
        self.declare_parameter('model_iou', 0.45)
        self.declare_parameter('labels', ['survivor'])
        self.declare_parameter('rgb_width', 640)
        self.declare_parameter('rgb_height', 400)
        self.declare_parameter('rgb_fps', 20)
        self.declare_parameter('imu_rate', 200)
        self.declare_parameter('mjpeg_port', 8080)
        self.declare_parameter('mjpeg_fps', 15)
        self.declare_parameter('depth_publish', True)
        self.declare_parameter('depth_fps', 5)

        p = self._p = lambda name: self.get_parameter(name).value  # noqa: E731
        self._mode = str(p('mode')).lower()
        self._labels = [str(x) for x in p('labels')]
        self._conf = float(p('model_confidence'))
        self._iou = float(p('model_iou'))
        self._rgb_size = (int(p('rgb_width')), int(p('rgb_height')))
        self._rgb_fps = float(p('rgb_fps'))
        self._imu_rate = float(p('imu_rate'))
        self._mjpeg_fps = float(p('mjpeg_fps'))
        self._depth_publish = bool(p('depth_publish'))
        self._depth_fps = float(p('depth_fps'))
        self._model_path = self._resolve_model_path(str(p('model_path')))

        # ---- publishers -----------------------------------------------------
        self._image_pub = self.create_publisher(Image, '/oakd/rgb/image_raw', 10)
        self._depth_pub = self.create_publisher(Image, '/oakd/depth', 2)
        self._imu_pub = self.create_publisher(Imu, '/oakd/imu',
                                              qos_profile_sensor_data)
        self._det_pub = self.create_publisher(Detection3DArray, '/detections', 10)
        self._status_pub = self.create_publisher(String, '/oakd/status', 10)

        # ---- MJPEG ----------------------------------------------------------
        self._mjpeg = MjpegStream(int(p('mjpeg_port')), self._mjpeg_fps,
                                  self.get_logger())
        self._mjpeg.start()

        # ---- runtime state --------------------------------------------------
        self._stop = threading.Event()
        self._model_loaded = False
        self._run_mode = 'starting'
        self._det_hud = []          # [(label, conf, depth_m, u_norm, v_norm)]
        self._stats = {'frames': 0, 'imu': 0, 'detections': 0, 'errors': 0}
        self._stats_lock = threading.Lock()

        if self._mode == 'sitl':
            self._enter_sim_relay('mode=sitl')
        elif not DEPTHAI_AVAILABLE:
            self.get_logger().warning(
                'depthai package not available — falling back to sim-relay mode. '
                'Install it with: pip3 install depthai')
            self._enter_sim_relay('no-depthai')
        else:
            self._device_thread = threading.Thread(target=self._run_depthai,
                                                   name='oakd-depthai', daemon=True)
            self._device_thread.start()

        self._status_timer = self.create_timer(1.0, self._publish_status)
        self.get_logger().info(
            f'oakd_bridge up (mode={self._mode}, model={self._model_path}, '
            f'labels={self._labels})')

    # ------------------------------------------------------------------ utils
    def _resolve_model_path(self, path: str) -> str:
        path = os.path.expanduser(path)
        candidates = [path]
        if not os.path.isabs(path):
            candidates.append(os.path.join(os.getcwd(), path))
            here = os.path.dirname(os.path.abspath(__file__))
            for up in range(4):
                here = os.path.dirname(here)
                candidates.append(os.path.join(here, path))
        for cand in candidates:
            if os.path.isfile(cand):
                return cand
        return path

    def _model_is_valid(self) -> bool:
        """A real DepthAI blob starts with 'ADAT' and is >50 KB (see models/README.md)."""
        try:
            size = os.path.getsize(self._model_path)
            with open(self._model_path, 'rb') as fh:
                magic = fh.read(4)
            return magic == BLOB_MAGIC and size >= MIN_BLOB_SIZE
        except OSError:
            return False

    def _publish_status(self):
        msg = String()
        msg.data = json.dumps({
            'mode': self._mode,
            'run_mode': self._run_mode,
            'model_path': self._model_path,
            'model_loaded': self._model_loaded,
            'mjpeg_port': self._mjpeg.port,
            'stats': dict(self._stats),
        })
        self._status_pub.publish(msg)

    def _bump(self, key: str, n: int = 1):
        with self._stats_lock:
            self._stats[key] = self._stats.get(key, 0) + n

    def _encode_and_stream(self, frame_bgr: np.ndarray):
        import cv2
        frame = frame_bgr
        hud = list(self._det_hud)
        if hud:
            h, w = frame.shape[:2]
            fx = w / (2.0 * math.tan(CAM_HFOV / 2.0))   # px focal (square px)
            for (label, conf, depth, u, v) in hud:
                px, py = int(u * w), int(v * h)
                bw = max(12, int(0.6 / max(depth, 0.3) * fx))
                bh = max(20, int(1.8 / max(depth, 0.3) * fx))
                color = (0, 220, 255)
                cv2.rectangle(frame, (px - bw // 2, py - bh // 2),
                              (px + bw // 2, py + bh // 2), color, 2)
                cv2.putText(frame, f'{label} {conf:.2f} {depth:.1f}m',
                            (px - bw // 2, max(12, py - bh // 2 - 6)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1,
                            cv2.LINE_AA)
        cv2.putText(frame, '/oak/annotated', (8, frame.shape[0] - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (160, 160, 160), 1,
                    cv2.LINE_AA)
        ok, buf = cv2.imencode('.jpg', frame,
                               [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        if ok:
            self._mjpeg.push(buf.tobytes())

    # ------------------------------------------------------------- sim relay
    def _enter_sim_relay(self, reason: str):
        self._run_mode = f'sim-relay({reason})'
        self.get_logger().info(f'running as detection/MJPEG relay ({reason})')
        self._sim_image_sub = self.create_subscription(
            Image, '/oakd/rgb/image_raw', self._on_sim_image, 10)
        self._sim_det_sub = self.create_subscription(
            Detection3DArray, '/sim/detections', self._on_sim_detections, 10)

    def _on_sim_image(self, msg: Image):
        self._bump('frames')
        frame = self._image_msg_to_numpy(msg)
        if frame is not None:
            self._encode_and_stream(frame)

    @staticmethod
    def _project_hud(x_fwd: float, y_left: float, z_up: float):
        """oakd_frame (FLU) point -> normalized image coords (u right, v down)."""
        depth = max(x_fwd, 0.2)
        ku = 1.0 / (2.0 * math.tan(CAM_HFOV / 2.0))
        aspect = 1.6  # 640x400 preview
        kv = 1.0 / (2.0 * math.tan(2.0 * math.atan(math.tan(CAM_HFOV / 2.0)
                                                   * aspect) / 2.0))
        u = 0.5 - (y_left / depth) * ku
        v = 0.5 - (z_up / depth) * kv
        return max(0.02, min(0.98, u)), max(0.02, min(0.98, v)), depth

    def _on_sim_detections(self, msg: Detection3DArray):
        self._bump('detections', len(msg.detections))
        hud = []
        for det in msg.detections:
            if not det.results:
                continue
            res = det.results[0]
            label = str(getattr(res.hypothesis, 'class_id', 'Target'))
            conf = float(getattr(res.hypothesis, 'score', 0.0))
            u, v, depth = self._project_hud(res.pose.pose.position.x,
                                            res.pose.pose.position.y,
                                            res.pose.pose.position.z)
            hud.append((label, conf, depth, u, v))
        self._det_hud = hud
        out = Detection3DArray()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'oakd_frame'
        out.detections = msg.detections
        self._det_pub.publish(out)

    @staticmethod
    def _image_msg_to_numpy(msg: Image):
        try:
            arr = np.frombuffer(msg.data, dtype=np.uint8)
            if msg.encoding in ('rgb8', 'bgr8'):
                arr = arr.reshape(msg.height, msg.width, 3)
                if msg.encoding == 'rgb8':
                    import cv2
                    arr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
                return arr
            if msg.encoding in ('mono8', '8UC1'):
                import cv2
                return cv2.cvtColor(arr.reshape(msg.height, msg.width),
                                    cv2.COLOR_GRAY2BGR)
        except (ValueError, RuntimeError):
            return None
        return None

    # ---------------------------------------------------------- depthai loop
    def _run_depthai(self):
        try:
            self._build_and_run_pipeline()
        except Exception as exc:  # keep the mission stack alive on HW faults
            self._bump('errors')
            self.get_logger().error(f'DepthAI pipeline failed: {exc}')
            self.get_logger().warning('degrading to sim-relay mode '
                                      '(no detections from the OAK-D Lite)')
            self._enter_sim_relay('depthai-fault')

    def _build_and_run_pipeline(self):
        use_nn = self._model_is_valid()
        self._model_loaded = use_nn
        if not use_nn:
            self.get_logger().warning(
                f'model at {self._model_path} is missing or a placeholder '
                f'(expected magic {BLOB_MAGIC!r}) — camera-only mode: '
                f'stereo + IMU + MJPEG, Spatial-YOLO disabled. '
                f'See models/README.md to install a real .blob')

        pipeline = dai.Pipeline()
        pipeline.setXLinkChunkSize(0)

        # ---- RGB camera (preview doubles as the MJPEG + YOLO input) --------
        cam = pipeline.create(dai.node.ColorCamera)
        cam.setBoardSocket(dai.CameraBoardSocket.CAM_A)
        cam.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
        cam.setPreviewSize(self._rgb_size[0], self._rgb_size[1])
        cam.setInterleaved(False)
        cam.setColorOrder(dai.ColorCameraProperties.ColorOrder.BGR)
        cam.setFps(self._rgb_fps)

        # ---- stereo depth (aligned to RGB) ---------------------------------
        mono_l = pipeline.create(dai.node.MonoCamera)
        mono_r = pipeline.create(dai.node.MonoCamera)
        for mono in (mono_l, mono_r):
            mono.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
            mono.setFps(self._rgb_fps)
        mono_l.setBoardSocket(dai.CameraBoardSocket.CAM_B)
        mono_r.setBoardSocket(dai.CameraBoardSocket.CAM_C)
        stereo = pipeline.create(dai.node.StereoDepth)
        stereo.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.HIGH_ACCURACY)
        stereo.setDepthAlign(dai.CameraBoardSocket.CAM_A)
        stereo.setOutputSize(self._rgb_size[0], self._rgb_size[1])
        mono_l.out.link(stereo.left)
        mono_r.out.link(stereo.right)

        # ---- IMU (accel + gyro @ 200 Hz) -----------------------------------
        imu = pipeline.create(dai.node.IMU)
        imu.enableIMUSensor(dai.IMUSensor.ACCELEROMETER, self._imu_rate)
        imu.enableIMUSensor(dai.IMUSensor.GYROSCOPE_CALIBURATED, self._imu_rate)
        imu.setBatchReportThreshold(1)
        imu.setMaxBatchReports(10)

        # ---- Spatial YOLO ---------------------------------------------------
        xout_nn = None
        if use_nn:
            try:
                nn = pipeline.create(dai.node.YoloSpatialDetectionNetwork)
                nn.setConfidenceThreshold(self._conf)
                nn.setNumClasses(max(1, len(self._labels)))
                nn.setCoordinateSize(4)
                nn.setAnchors(np.array([10, 13, 16, 30, 33, 23]))
                nn.setAnchorMasks({'side26': np.array([1, 2, 3]),
                                   'side13': np.array([3, 4, 5])})
                nn.setIouThreshold(self._iou)
                nn.setSpatialCalculationAlgorithm(
                    dai.SpatialLocationCalculatorAlgorithm.MEDIAN)
                nn.setDepthLowerThreshold(150)     # mm
                nn.setDepthUpperThreshold(12000)
                nn.setBoundingBoxScaleFactor(0.5)
                nn.setDepthPassthrough(False)
                nn.input.setBlocking(False)
                cam.preview.link(nn.input)
                stereo.depth.link(nn.inputDepth)
                xout_nn = pipeline.create(dai.node.XLinkOut)
                xout_nn.setStreamName('detections')
                nn.out.link(xout_nn.input)
            except Exception as exc:
                self.get_logger().warning(
                    f'SpatialDetectionNetwork could not be configured ({exc}); '
                    f'continuing camera-only')
                self._model_loaded = False
                use_nn = False

        xout_rgb = pipeline.create(dai.node.XLinkOut)
        xout_rgb.setStreamName('rgb')
        cam.video.link(xout_rgb.input)      # full-res video stream for MJPEG/GCS

        xout_prev = pipeline.create(dai.node.XLinkOut)
        xout_prev.setStreamName('preview')
        cam.preview.link(xout_prev.input)

        xout_depth = pipeline.create(dai.node.XLinkOut)
        xout_depth.setStreamName('depth')
        stereo.depth.link(xout_depth.input)

        xout_imu = pipeline.create(dai.node.XLinkOut)
        xout_imu.setStreamName('imu')
        imu.out.link(xout_imu.input)

        self.get_logger().info('opening OAK-D Lite (DepthAI device)...')
        with dai.Device(pipeline) as device:
            q_rgb = device.getOutputQueue('rgb', maxSize=4, blocking=False)
            q_prev = device.getOutputQueue('preview', maxSize=4, blocking=False)
            q_depth = device.getOutputQueue('depth', maxSize=2, blocking=False)
            q_imu = device.getOutputQueue('imu', maxSize=50, blocking=False)
            q_nn = (device.getOutputQueue('detections', maxSize=4, blocking=False)
                    if use_nn else None)
            self.get_logger().info('OAK-D Lite streaming')
            last_depth = 0.0
            while rclpy.ok() and not self._stop.is_set():
                now = time.monotonic()
                # MJPEG + image topic from the preview stream
                prev_in = q_prev.tryGet()
                if prev_in is not None:
                    frame = prev_in.getCvFrame()
                    self._bump('frames')
                    self._image_pub.publish(numpy_to_image_msg(
                        frame, 'oakd_frame', self.get_clock().now().to_msg(),
                        'bgr8'))
                    self._encode_and_stream(frame)
                elif q_rgb.has():
                    video_in = q_rgb.get()
                    self._encode_and_stream(video_in.getCvFrame())

                # depth (throttled)
                if self._depth_publish and now - last_depth > 1.0 / self._depth_fps:
                    depth_in = q_depth.tryGet()
                    if depth_in is not None:
                        last_depth = now
                        depth = depth_in.getFrame()
                        self._depth_pub.publish(numpy_to_image_msg(
                            depth, 'oakd_frame',
                            self.get_clock().now().to_msg(), '16UC1'))

                # IMU batches
                imu_in = q_imu.tryGet()
                if imu_in is not None:
                    for packet in imu_in.packets:
                        self._publish_imu_packet(packet)

                # Spatial-YOLO detections
                if q_nn is not None:
                    nn_in = q_nn.tryGet()
                    if nn_in is not None:
                        self._publish_detections(nn_in)

    def _publish_imu_packet(self, packet):
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'oakd_frame'
        try:
            acc = packet.acceleration          # m/s^2, camera frame
            gyr = packet.gyroscope             # rad/s, camera frame
        except AttributeError:
            acc = packet.acceleroRaw
            gyr = packet.gyroRaw
        ax, ay, az = cam_to_flu(acc.x, acc.y, acc.z)
        gx, gy, gz = cam_to_flu(gyr.x, gyr.y, gyr.z)
        msg.linear_acceleration.x = float(ax)
        msg.linear_acceleration.y = float(ay)
        msg.linear_acceleration.z = float(az)
        msg.angular_velocity.x = float(gx)
        msg.angular_velocity.y = float(gy)
        msg.angular_velocity.z = float(gz)
        msg.orientation_covariance[0] = -1.0   # orientation provided by VIO
        self._imu_pub.publish(msg)
        self._bump('imu')

    def _publish_detections(self, nn_in):
        stamp = self.get_clock().now().to_msg()
        out = Detection3DArray()
        out.header.stamp = stamp
        out.header.frame_id = 'oakd_frame'
        hud = []
        for det in nn_in.detections:
            x, y, z = cam_to_flu(det.spatialCoordinates.x / 1000.0,
                                 det.spatialCoordinates.y / 1000.0,
                                 det.spatialCoordinates.z / 1000.0)
            label_idx = int(det.label)
            label = (self._labels[label_idx]
                     if 0 <= label_idx < len(self._labels) else str(det.label))
            u, v, depth = self._project_hud(x, y, z)
            hud.append((label, float(det.confidence), depth, u, v))
            d3 = Detection3D()
            d3.header.stamp = stamp
            d3.header.frame_id = 'oakd_frame'
            hyp = ObjectHypothesisWithPose()
            _set_hypothesis(hyp.hypothesis, label, det.confidence)
            hyp.pose.pose.position.x = float(x)
            hyp.pose.pose.position.y = float(y)
            hyp.pose.pose.position.z = float(z)
            d3.results.append(hyp)
            d3.bbox.center.position.x = float(x)
            d3.bbox.center.position.y = float(y)
            d3.bbox.center.position.z = float(z)
            d3.bbox.size = Vector3(x=0.6, y=0.6, z=1.8)
            out.detections.append(d3)
        self._det_hud = hud
        if out.detections:
            self._bump('detections', len(out.detections))
            self._det_pub.publish(out)

    # -------------------------------------------------------------- teardown
    def destroy_node(self):
        self._stop.set()
        self._mjpeg.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = OakdBridge()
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
