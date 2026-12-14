#!/usr/bin/env python3
"""Functional tests: ws_lite server + MJPEG handler compatibility with
ROXX GCS V.2. Run: python3 tests/gcs_compat_test.py"""
import base64
import hashlib
import json
import os
import socket
import struct
import sys
import threading
import time
import types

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


stub('rclpy', init=lambda **k: None, ok=lambda: True, shutdown=lambda: None,
     spin=lambda n: None)
stub('rclpy.node', Node=object)
stub('rclpy.qos', qos_profile_sensor_data=None)
stub('geometry_msgs')
stub('geometry_msgs.msg', Twist=_Any, PoseStamped=_Any, TransformStamped=_Any,
     Vector3=_Any)
stub('nav_msgs')
stub('nav_msgs.msg', OccupancyGrid=_Any, Odometry=_Any, Path=_Any)
stub('sensor_msgs')
stub('sensor_msgs.msg', Image=_Any, Imu=_Any, LaserScan=_Any, BatteryState=_Any,
     NavSatFix=_Any, Range=_Any)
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

sys.path.insert(0, os.path.join(ROOT, 'src', 'airmouse_fc_bridge'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'airmouse_perception',
                                'airmouse_perception'))

ok = True


def check(name, cond):
    global ok
    print(('PASS' if cond else 'FAIL'), name)
    ok = ok and cond


# =============================== ws_lite ====================================
from airmouse_fc_bridge.ws_lite import WebSocketServer  # noqa: E402

received = []


def on_message(client, text):
    received.append(text)
    server.send(client, json.dumps({'ack': True, 'echo': text}))


server = WebSocketServer('127.0.0.1', 18765, on_message)
check('ws server starts', server.start())
time.sleep(0.2)

KEY = base64.b64encode(b'airmouse-gcs-test-key!!').decode()
cli = socket.create_connection(('127.0.0.1', 18765), timeout=5)
cli.sendall(
    (f'GET / HTTP/1.1\r\nHost: 127.0.0.1:18765\r\nUpgrade: websocket\r\n'
     f'Connection: Upgrade\r\nSec-WebSocket-Key: {KEY}\r\n'
     f'Sec-WebSocket-Version: 13\r\n\r\n').encode())
resp = b''
while b'\r\n\r\n' not in resp:
    resp += cli.recv(4096)
check('handshake 101', b'101' in resp.split(b'\r\n')[0])
expect_accept = base64.b64encode(
    hashlib.sha1(KEY.encode() + b'258EAFA5-E914-47DA-95CA-C5AB0DC85B11').digest())
check('sec-websocket-accept correct', expect_accept in resp)


def send_masked(payload: bytes):
    mask = b'\x11\x22\x33\x44'
    masked = bytes(payload[i] ^ mask[i % 4] for i in range(len(payload)))
    if len(payload) < 126:
        hdr = bytes([0x81, 0x80 | len(payload)])
    else:
        hdr = bytes([0x81, 0x80 | 126]) + struct.pack('>H', len(payload))
    cli.sendall(hdr + mask + masked)


send_masked(json.dumps({'type': 'MAV_CMD', 'command': 'HOLD', 'params': {},
                        'ts': 1733800000000}).encode())
time.sleep(0.3)
check('command received', len(received) == 1 and
      json.loads(received[0])['command'] == 'HOLD')

hdr = cli.recv(2)
check('echo frame opcode', (hdr[0] & 0x0F) == 0x1)
ln = hdr[1] & 0x7F
body = b''
while len(body) < ln:
    body += cli.recv(ln - len(body))
check('echo body', json.loads(body)['ack'] is True)

send_masked(json.dumps({'op': 'subscribe',
                        'topic': '/airmouse/gcs_telemetry'}).encode())
send_masked(json.dumps({'op': 'publish', 'topic': '/airmouse/gcs_command',
                        'msg': {'data': json.dumps(
                            {'command': 'GOTO',
                             'params': {'x': 1, 'y': 2, 'z': 1.5},
                             'ts': 1})}}).encode())
time.sleep(0.3)
check('rosbridge publish frame parsed',
      any('GOTO' in r for r in received) and
      any(r.startswith('{"op": "publish"') for r in received))

# drain pending echo frames before the broadcast test
cli.settimeout(0.5)
try:
    while True:
        if not cli.recv(4096):
            break
except socket.timeout:
    pass
cli.settimeout(5)

server.broadcast(json.dumps({'pose': {'x': 1.0}, 'mode': 'GUIDED',
                             'flowQuality': 231, 'tofRangeM': 1.52}))
hdr = cli.recv(2)
ln = hdr[1] & 0x7F
body = b''
while len(body) < ln:
    body += cli.recv(ln - len(body))
patch = json.loads(body)
check('broadcast patch', patch['mode'] == 'GUIDED')
check('flow fields in patch', patch.get('flowQuality') == 231 and
      patch.get('tofRangeM') == 1.52)
check('client count', server.client_count() == 1)

server.broadcast(json.dumps({'statusText': 'x' * 300}))
hdr = cli.recv(2)
ln = hdr[1] & 0x7F
if ln == 126:
    ln = struct.unpack('>H', cli.recv(2))[0]
body = b''
while len(body) < ln:
    body += cli.recv(ln - len(body))
check('extended-length frame', json.loads(body)['statusText'] == 'x' * 300)

cli.close()
time.sleep(0.3)
server.stop()

# =========================== MJPEG query-string =============================
from oakd_bridge_node import MjpegStream  # noqa: E402

import numpy as np  # noqa: E402
import cv2  # noqa: E402


class _Log:
    def info(self, *a, **k):
        pass

    def error(self, *a, **k):
        pass

    def warning(self, *a, **k):
        pass


mjpeg = MjpegStream(18080, 5, _Log())
mjpeg.start()
time.sleep(0.2)
img = np.zeros((24, 32, 3), dtype=np.uint8)
okj, buf = cv2.imencode('.jpg', img)
mjpeg.push(buf.tobytes())

for path in ('/stream?topic=/oak/annotated', '/stream', '/mjpeg'):
    s = socket.create_connection(('127.0.0.1', 18080), timeout=5)
    s.sendall(f'GET {path} HTTP/1.1\r\nHost: x\r\n\r\n'.encode())
    data = b''
    s.settimeout(3)
    try:
        while b'--frame' not in data or len(data) < 200:
            chunk = s.recv(4096)
            if not chunk:
                break
            data += chunk
    except socket.timeout:
        pass
    check(f'MJPEG serves {path!r}',
          b'200' in data.split(b'\r\n')[0] and
          b'multipart/x-mixed-replace' in data and b'--frame' in data)
    s.close()

s = socket.create_connection(('127.0.0.1', 18080), timeout=5)
s.sendall(b'GET /favicon.ico HTTP/1.1\r\nHost: x\r\n\r\n')
data = s.recv(256)
check('favicon 404', b'404' in data.split(b'\r\n')[0])
s.close()
mjpeg.stop()

print()
print('ALL PASS' if ok else 'SOME FAILED')
sys.exit(0 if ok else 1)
