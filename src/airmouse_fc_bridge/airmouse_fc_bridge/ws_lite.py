"""Minimal RFC 6455 WebSocket server (stdlib-only) for the ROXX GCS bridge.

Implements exactly what the ROXX GCS V.2 desktop app needs from a companion
WebSocket endpoint (default ``ws://192.168.0.10:8765``):

* HTTP Upgrade handshake (``Sec-WebSocket-Accept`` per RFC 6455 §4.2.2)
* text frames from client (masked, incl. 16/64-bit lengths) -> ``on_message``
* text frames to clients (unmasked) via ``send``/``broadcast``
* ping/pong keep-alive and clean close handling

Deliberately dependency-free so the Radxa Q6A image needs nothing beyond
what the workspace already installs (pymavlink/depthai). Not a general
purpose library: one process, a handful of GCS clients, small JSON messages.
"""

import base64
import hashlib
import socket
import struct
import threading

_WS_GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'

OP_CONT, OP_TEXT, OP_BIN, OP_CLOSE, OP_PING, OP_PONG = 0x0, 0x1, 0x2, 0x8, 0x9, 0xA


class _Client:
    def __init__(self, sock: socket.socket, addr):
        self.sock = sock
        self.addr = addr
        self.send_lock = threading.Lock()
        self.alive = True


class WebSocketServer:
    """Threaded WebSocket text-message server."""

    def __init__(self, host: str, port: int, on_message, logger=None):
        self.host = host
        self.port = port
        self.on_message = on_message          # fn(client, text)
        self.logger = logger
        self._server_sock = None
        self._clients = set()
        self._clients_lock = threading.Lock()
        self._stop = threading.Event()
        self._accept_thread = None

    # ------------------------------------------------------------- lifecycle
    def start(self):
        try:
            self._server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self._server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self._server_sock.bind((self.host, self.port))
            self._server_sock.listen(8)
            self._server_sock.settimeout(1.0)
        except OSError as exc:
            if self.logger:
                self.logger.error(f'WS server cannot bind {self.host}:{self.port} '
                                  f'({exc}) — GCS bridge link unavailable')
            self._server_sock = None
            return False
        self._accept_thread = threading.Thread(target=self._accept_loop,
                                               name='ws-accept', daemon=True)
        self._accept_thread.start()
        if self.logger:
            self.logger.info(f'GCS WebSocket bridge on ws://{self.host}:{self.port}')
        return True

    def stop(self):
        self._stop.set()
        with self._clients_lock:
            clients = list(self._clients)
        for client in clients:
            self._close_client(client)
        if self._server_sock is not None:
            try:
                self._server_sock.close()
            except OSError:
                pass

    def client_count(self) -> int:
        with self._clients_lock:
            return len(self._clients)

    # ------------------------------------------------------------- accept
    def _accept_loop(self):
        while not self._stop.is_set():
            try:
                sock, addr = self._server_sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            threading.Thread(target=self._handle_client, args=(sock, addr),
                             name=f'ws-{addr[0]}', daemon=True).start()

    def _handle_client(self, sock: socket.SocketType, addr):
        sock.settimeout(30.0)
        client = _Client(sock, addr)
        try:
            if not self._handshake(sock):
                sock.close()
                return
        except (OSError, ValueError) as exc:
            if self.logger:
                self.logger.warning(f'WS handshake failed from {addr}: {exc}')
            try:
                sock.close()
            except OSError:
                pass
            return

        with self._clients_lock:
            self._clients.add(client)
        if self.logger:
            self.logger.info(f'GCS client connected: {addr} '
                             f'({self.client_count()} total)')
        try:
            self._read_loop(client)
        finally:
            self._close_client(client)

    def _handshake(self, sock: socket.socket) -> bool:
        request = b''
        while b'\r\n\r\n' not in request:
            chunk = sock.recv(4096)
            if not chunk:
                return False
            request += chunk
            if len(request) > 16384:
                return False
        headers = {}
        for line in request.split(b'\r\n\r\n')[0].split(b'\r\n')[1:]:
            if b':' in line:
                key, _, value = line.partition(b':')
                headers[key.strip().lower()] = value.strip()
        key = headers.get(b'sec-websocket-key')
        if not key:
            return False
        accept = base64.b64encode(
            hashlib.sha1(key + _WS_GUID.encode()).digest()).decode()
        response = (
            'HTTP/1.1 101 Switching Protocols\r\n'
            'Upgrade: websocket\r\n'
            'Connection: Upgrade\r\n'
            f'Sec-WebSocket-Accept: {accept}\r\n'
            '\r\n')
        sock.sendall(response.encode())
        return True

    # ------------------------------------------------------------- frames
    def _read_loop(self, client: _Client):
        buffer = b''
        fragments = b''
        frag_opcode = 0
        while not self._stop.is_set() and client.alive:
            try:
                chunk = client.sock.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            if not chunk:
                break
            buffer += chunk
            while True:
                frame, buffer = self._parse_frame(buffer)
                if frame is None:
                    break
                opcode, payload, fin = frame
                if opcode == OP_PING:
                    self._send_frame(client, OP_PONG, payload)
                elif opcode == OP_PONG:
                    continue
                elif opcode == OP_CLOSE:
                    self._send_frame(client, OP_CLOSE, payload[:2])
                    return
                elif opcode in (OP_TEXT, OP_BIN, OP_CONT):
                    fragments += payload
                    frag_opcode = opcode if opcode != OP_CONT else frag_opcode
                    if fin:
                        if frag_opcode == OP_TEXT:
                            try:
                                text = fragments.decode('utf-8')
                            except UnicodeDecodeError:
                                text = None
                            if text is not None and self.on_message is not None:
                                try:
                                    self.on_message(client, text)
                                except Exception as exc:
                                    if self.logger:
                                        self.logger.error(f'WS message handler: {exc}')
                        fragments = b''
                        frag_opcode = 0

    @staticmethod
    def _parse_frame(buffer: bytes):
        if len(buffer) < 2:
            return None, buffer
        b0, b1 = buffer[0], buffer[1]
        fin = (b0 & 0x80) != 0
        opcode = b0 & 0x0F
        masked = (b1 & 0x80) != 0
        length = b1 & 0x7F
        offset = 2
        if length == 126:
            if len(buffer) < 4:
                return None, buffer
            length = struct.unpack('>H', buffer[2:4])[0]
            offset = 4
        elif length == 127:
            if len(buffer) < 10:
                return None, buffer
            length = struct.unpack('>Q', buffer[2:10])[0]
            offset = 10
        mask = b''
        if masked:
            if len(buffer) < offset + 4:
                return None, buffer
            mask = buffer[offset:offset + 4]
            offset += 4
        if len(buffer) < offset + length:
            return None, buffer
        payload = buffer[offset:offset + length]
        if masked:
            payload = bytes(payload[i] ^ mask[i % 4] for i in range(len(payload)))
        return (opcode, payload, fin), buffer[offset + length:]

    @staticmethod
    def _build_frame(opcode: int, payload: bytes) -> bytes:
        header = bytearray([0x80 | opcode])
        n = len(payload)
        if n < 126:
            header.append(n)
        elif n < 65536:
            header.append(126)
            header += struct.pack('>H', n)
        else:
            header.append(127)
            header += struct.pack('>Q', n)
        return bytes(header) + payload

    def _send_frame(self, client: _Client, opcode: int, payload: bytes):
        try:
            with client.send_lock:
                client.sock.sendall(self._build_frame(opcode, payload))
        except OSError:
            client.alive = False

    # ------------------------------------------------------------- API
    def send(self, client: _Client, text: str):
        if client.alive:
            self._send_frame(client, OP_TEXT, text.encode('utf-8'))

    def broadcast(self, text: str):
        with self._clients_lock:
            clients = list(self._clients)
        data = self._build_frame(OP_TEXT, text.encode('utf-8'))
        for client in clients:
            try:
                with client.send_lock:
                    client.sock.sendall(data)
            except OSError:
                client.alive = False
        # prune dead clients
        with self._clients_lock:
            self._clients = {c for c in self._clients if c.alive}

    def _close_client(self, client: _Client):
        client.alive = False
        try:
            self._send_frame(client, OP_CLOSE, struct.pack('>H', 1000))
        except Exception:
            pass
        try:
            client.sock.close()
        except OSError:
            pass
        with self._clients_lock:
            self._clients.discard(client)
        if self.logger:
            self.logger.info(f'GCS client disconnected: {client.addr} '
                             f'({self.client_count()} total)')
