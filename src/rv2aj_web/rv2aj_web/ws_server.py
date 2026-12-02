"""Minimal HTTP + WebSocket server using only the Python standard library.

Serves the static web page, robot meshes (whitelisted), and one WebSocket endpoint (/ws).
WebSocket framing follows RFC 6455 for text messages, ping/pong and close; no extensions.
"""
import base64
import hashlib
import json
import mimetypes
import os
import socket
import struct
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

_GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'
MAX_MESSAGE = 4 * 1024 * 1024      # a MELFA program upload is far smaller than this


class WebSocketClosed(Exception):
    pass


class WebSocket:
    def __init__(self, sock, peer):
        self.sock = sock
        self.peer = peer
        self._send_lock = threading.Lock()
        self.closed = False

    def _read_exact(self, n):
        buf = b''
        while len(buf) < n:
            try:
                chunk = self.sock.recv(n - len(buf))
            except OSError:                       # connection reset / closed by the browser
                raise WebSocketClosed()
            if not chunk:
                raise WebSocketClosed()
            buf += chunk
        return buf

    def recv(self):
        """Next text message (str). Raises WebSocketClosed when the client goes away."""
        message, opcode_first = b'', None
        while True:
            b1, b2 = self._read_exact(2)
            fin, opcode = b1 & 0x80, b1 & 0x0F
            masked, length = b2 & 0x80, b2 & 0x7F
            if length == 126:
                length = struct.unpack('>H', self._read_exact(2))[0]
            elif length == 127:
                length = struct.unpack('>Q', self._read_exact(8))[0]
            if length > MAX_MESSAGE or not masked:          # clients must mask (RFC 6455)
                self.close(1009 if length > MAX_MESSAGE else 1002)
                raise WebSocketClosed()
            mask = self._read_exact(4)
            payload = bytearray(self._read_exact(length))
            for i in range(length):
                payload[i] ^= mask[i % 4]
            if opcode == 0x8:                                 # close
                self.close()
                raise WebSocketClosed()
            if opcode == 0x9:                                 # ping -> pong
                self._send_frame(0xA, bytes(payload))
                continue
            if opcode == 0xA:                                 # pong
                continue
            if opcode in (0x1, 0x2):
                opcode_first = opcode
                message = bytes(payload)
            elif opcode == 0x0 and opcode_first is not None:  # continuation
                message += bytes(payload)
                if len(message) > MAX_MESSAGE:
                    self.close(1009)
                    raise WebSocketClosed()
            if fin and opcode_first is not None:
                return message.decode('utf-8', errors='replace')

    def _send_frame(self, opcode, data):
        header = bytes([0x80 | opcode])
        n = len(data)
        if n < 126:
            header += bytes([n])
        elif n < 65536:
            header += bytes([126]) + struct.pack('>H', n)
        else:
            header += bytes([127]) + struct.pack('>Q', n)
        with self._send_lock:
            if self.closed:
                raise WebSocketClosed()
            try:
                self.sock.sendall(header + data)
            except OSError:
                self.closed = True
                raise WebSocketClosed()

    def send(self, obj):
        self._send_frame(0x1, json.dumps(obj, separators=(',', ':')).encode('utf-8'))

    def close(self, code=1000):
        if not self.closed:
            try:
                self._send_frame(0x8, struct.pack('>H', code))
            except WebSocketClosed:
                pass
        self.closed = True
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass


class _Handler(BaseHTTPRequestHandler):
    server_version = 'rv2aj-web/0.1'
    protocol_version = 'HTTP/1.1'          # browsers refuse a WebSocket upgrade over HTTP/1.0

    def log_message(self, fmt, *args):     # keep the console quiet
        pass

    def do_GET(self):
        app = self.server.app
        path = self.path.split('?', 1)[0]
        if path == '/ws':
            return self._websocket(app)
        filename = app.resolve_file(path)
        if filename is None:
            self.send_error(404)
            return
        with open(filename, 'rb') as f:
            data = f.read()
        ctype = mimetypes.guess_type(filename)[0] or 'application/octet-stream'
        if filename.endswith('.js'):
            ctype = 'text/javascript'
        self.send_response(200)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-cache' if filename.endswith(('.html', '.js', '.css')) else 'max-age=3600')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.end_headers()
        self.wfile.write(data)

    def _websocket(self, app):
        key = self.headers.get('Sec-WebSocket-Key')
        if self.headers.get('Upgrade', '').lower() != 'websocket' or not key:
            self.send_error(400)
            return
        accept = base64.b64encode(hashlib.sha1((key + _GUID).encode()).digest()).decode()
        self.send_response(101)
        self.send_header('Upgrade', 'websocket')
        self.send_header('Connection', 'Upgrade')
        self.send_header('Sec-WebSocket-Accept', accept)
        self.end_headers()
        self.wfile.flush()
        self.close_connection = True
        ws = WebSocket(self.connection, self.client_address[0])
        try:
            app.on_websocket(ws)
        finally:
            ws.close()


class WebServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, host, port, app):
        super().__init__((host, port), _Handler)
        self.app = app


class StaticFiles:
    """Maps URL paths to files: the web page, and meshes from whitelisted ROS packages."""

    def __init__(self, static_dir, package_dirs, mesh_ext=('.stl', '.dae', '.obj')):
        self.static_dir = os.path.realpath(static_dir)
        self.package_dirs = {k: os.path.realpath(v) for k, v in package_dirs.items()}
        self.mesh_ext = mesh_ext

    def resolve(self, path):
        if path == '' or path.endswith('/'):
            path += 'index.html'                            # '/' and folders such as '/legacy/'
        if path.startswith('/pkg/'):
            parts = path[5:].split('/', 1)
            if len(parts) != 2 or parts[0] not in self.package_dirs or not parts[1].lower().endswith(self.mesh_ext):
                return None
            return self._inside(self.package_dirs[parts[0]], parts[1])
        return self._inside(self.static_dir, path.lstrip('/'))

    @staticmethod
    def _inside(root, rel):
        full = os.path.realpath(os.path.join(root, rel))
        if not full.startswith(root + os.sep) or not os.path.isfile(full):
            return None                                     # no path traversal, no directories
        return full
