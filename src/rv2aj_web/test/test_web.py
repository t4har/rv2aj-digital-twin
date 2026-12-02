import json
import os
import socket
import struct
import subprocess
import tempfile
import threading

import pytest

from rv2aj_web.robot_model import RobotModel
from rv2aj_web.ws_server import StaticFiles, WebSocket, WebSocketClosed

HERE = os.path.dirname(os.path.abspath(__file__))
DESC = os.path.join(os.path.dirname(os.path.dirname(HERE)), 'rv2aj_description')


@pytest.fixture(scope='module')
def model():
    src = open(os.path.join(DESC, 'urdf', 'rv2aj.urdf.xacro')).read().replace('$(find rv2aj_description)', DESC)
    with tempfile.NamedTemporaryFile('w', suffix='.xacro') as f:
        f.write(src)
        f.flush()
        xml = subprocess.run(['xacro', f.name], check=True, capture_output=True, text=True).stdout
    return RobotModel(xml)


def test_link_poses_match_real_controller(model):
    import math
    q = dict(zip(['j1', 'j2', 'j3', 'j5', 'j6'], map(math.radians, [0, 21.19, 72.78, 86.03, 0])))
    x, y, z = model.link_poses(q)['tool0'][:3]
    assert (x, y, z) == pytest.approx((0.250, 0.0, 0.450), abs=5e-4)


def test_mimic_finger_mirrors(model):
    p = model.link_poses({'gripper_finger_joint': 0.01})
    left, right = p['gripper_finger_left'][1], p['gripper_finger_right'][1]
    assert left == pytest.approx(-right) and left > 0.01


def test_visuals_and_joints(model):
    v = model.visuals()
    assert {x['type'] for x in v} >= {'mesh', 'box', 'cylinder'}
    assert [j['name'] for j in model.joint_info()] == ['j1', 'j2', 'j3', 'j5', 'j6', 'gripper_finger_joint']


def test_static_whitelist(tmp_path):
    (tmp_path / 'index.html').write_text('hi')
    (tmp_path / 'legacy').mkdir()
    (tmp_path / 'legacy' / 'index.html').write_text('old')
    files = StaticFiles(str(tmp_path), {'rv2aj_description': DESC})
    assert files.resolve('/') == str(tmp_path / 'index.html')
    assert files.resolve('/legacy/') == str(tmp_path / 'legacy' / 'index.html')
    assert files.resolve('/legacy') is None                  # a folder itself is never served
    assert files.resolve('/../') is None
    assert files.resolve('/pkg/rv2aj_description/meshes/visual/base.stl')
    for bad in ('/../etc/passwd', '/pkg/rv2aj_description/package.xml', '/pkg/other/x.stl',
                '/pkg/rv2aj_description/meshes/../../../../../etc/passwd.stl', '/missing.js'):
        assert files.resolve(bad) is None, bad


def _client_frame(payload, opcode=0x1):
    mask = b'\x01\x02\x03\x04'
    data = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
    n = len(payload)
    head = bytes([0x80 | opcode]) + (bytes([0x80 | n]) if n < 126 else bytes([0x80 | 126]) + struct.pack('>H', n))
    return head + mask + data


def test_websocket_framing_roundtrip():
    a, b = socket.socketpair()
    ws = WebSocket(a, 'test')
    b.sendall(_client_frame(b'{"cmd":"hold"}') + _client_frame(b'x' * 300))
    assert ws.recv() == '{"cmd":"hold"}'
    assert ws.recv() == 'x' * 300
    ws.send({'t': 'state', 'n': 1})
    hdr = b.recv(2)
    assert hdr[0] == 0x81 and json.loads(b.recv(hdr[1] & 0x7F)) == {'t': 'state', 'n': 1}
    b.sendall(_client_frame(b'', opcode=0x8))          # client closes
    with pytest.raises(WebSocketClosed):
        ws.recv()


def test_unmasked_client_frame_is_rejected():
    a, b = socket.socketpair()
    ws = WebSocket(a, 'test')
    b.sendall(bytes([0x81, 2]) + b'hi')
    with pytest.raises(WebSocketClosed):
        ws.recv()


def test_reset_connection_is_a_clean_close():
    a, b = socket.socketpair()
    ws = WebSocket(a, 'test')
    t = threading.Timer(0.1, b.close)
    t.start()
    with pytest.raises(WebSocketClosed):
        ws.recv()
