import time

import pytest

from rv2aj_driver.fake_cr1 import FakeCR1, forward_kinematics
from rv2aj_driver.melfa_protocol import (MelfaClient, MelfaError, format_joint_position,
                                         parse_named_values, JOINT_KEYS, CARTESIAN_KEYS)
from rv2aj_driver.trajectory import (move_duration, out_of_limits, override_for_move, select_waypoints,
                                     straight_path_deviation)

# Replies recorded from a real CR1 (alexandremstf/ros_mitsubishi source comments)
REAL_JPOSF = 'J1;0.00;J2;21.19;J3;72.78;J4;****;J5;86.03;J6;0.00;;****,****;50;0.00;00000000'
REAL_PPOSF = 'X;250.00;Y;0.00;Z;450.00;A;0.00;B;180.00;;6,0;50;0.00;00000000'


def test_parse_real_joint_reply():
    v = parse_named_values(REAL_JPOSF, JOINT_KEYS)
    assert [v[k] for k in JOINT_KEYS] == [0.0, 21.19, 72.78, 86.03, 0.0]


def test_parse_real_cartesian_reply():
    v = parse_named_values(REAL_PPOSF, CARTESIAN_KEYS)
    assert [v[k] for k in CARTESIAN_KEYS] == [250.0, 0.0, 450.0, 0.0, 180.0]


def test_fake_fk_matches_real_pair():
    x, y, z, a, b = forward_kinematics([0.0, 21.19, 72.78, 86.03, 0.0])
    assert abs(x - 250.0) < 0.1 and abs(y) < 0.1 and abs(z - 450.0) < 0.1 and abs(b - 180.0) < 0.01


def test_joint_literal_has_j4_zero():
    assert format_joint_position([1, 2, 3, 5, 6]) == '(1.00,2.00,3.00,0.00,5.00,6.00)'


class FakeLine:
    """Minimal serial stand-in that records writes and returns a canned reply."""

    def __init__(self, reply):
        self.written, self.reply = [], reply

    def reset_input_buffer(self):
        pass

    def write(self, data):
        self.written.append(data)

    def read(self, _n):
        out, self.reply = self.reply, b''
        return out


def test_framing_and_error_reply():
    line = FakeLine(b'QoK\r')
    client = MelfaClient(None, connection=line)
    client.take_control()
    assert line.written == [b'1;1;CNTLON\r']
    client.ser = FakeLine(b'QeR0007\r')
    with pytest.raises(MelfaError) as err:
        client.command('EXECMOV J1')
    assert err.value.code == '0007'


def test_waypoint_selection_keeps_last_and_big_steps():
    pts = [[0, 0, 0, 0, 0], [5, 0, 0, 0, 0], [16, 0, 0, 0, 0], [20, 0, 0, 0, 0], [40, 0, 0, 0, 0]]
    sel = select_waypoints(pts, [0, 1, 2, 3, 4], max_step_deg=15)
    assert [p for p, _ in sel] == [[16, 0, 0, 0, 0], [40, 0, 0, 0, 0]]


def test_straight_joint_path_is_one_move():
    start, end = [0, 0, 0, 0, 0], [60, 30, -45, 20, 90]
    straight = [[a + (b - a) * k / 20 for a, b in zip(start, end)] for k in range(21)]
    assert straight_path_deviation(straight) < 1e-9
    curved = [list(q) for q in straight]
    curved[10][1] += 8.0                       # a detour on J2 halfway
    assert 7.0 < straight_path_deviation(curved) <= 8.0
    assert straight_path_deviation([start, end]) == 0.0


def test_override_matches_planned_duration_and_cap():
    # J1 90 deg in 2 s needs 45 deg/s = 25 % of 180 deg/s
    assert override_for_move([0] * 5, [90, 0, 0, 0, 0], 2.0, max_percent=100) == 25
    assert override_for_move([0] * 5, [90, 0, 0, 0, 0], 2.0, max_percent=20) == 20
    assert abs(move_duration([0] * 5, [90, 0, 0, 0, 0], 25) - 2.0) < 1e-9


def test_limits():
    assert out_of_limits([0, 0, 0, 0, 0]) is None
    assert out_of_limits([0, 121, 0, 0, 0]) == 1


@pytest.fixture
def fake():
    f = FakeCR1(joints=(0, 0, 90, 0, 0), baud=115200)
    yield f
    f.close()


def test_fake_controller_end_to_end(fake):
    c = MelfaClient(fake.port, baudrate=9600, parity='E')
    c.open_session()
    assert c.read_joints() == [0.0, 0.0, 90.0, 0.0, 0.0]

    with pytest.raises(MelfaError):            # moving needs operation rights
        c.move_joints([10, 0, 90, 0, 0])
    c.take_control()
    with pytest.raises(MelfaError):            # ... and servo power
        c.move_joints([10, 0, 90, 0, 0])
    c.servo(True)
    with pytest.raises(MelfaError):            # ... and a target inside the joint range
        c.move_joints([0, 130, 0, 0, 0])

    c.set_joint_override(50)                   # J1 at 50 % = 90 deg/s -> 18 deg takes 0.2 s
    c.move_joints([18, 0, 90, 0, 0])
    time.sleep(0.6)
    assert c.read_joints() == [18.0, 0.0, 90.0, 0.0, 0.0]
    x, y, z, a, b = c.read_cartesian()
    assert z == pytest.approx(300 + 250, abs=0.05)        # J3 = 90, J5 = 0: forearm and wrist horizontal
    assert x == pytest.approx((160 + 72) * 0.951057, abs=0.05)  # reach 232 mm at J1 = 18 deg
    c.release_control()
    c.close()


def test_reconnect_after_close(fake):
    # The driver reconnects after errors and on restart; the port must open again.
    for _ in range(3):
        c = MelfaClient(fake.port, parity='E')
        c.open_session()
        assert c.read_joints()[2] == 90.0
        c.close()
