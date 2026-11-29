"""RV-2AJ kinematics in MELFA conventions (mm, degrees, no ROS needed).

Joints: J1 J2 J3 J5 J6 (no J4). All zero = arm straight up.
Pose:   X Y Z (mm, flange centre = tool0, base frame) and A B (deg) as the controller reports them.

Orientation convention for this 5-axis arm (from TheMalaland's MATLAB code, which drove a real RV-2AJ):
    B = J2 + J3 + J5                   tool pitch: 0 = pointing up, 180 = pointing straight down
    A = J1 * cos(B) + J6               tool roll
Checked: the real controller reported X250 Y0 Z450 A0 B180 for joints 0/21.19/72.78/86.03/0.
The sign of A (and of J6) is not yet confirmed on the real robot for J1 != 0.

Structure flags (the "(6,0)" after a position), FL1 bits:
    bit 2: 1 = RIGHT (reach forward over J1), 0 = LEFT (reach backwards)
    bit 1: 1 = ABOVE (elbow up, J3 > 0),      0 = BELOW (elbow down)
"""
import math

L1, L2, L3, L4 = 300.0, 250.0, 160.0, 72.0
JOINT_NAMES = ('J1', 'J2', 'J3', 'J5', 'J6')
LIMITS = ((-150, 150), (-60, 120), (-110, 120), (-90, 90), (-200, 200))
MAX_SPEED = (180, 90, 135, 180, 210)          # deg/s at 100 %


class KinematicsError(Exception):
    pass


class Unreachable(KinematicsError):
    pass


class OutsideJointRange(KinematicsError):
    def __init__(self, joint, value):
        super().__init__(f'{JOINT_NAMES[joint]} would be {value:.1f} deg (range {LIMITS[joint][0]}..{LIMITS[joint][1]})')
        self.joint, self.value = joint, value


def check_limits(q, margin=1e-6):
    for i, (v, (lo, hi)) in enumerate(zip(q, LIMITS)):
        if not lo - margin <= v <= hi + margin:
            raise OutsideJointRange(i, v)


def fk(q):
    """Joint angles (deg) -> (X, Y, Z, A, B)."""
    j1, j2, j3, j5, j6 = (math.radians(v) for v in q)
    r = L2 * math.sin(j2) + L3 * math.sin(j2 + j3) + L4 * math.sin(j2 + j3 + j5)
    z = L1 + L2 * math.cos(j2) + L3 * math.cos(j2 + j3) + L4 * math.cos(j2 + j3 + j5)
    b = j2 + j3 + j5
    a = j1 * math.cos(b) + j6
    return (r * math.cos(j1), r * math.sin(j1), z, math.degrees(a), math.degrees(b))


def ik(pose, flags=6, j1_hint=None):
    """(X, Y, Z, A, B) -> joint angles (deg). Raises Unreachable / OutsideJointRange."""
    x, y, z, a, b = pose
    br = math.radians(b)
    right = bool(flags & 4)
    above = bool(flags & 2)
    r = math.hypot(x, y)
    if r < 1e-6:
        j1 = math.radians(j1_hint or 0.0)
    else:
        j1 = math.atan2(y, x)
    if not right:                       # reach backwards over the base
        j1 += math.pi if j1 <= 0 else -math.pi
        r = -r
    rw = r - L4 * math.sin(br)          # wrist centre in the arm plane, relative to the shoulder
    zw = z - L4 * math.cos(br) - L1
    d = (rw * rw + zw * zw - L2 * L2 - L3 * L3) / (2 * L2 * L3)
    if abs(d) > 1.0 + 1e-9:
        raise Unreachable(f'({x:.1f}, {y:.1f}, {z:.1f}) with B={b:.1f} is out of reach')
    j3 = math.acos(max(-1.0, min(1.0, d)))
    if not above:
        j3 = -j3
    j2 = math.atan2(rw, zw) - math.atan2(L3 * math.sin(j3), L2 + L3 * math.cos(j3))
    j5 = br - j2 - j3
    j6 = math.radians(a) - j1 * math.cos(br)
    q = [math.degrees(v) for v in (j1, j2, j3, j5, j6)]
    q[4] = _wrap_into_range(q[4], LIMITS[4])
    check_limits(q)
    return q


def _wrap_into_range(v, limits):
    """J6 can turn more than 360 deg: pick the equivalent angle inside its range, nearest 0."""
    lo, hi = limits
    candidates = [v + k * 360.0 for k in (-1, 0, 1)]
    inside = [c for c in candidates if lo <= c <= hi]
    return min(inside, key=abs) if inside else v


def approach_offset(pose, distance):
    """MELFA 'MOV P1, d': the point d mm along the tool's Z axis from P1 (negative = backwards)."""
    x, y, z, a, b = pose
    br = math.radians(b)
    j1 = math.atan2(y, x) if math.hypot(x, y) > 1e-6 else 0.0
    ax, ay, az = math.sin(br) * math.cos(j1), math.sin(br) * math.sin(j1), math.cos(br)
    return (x + distance * ax, y + distance * ay, z + distance * az, a, b)


def joint_move_time(q_from, q_to, percent):
    """MELFA MOV: joints move together, the slowest joint sets the time (no acceleration modelled)."""
    return max(abs(b - a) / (v * percent / 100.0) for a, b, v in zip(q_from, q_to, MAX_SPEED))
