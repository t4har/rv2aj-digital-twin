"""Turns a parsed MELFA program into timed joint paths, with every problem found (no ROS needed).

MOV: joint interpolation, all joints start and stop together (as the MELFA controller does).
MVS: straight line of the flange point, A/B interpolated linearly, IK at every step.
Times use the spec joint speeds x OVRD x JOVRD for MOV and SPD x OVRD for MVS, without
acceleration ramps, so real cycle times will be somewhat longer.
"""
import math
from dataclasses import dataclass, field

from rv2aj_melfa import kinematics as kin

DEFAULT_SPD = 200.0      # mm/s for MVS when the program sets no SPD
HAND_TIME = 0.5          # s nominal time for HOPEN / HCLOSE


@dataclass
class Issue:
    line: int
    text: str
    message: str
    severity: str = 'error'          # error | warning
    where: str = ''                  # "file line (MELFA line number)" for reports


@dataclass
class Segment:
    kind: str                        # move | hand | wait
    line: int
    text: str
    duration: float = 0.0
    waypoints: list = field(default_factory=list)   # [(q_deg[5], t_s), ...] t from segment start
    close: bool = False
    hand: int = 1
    where: str = ''                  # "file line (MELFA line number)" for reports


def _lerp(a, b, s):
    return [x + (y - x) * s for x, y in zip(a, b)]


def resolve_target(positions, joints, st, current_q):
    """Joint angles (deg) and Cartesian pose for a MOV/MVS target, using the values assigned so far."""
    name = st.target
    if name in positions:
        x, y, z, a, b, fl1, _fl2 = positions[name]
        pose = (x, y, z, a, b)
        if st.offset:
            pose = kin.approach_offset(pose, st.offset)
        return kin.ik(pose, flags=fl1, j1_hint=current_q[0]), pose, fl1
    if name in joints:
        if st.offset:
            raise kin.KinematicsError(f'approach offset on a joint position ({name}) is not supported')
        q = list(joints[name])
        kin.check_limits(q)
        return q, kin.fk(q), None
    raise kin.KinematicsError(f'position {name} is not defined')


def plan(program, start_q, default_spd=DEFAULT_SPD, mvs_step_mm=2.0, mov_step_deg=2.0):
    segments, issues = [], []
    q = list(start_q)
    ovrd, jovrd, spd = 100.0, 100.0, default_spd
    positions, joints = {}, {}
    for st in program.statements:
        if st.kind == 'pos':
            positions[st.target] = st.data
        elif st.kind == 'jnt':
            joints[st.target] = st.data
        elif st.kind == 'ovrd':
            ovrd = st.value
        elif st.kind == 'jovrd':
            jovrd = st.value
        elif st.kind == 'spd':
            spd = st.value
        elif st.kind == 'hand':
            segments.append(Segment('hand', st.line, st.text, HAND_TIME, close=st.close, hand=int(st.value),
                                    where=st.where))
        elif st.kind == 'dly':
            segments.append(Segment('wait', st.line, st.text, st.value, where=st.where))
        elif st.kind == 'end':
            break
        elif st.kind == 'unsupported':
            issues.append(Issue(st.line, st.text, 'statement not supported by the twin: skipped', 'warning', st.where))
        elif st.kind in ('mov', 'mvs'):
            try:
                target_q, target_pose, flags = resolve_target(positions, joints, st, q)
            except kin.KinematicsError as exc:
                issues.append(Issue(st.line, st.text, str(exc), 'error', st.where))
                continue
            if st.kind == 'mov':
                seg = _plan_mov(st, q, target_q, ovrd * jovrd / 100.0, mov_step_deg)
            else:
                seg, problem = _plan_mvs(st, q, target_pose, flags, spd * ovrd / 100.0, ovrd, mvs_step_mm)
                if problem:
                    issues.append(Issue(st.line, st.text, problem, 'error', st.where))
                    continue
            segments.append(seg)
            q = list(seg.waypoints[-1][0])
    return segments, issues


def _plan_mov(st, q0, q1, percent, step_deg):
    duration = kin.joint_move_time(q0, q1, percent)
    n = max(1, int(math.ceil(max(abs(b - a) for a, b in zip(q0, q1)) / step_deg)))
    pts = [(_lerp(q0, q1, i / n), duration * i / n) for i in range(1, n + 1)]
    return Segment('move', st.line, st.text, duration, pts, where=st.where)


def _plan_mvs(st, q0, pose1, flags, speed_mm_s, ovrd, step_mm):
    pose0 = kin.fk(q0)
    dist = math.dist(pose0[:3], pose1[:3])
    n = max(1, int(math.ceil(dist / step_mm)))
    pts, q_prev = [], q0
    for i in range(1, n + 1):
        s = i / n
        pose = _lerp(pose0, pose1, s)
        try:
            q = kin.ik(pose, flags=flags if flags is not None else 6, j1_hint=q_prev[0])
        except kin.KinematicsError as exc:
            return None, f'straight line breaks off at {s * 100:.0f}%: {exc}'
        if max(abs(a - b) for a, b in zip(q, q_prev)) > 30.0:
            return None, f'straight line needs a joint flip at {s * 100:.0f}% (passes a singularity)'
        pts.append(q)
        q_prev = q
    # time: tool speed, but never faster than the joints allow at this override
    t_tool = dist / max(speed_mm_s, 1e-6)
    t_joint = sum(kin.joint_move_time(a, b, ovrd) for a, b in zip([q0] + pts[:-1], pts))
    duration = max(t_tool, t_joint, 1e-3)
    return Segment('move', st.line, st.text, duration,
                   [(q, duration * (i + 1) / n) for i, q in enumerate(pts)], where=st.where), None
