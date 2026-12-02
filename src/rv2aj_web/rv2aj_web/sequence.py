"""Programs built in the web page: an ordered list of steps, turned into MELFA BASIC (no ROS needed).

Step formats, as the page sends them (angles in degrees):
    {'type': 'move', 'name': 'P1', 'path': 'joint' | 'line', 'joints': [j1, j2, j3, j5, j6]}
    {'type': 'grip', 'close': True | False}
    {'type': 'wait', 'seconds': 0.5}

The server plans the generated MELFA with rv2aj_melfa (the same planner as the Program tab), so a
step program gets the same checks (joint ranges, reach, straight-line IK, timing) and the export is
the program that was checked. A program can repeat (a number of cycles, or until stopped): the
first cycle and one following cycle are planned and checked; every later cycle is that second one.
"""
import math
import re

from rv2aj_melfa import kinematics as kin
from rv2aj_melfa.parser import parse
from rv2aj_melfa.planner import plan as melfa_plan

MAX_STEPS = 200
MAX_WAIT = 60.0        # s
MAX_REPEAT = 999       # cycles; 0 = until stopped
LINE_SPEED = 200.0     # mm/s for straight moves at 100 % (the planner's default SPD)


class StepError(ValueError):
    pass


def _finite(v, what):
    v = float(v)
    if not math.isfinite(v):
        raise StepError(f'{what} is not a number')
    return v


def validate(steps):
    """Clean copy of the steps, or StepError naming the first bad one (1-based)."""
    if not isinstance(steps, list) or not steps:
        raise StepError('the program has no steps')
    if len(steps) > MAX_STEPS:
        raise StepError(f'a program can have at most {MAX_STEPS} steps')
    out = []
    for i, st in enumerate(steps, start=1):
        if not isinstance(st, dict):
            raise StepError(f'step {i}: not a step')
        kind = st.get('type')
        try:
            if kind == 'move':
                q = [_finite(v, f'step {i}: joint value') for v in st.get('joints', [])]
                if len(q) != 5:
                    raise StepError(f'step {i}: a waypoint needs 5 joint values (J1 J2 J3 J5 J6)')
                path = st.get('path', 'joint')
                if path not in ('joint', 'line'):
                    raise StepError(f'step {i}: path must be joint or line')
                name = re.sub(r'[^A-Za-z0-9_]', '', str(st.get('name') or ''))[:16]
                out.append({'type': 'move', 'name': name, 'path': path, 'joints': q})
            elif kind == 'grip':
                out.append({'type': 'grip', 'close': bool(st.get('close'))})
            elif kind == 'wait':
                sec = _finite(st.get('seconds', 0), f'step {i}: wait time')
                if not 0.0 <= sec <= MAX_WAIT:
                    raise StepError(f'step {i}: wait between 0 and {MAX_WAIT:g} s')
                out.append({'type': 'wait', 'seconds': sec})
            else:
                raise StepError(f'step {i}: unknown step type {kind!r}')
        except (TypeError, ValueError) as exc:
            if isinstance(exc, StepError):
                raise
            raise StepError(f'step {i}: {exc}') from None
    return out


def _jnt(q):
    j1, j2, j3, j5, j6 = q
    return f'({j1:.3f},{j2:.3f},{j3:.3f},0.000,{j5:.3f},{j6:.3f})'


def to_melfa(steps, speed_percent):
    """MELFA text for the planner and {text line number: step index} for every line of a step."""
    lines, line_step = [f'OVRD {int(speed_percent)}', f'SPD {LINE_SPEED:g}'], {}
    for i, st in enumerate(steps):
        if st['type'] == 'move':
            var = f'J{i + 1}'
            lines.append(f'{var}={_jnt(st["joints"])}')
            line_step[len(lines)] = i
            lines.append(f'{"MOV" if st["path"] == "joint" else "MVS"} {var}')
        elif st['type'] == 'grip':
            lines.append('HCLOSE 1' if st['close'] else 'HOPEN 1')
        else:
            lines.append(f'DLY {st["seconds"]:g}')
        line_step[len(lines)] = i
    return '\n'.join(lines) + '\n', line_step


def plan_program(steps, start, start_q, speed_percent, repeat=1):
    """Plan a step program: the first cycle from step `start` at the robot's joints, and, when it
    repeats (repeat != 1), one more cycle of every step from where the first ends. All later cycles
    are that same second cycle, because they start and end at the program's last waypoint.

    Returns (first, again, issues): first / again are [(segment, step index)], again is [] for a
    single run; issues are [(step index, message, severity)] without duplicates.
    """
    text, line_step = to_melfa(steps[start:], speed_percent)
    segs, found = melfa_plan(parse(text), start_q)
    first = [(seg, line_step[seg.line] + start) for seg in segs]
    issues = [(line_step[i.line] + start, i.message, i.severity) for i in found if i.line in line_step]
    again = []
    if repeat != 1 and any(st['type'] == 'move' for st in steps):
        moves = [seg for seg, _k in first if seg.kind == 'move']
        end_q = list(moves[-1].waypoints[-1][0]) if moves else list(start_q)
        text2, line_step2 = to_melfa(steps, speed_percent)
        segs2, found2 = melfa_plan(parse(text2), end_q)
        again = [(seg, line_step2[seg.line]) for seg in segs2]
        issues += [(line_step2[i.line], i.message, i.severity) for i in found2 if i.line in line_step2]
    seen, unique = set(), []
    for item in issues:
        if item not in seen:
            seen.add(item)
            unique.append(item)
    return first, again, unique


def flags_of(q):
    """MELFA structure flag (FL1) of a joint position, so a Cartesian export resolves to the same joints."""
    pose = kin.fk(q)
    for flags in (6, 4, 2, 0):
        try:
            back = kin.ik(pose, flags=flags, j1_hint=q[0])
        except kin.KinematicsError:
            continue
        if max(abs(a - b) for a, b in zip(back, q)) < 0.05:
            return flags
    return 6


def export_melfa(steps, speed_percent, title='program'):
    """A stand-alone MELFA BASIC IV program: joint moves to J positions, straight moves to P positions."""
    title = re.sub(r'[^\w .-]', '', str(title))[:40] or 'program'
    out = [f"' {title}: exported from the RV-2AJ web twin",
           "' Check it on the controller (MELFA BASIC IV) before running it."]
    body = [f'OVRD {int(speed_percent)}', f'SPD {LINE_SPEED:g}']
    for i, st in enumerate(steps):
        if st['type'] == 'move':
            q = st['joints']
            if st['path'] == 'joint':
                body.append(f'J{i + 1}={_jnt(q)}')
                body.append(f'MOV J{i + 1}')
            else:
                x, y, z, a, b = kin.fk(q)
                body.append(f'P{i + 1}=({x:.2f},{y:.2f},{z:.2f},{a:.2f},{b:.2f},0.00)({flags_of(q)},0)')
                body.append(f'MVS P{i + 1}')
        elif st['type'] == 'grip':
            body.append('HCLOSE 1' if st['close'] else 'HOPEN 1')
        else:
            body.append(f'DLY {st["seconds"]:g}')
    body.append('END')
    out += [f'{10 * (n + 1)} {line}' for n, line in enumerate(body)]
    return '\n'.join(out) + '\n'
