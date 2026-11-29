"""Workspace and cycle-time analysis for the RV-2AJ (numpy, no ROS needed).

Reachability uses the same closed-form kinematics and joint limits as melfa_run.
Cycle times are computed by the same planner as melfa_run (spec joint speeds x OVRD,
SPD for straight lines, no acceleration ramps), on a generated MELFA program.
"""
import numpy as np

from rv2aj_melfa import kinematics as kin
from rv2aj_melfa.parser import parse
from rv2aj_melfa.planner import plan

L1, L2, L3, L4 = kin.L1, kin.L2, kin.L3, kin.L4
LIM = np.radians(np.array(kin.LIMITS, dtype=float))


def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def planar_ok(r, z, b_deg):
    """Can the flange reach (r, z) in the arm plane with tool pitch B? (J1 = 0 plane;
    negative r = reaching backwards over the base.) Returns a boolean array."""
    r, z = np.broadcast_arrays(np.asarray(r, float), np.asarray(z, float))
    ok = np.zeros(r.shape, bool)
    for b in np.atleast_1d(b_deg):
        br = np.radians(b)
        rw = r - L4 * np.sin(br)
        zw = z - L4 * np.cos(br) - L1
        d = (rw ** 2 + zw ** 2 - L2 ** 2 - L3 ** 2) / (2 * L2 * L3)
        inside = np.abs(d) <= 1.0
        dc = np.clip(d, -1.0, 1.0)
        for sign in (1.0, -1.0):                 # elbow above / below
            j3 = sign * np.arccos(dc)
            j2 = _wrap(np.arctan2(rw, zw) - np.arctan2(L3 * np.sin(j3), L2 + L3 * np.cos(j3)))
            j5 = _wrap(br - j2 - j3)
            good = (inside & (j2 >= LIM[1, 0]) & (j2 <= LIM[1, 1]) & (j3 >= LIM[2, 0]) & (j3 <= LIM[2, 1])
                    & (j5 >= LIM[3, 0]) & (j5 <= LIM[3, 1]))
            ok |= good
    return ok


def side_view(r_max=750.0, z_min=-350.0, z_max=900.0, step=5.0, b_step=5.0):
    """Reachable region in the arm plane: (R, Z, any_orientation, tool_down) grids (mm)."""
    rs = np.arange(-r_max, r_max + step, step)
    zs = np.arange(z_min, z_max + step, step)
    R, Z = np.meshgrid(rs, zs)
    any_b = planar_ok(R, Z, np.arange(-180.0, 180.0, b_step))
    down = planar_ok(R, Z, [180.0])
    return R, Z, any_b, down


def top_view_tool_down(z_tool0, extent=650.0, step=10.0):
    """Where the flange can be at height z_tool0 with the tool pointing down.
    Takes J1's +-150 deg range into account (and reaching backwards over the base)."""
    xs = np.arange(-extent, extent + step, step)
    X, Y = np.meshgrid(xs, xs)
    r = np.hypot(X, Y)
    th = np.arctan2(Y, X)
    front = (np.abs(th) <= LIM[0, 1]) & planar_ok(r, z_tool0, [180.0])
    back_th = _wrap(th + np.pi)                  # J1 points the other way, arm leans back
    back = (np.abs(back_th) <= LIM[0, 1]) & planar_ok(-r, z_tool0, [180.0])
    return X, Y, front | back


def pick_place_cycle(pick_xy, place_xy, z_tool0, approach=60.0, ovrd=100.0, spd=500.0, grip_wait=0.3):
    """Seconds for one cycle: above pick -> down, grip, up -> above place -> down, release, up -> above pick.
    None if a position or straight line is not possible."""
    text = f"""
        PPICK=({pick_xy[0]:.3f},{pick_xy[1]:.3f},{z_tool0:.3f},0,180)(6,0)
        PPLACE=({place_xy[0]:.3f},{place_xy[1]:.3f},{z_tool0:.3f},0,180)(6,0)
        OVRD {ovrd:g}
        SPD {spd:g}
        MVS PPICK
        HCLOSE 1
        DLY {grip_wait:g}
        MVS PPICK,-{approach:g}
        MOV PPLACE,-{approach:g}
        MVS PPLACE
        HOPEN 1
        DLY {grip_wait:g}
        MVS PPLACE,-{approach:g}
        MOV PPICK,-{approach:g}
    """
    try:
        start = kin.ik(kin.approach_offset((pick_xy[0], pick_xy[1], z_tool0, 0.0, 180.0), -approach))
    except kin.KinematicsError:
        return None
    segments, issues = plan(parse(text), start)
    if any(i.severity == 'error' for i in issues):
        return None
    return sum(s.duration for s in segments)


def cycle_time_map(pick_xy, z_tool0, extent=650.0, step=20.0, **kwargs):
    X, Y, ok = top_view_tool_down(z_tool0, extent, step)
    T = np.full(X.shape, np.nan)
    for idx in zip(*np.nonzero(ok)):
        t = pick_place_cycle(pick_xy, (X[idx], Y[idx]), z_tool0, **kwargs)
        if t is not None:
            T[idx] = t
    return X, Y, T
