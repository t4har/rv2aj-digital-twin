"""Turning a ROS joint trajectory into MELFA moves (pure functions, no ROS needed).

The CR1 can't stream setpoints at control-loop rates over 9600 baud. A trajectory that is a
straight line in joint space (the usual case for a point-to-point plan) is executed as ONE
MOV, which the controller runs without stopping. Other trajectories become a short series
of MOVs through selected waypoints (the robot stops briefly at each one). The speed
override is chosen so each move takes about as long as the plan asked for.
"""
import math

JOINT_LIMITS_DEG = [(-150, 150), (-60, 120), (-110, 120), (-90, 90), (-200, 200)]
MAX_SPEED_DEG_S = [180, 90, 135, 180, 210]


def straight_path_deviation(positions_deg):
    """Largest distance (deg, any joint) of a trajectory point from the straight joint-space
    line between the first and last points. Small means one MOV reproduces the path."""
    if len(positions_deg) < 3:
        return 0.0
    start, end = positions_deg[0], positions_deg[-1]
    d = [b - a for a, b in zip(start, end)]
    dd = sum(v * v for v in d)
    worst = 0.0
    for q in positions_deg[1:-1]:
        rel = [b - a for a, b in zip(start, q)]
        s = 0.0 if dd < 1e-12 else min(max(sum(r * v for r, v in zip(rel, d)) / dd, 0.0), 1.0)
        worst = max(worst, max(abs(r - s * v) for r, v in zip(rel, d)))
    return worst


def select_waypoints(positions_deg, times_s, max_step_deg=15.0):
    """Keep the last point, plus intermediate points whenever any joint has moved
    max_step_deg since the last kept point. Returns [(positions, time), ...]."""
    if not positions_deg:
        return []
    kept = []
    ref = None
    for q, t in zip(positions_deg[:-1], times_s[:-1]):
        if ref is None:
            ref = q  # the first point is normally the current state: use it as reference only
            continue
        if max(abs(a - b) for a, b in zip(q, ref)) >= max_step_deg:
            kept.append((list(q), t))
            ref = q
    kept.append((list(positions_deg[-1]), times_s[-1]))
    return kept


def override_for_move(q_from, q_to, duration_s, max_percent, min_percent=1.0):
    """JOVRD percentage that makes a joint move take about duration_s, capped at max_percent."""
    if duration_s <= 1e-6:
        return float(max_percent)
    needed = max(abs(b - a) / (v * duration_s) for a, b, v in zip(q_from, q_to, MAX_SPEED_DEG_S)) * 100.0
    return float(min(max(math.ceil(needed), min_percent), max_percent))


def move_duration(q_from, q_to, percent):
    """Expected time (s) of a joint-interpolated move at a given override (no acceleration)."""
    return max(abs(b - a) / (v * percent / 100.0) for a, b, v in zip(q_from, q_to, MAX_SPEED_DEG_S))


def out_of_limits(q_deg, margin_deg=0.0):
    """Index of the first joint outside its range, or None."""
    for i, (v, (lo, hi)) in enumerate(zip(q_deg, JOINT_LIMITS_DEG)):
        if not lo + margin_deg <= v <= hi - margin_deg:
            return i
    return None
