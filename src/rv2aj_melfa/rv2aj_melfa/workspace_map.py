"""RV-2AJ reachability maps and pick-and-place cycle-time estimates.

    ros2 run rv2aj_melfa workspace_map                         # defaults: report in ./rv2aj_workspace
    ros2 run rv2aj_melfa workspace_map --z 110 --pick 250 0 --ovrd 50 --out ~/reports
    ros2 run rv2aj_melfa workspace_map --rviz                  # also show the map in RViz (Ctrl+C to quit)

Writes:
  side_view.png    reachable region in the arm's plane: any tool angle vs tool pointing down
  top_view.png     where the flange can be at height --z with the tool pointing down
  cycle_time.png   one pick-and-place cycle from --pick to every reachable place point at --z
  workspace.csv    the top-view grid: x, y, reachable, cycle time
  summary.txt      the key numbers and the assumptions

Heights are the flange (tool0) in the base frame. With the generic gripper the fingertips are
100 mm below the flange, so --z 110 means fingertips 10 mm above the base mounting surface.
Cycle times use the spec joint speeds x OVRD and SPD for straight lines, plus --accel-time per
move; the real controller's acceleration ramps are not known, so treat them as lower bounds.
"""
import argparse
import math
import os
import sys

import numpy as np

from rv2aj_melfa import kinematics as kin
from rv2aj_melfa import workspace as ws


def chain_points(q):
    """Planar (r, z) points of base, shoulder, elbow, wrist, flange for joints q (deg), J1 = 0."""
    j2, j3, j5 = (math.radians(v) for v in q[1:4])
    pts = [(0.0, 0.0), (0.0, ws.L1)]
    r, z = 0.0, ws.L1
    for length, ang in ((ws.L2, j2), (ws.L3, j2 + j3), (ws.L4, j2 + j3 + j5)):
        r, z = r + length * math.sin(ang), z + length * math.cos(ang)
        pts.append((r, z))
    return np.array(pts)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default='rv2aj_workspace', help='output directory')
    ap.add_argument('--z', type=float, default=110.0, help='working height of the flange (mm, tool down)')
    ap.add_argument('--pick', nargs=2, type=float, default=[250.0, 0.0], metavar=('X', 'Y'),
                    help='pick point for the cycle-time map (mm)')
    ap.add_argument('--approach', type=float, default=60.0, help='approach / retreat height (mm)')
    ap.add_argument('--ovrd', type=float, default=100.0, help='speed override OVRD (%%)')
    ap.add_argument('--spd', type=float, default=500.0, help='straight-line speed SPD (mm/s)')
    ap.add_argument('--grip-wait', type=float, default=0.3, help='DLY after HCLOSE / HOPEN (s)')
    ap.add_argument('--accel-time', type=float, default=0.0,
                    help='extra time per move for acceleration + braking (s); unknown for the real robot')
    ap.add_argument('--step', type=float, default=20.0, help='grid step for the top view / cycle map (mm)')
    ap.add_argument('--rviz', action='store_true', help='publish the cycle map as RViz markers and keep running')
    args = ap.parse_args(argv)

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap

    os.makedirs(args.out, exist_ok=True)
    out = lambda name: os.path.join(args.out, name)  # noqa: E731

    # ---- side view ---------------------------------------------------------------------
    R, Z, any_b, down = ws.side_view()
    cat = np.where(down, 2, np.where(any_b, 1, 0))
    fig, ax = plt.subplots(figsize=(9, 7.5))
    ax.imshow(cat, origin='lower', extent=[R.min(), R.max(), Z.min(), Z.max()], aspect='equal',
              cmap=ListedColormap(['#ffffff', '#c6dbef', '#3182bd']), vmin=0, vmax=2, interpolation='nearest')
    for q, style, label in (([0, 0, 0, 0, 0], 'k-', 'home (all zero)'),
                            ([0, 21.19, 72.78, 86.03, 0], 'k--', 'real sample pose')):
        p = chain_points(q)
        ax.plot(p[:, 0], p[:, 1], style, lw=2, marker='o', ms=4, label=label)
    ax.axhline(0, color='#8c6d31', lw=1)
    ax.axhline(args.z, color='#d95f0e', lw=1, ls=':', label=f'working height z = {args.z:g} mm')
    ax.fill_between([-110, 110], -30, 0, color='#999999', label='robot base footprint (approx.)')
    ax.set_xlabel('distance from the J1 axis in the arm plane, mm (negative = reaching backwards)')
    ax.set_ylabel('height of the flange above the mounting face, mm')
    ax.set_title('RV-2AJ reachable flange positions (side view)\n'
                 'light: some tool angle   dark: tool pointing straight down')
    ax.legend(loc='lower left', fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out('side_view.png'), dpi=110)
    plt.close(fig)
    r_any, r_down = R[any_b].max(), R[down].max()
    z_any = Z[any_b].max()

    # ---- top view and cycle map ---------------------------------------------------------
    X, Y, ok = ws.top_view_tool_down(args.z, step=args.step)
    kw = dict(approach=args.approach, ovrd=args.ovrd, spd=args.spd, grip_wait=args.grip_wait)
    _, _, T = ws.cycle_time_map(tuple(args.pick), args.z, step=args.step, **kw)
    moves_per_cycle = 6
    T = T + moves_per_cycle * args.accel_time
    pick_ok = ws.pick_place_cycle(tuple(args.pick), tuple(args.pick), args.z, **kw) is not None

    def wedge(ax):
        for sign in (1, -1):                     # J1 = +-150 deg
            a = math.radians(150 * sign)
            ax.plot([0, 700 * math.cos(a)], [0, 700 * math.sin(a)], color='#636363', lw=1, ls='--')
        ax.add_patch(plt.Rectangle((-169, -93), 251, 186, color='#999999', alpha=0.6))
        ax.plot(*args.pick, marker='*', ms=16, color='#d95f0e', mec='k', label='pick point')

    step = args.step
    ext = [X.min() - step / 2, X.max() + step / 2, Y.min() - step / 2, Y.max() + step / 2]
    fig, ax = plt.subplots(figsize=(8, 7.5))
    ax.imshow(ok, origin='lower', extent=ext, cmap=ListedColormap(['#ffffff', '#3182bd']),
              vmin=0, vmax=1, interpolation='nearest')
    wedge(ax)
    ax.set_aspect('equal')
    ax.set_xlabel('x, mm (robot front)')
    ax.set_ylabel('y, mm')
    ax.set_title(f'Tool-down working area at flange height z = {args.z:g} mm\n'
                 f'dashed: J1 limits (+-150 deg); grey: base; blue: reachable')
    ax.grid(alpha=0.3)
    ax.legend(loc='lower left', fontsize=8)
    fig.tight_layout()
    fig.savefig(out('top_view.png'), dpi=110)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(8.5, 7.5))
    im = ax.imshow(np.ma.masked_invalid(T), origin='lower', extent=ext, cmap='viridis_r',
                   interpolation='nearest')
    if np.isfinite(T).sum() > 4:
        cs = ax.contour(X, Y, np.where(np.isfinite(T), T, np.nanmax(T)), levels=8, colors='w', linewidths=0.6)
        ax.clabel(cs, fmt='%.1f s', fontsize=7)
    wedge(ax)
    fig.colorbar(im, ax=ax, label='cycle time, s')
    ax.set_aspect('equal')
    ax.set_xlabel('x, mm')
    ax.set_ylabel('y, mm')
    ax.set_title(f'Pick-and-place cycle time from {tuple(args.pick)} to each place point\n'
                 f'z = {args.z:g} mm, approach {args.approach:g} mm, OVRD {args.ovrd:g} %, SPD {args.spd:g} mm/s, '
                 f'grip wait {args.grip_wait:g} s', fontsize=10)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out('cycle_time.png'), dpi=110)
    plt.close(fig)

    with open(out('workspace.csv'), 'w') as f:
        f.write('x_mm,y_mm,z_mm,reachable_tool_down,cycle_time_s\n')
        for x, y, r, t in zip(X.ravel(), Y.ravel(), ok.ravel(), T.ravel()):
            f.write(f'{x:.0f},{y:.0f},{args.z:g},{int(r)},{"" if np.isnan(t) else f"{t:.3f}"}\n')

    finite = T[np.isfinite(T)]
    area = ok.sum() * (step / 1000.0) ** 2
    lines = [
        'RV-2AJ workspace summary',
        '',
        f'Max reach of the flange from the J1 axis, any tool angle : {r_any:.0f} mm',
        f'Max reach with the tool pointing down                     : {r_down:.0f} mm (spec: 410 mm)',
        f'Max flange height                                         : {z_any:.0f} mm',
        f'{"Tool-down working area at z = " + format(args.z, "g") + " mm":58s}: {area:.3f} m2',
        '',
        f'Pick point {tuple(args.pick)}: {"reachable" if pick_ok else "NOT reachable (no cycle map)"}',
    ]
    if finite.size:
        i_best = np.nanargmin(np.where(np.isfinite(T), T, np.inf))
        i_worst = np.nanargmax(np.where(np.isfinite(T), T, -np.inf))
        lines += [
            f'Cycle time: fastest {finite.min():.2f} s (place at {X.ravel()[i_best]:.0f}, {Y.ravel()[i_best]:.0f}), '
            f'median {np.median(finite):.2f} s, slowest {finite.max():.2f} s '
            f'(place at {X.ravel()[i_worst]:.0f}, {Y.ravel()[i_worst]:.0f})',
            f'  -> about {3600 / np.median(finite):.0f} cycles per hour at the median',
        ]
    lines += [
        '',
        'Assumptions: spec joint speeds (J1 180, J2 90, J3 135, J5 180, J6 210 deg/s) x OVRD; straight',
        f'lines at SPD; {args.accel_time:g} s added per move for acceleration (real value unknown);',
        'tool pointing down; MELFA structure flags (6,0) for the cycle map. Collisions with the',
        'surroundings are not checked here (use melfa_run with --floor for a specific program).',
    ]
    summary = '\n'.join(lines)
    with open(out('summary.txt'), 'w') as f:
        f.write(summary + '\n')
    print(summary)
    print(f'\nWrote side_view.png, top_view.png, cycle_time.png, workspace.csv, summary.txt to {os.path.abspath(args.out)}')

    if args.rviz:
        _publish_markers(X, Y, T, ok, args.z)


def _publish_markers(X, Y, T, ok, z_mm):
    import rclpy
    from geometry_msgs.msg import Point
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import ColorRGBA
    from visualization_msgs.msg import Marker, MarkerArray
    import matplotlib

    rclpy.init()
    node = rclpy.create_node('rv2aj_workspace_map')
    pub = node.create_publisher(MarkerArray, '/rv2aj_workspace/markers',
                                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    cmap = matplotlib.colormaps['viridis_r']
    finite = T[np.isfinite(T)]
    lo, hi = (finite.min(), finite.max()) if finite.size else (0.0, 1.0)
    m = Marker(type=Marker.CUBE_LIST, action=Marker.ADD, ns='cycle_time', id=0)
    m.header.frame_id = 'base_link'
    m.pose.orientation.w = 1.0
    step = abs(X[0, 1] - X[0, 0]) / 1000.0
    m.scale.x = m.scale.y = step * 0.9
    m.scale.z = 0.002
    for x, y, t, r in zip(X.ravel(), Y.ravel(), T.ravel(), ok.ravel()):
        if not r:
            continue
        m.points.append(Point(x=x / 1000.0, y=y / 1000.0, z=z_mm / 1000.0))
        if np.isnan(t):
            m.colors.append(ColorRGBA(r=0.6, g=0.6, b=0.6, a=0.5))
        else:
            c = cmap((t - lo) / max(hi - lo, 1e-6))
            m.colors.append(ColorRGBA(r=c[0], g=c[1], b=c[2], a=0.8))
    pub.publish(MarkerArray(markers=[m]))
    print('Publishing /rv2aj_workspace/markers (add a MarkerArray display in RViz). Ctrl+C to stop.')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass


if __name__ == '__main__':
    sys.exit(main())
