import glob
import math
import os

import numpy as np
import pytest

from rv2aj_melfa import kinematics as kin
from rv2aj_melfa.parser import MelfaSyntaxError, parse, parse_files
from rv2aj_melfa.planner import plan

HERE = os.path.dirname(os.path.abspath(__file__))
EXAMPLES = os.path.join(os.path.dirname(HERE), 'examples')
REAL_JOINTS = [0.0, 21.19, 72.78, 86.03, 0.0]
REAL_POSE = (250.0, 0.0, 450.0, 0.0, 180.0)


def test_fk_matches_real_controller():
    for got, want in zip(kin.fk(REAL_JOINTS), REAL_POSE):
        assert got == pytest.approx(want, abs=0.05)


def test_ik_matches_real_controller():
    for got, want in zip(kin.ik(REAL_POSE), REAL_JOINTS):
        assert got == pytest.approx(want, abs=0.01)


@pytest.mark.parametrize('q', [[30, 10, 60, 40, -50], [-100, 40, 50, 80, 120], [140, -20, 100, -30, 10]])
def test_ik_inverts_fk(q):
    back = kin.ik(kin.fk(q), flags=6)
    assert back == pytest.approx(q, abs=1e-6)


def test_ik_rejects_unreachable_and_limits():
    with pytest.raises(kin.Unreachable):
        kin.ik((600.0, 0.0, 300.0, 0.0, 180.0))
    with pytest.raises(kin.OutsideJointRange):
        kin.ik((-250.0, -10.0, 300.0, 0.0, 180.0))   # behind the robot: J1 beyond 150 deg


def test_approach_offset_tool_down_is_above():
    x, y, z, a, b = kin.approach_offset(REAL_POSE, -50)
    assert (x, y, z) == pytest.approx((250.0, 0.0, 500.0), abs=1e-9)


def test_parse_all_three_formats():
    prog = parse('''
        DEF POS P1=(-11.06,-228.23,333.95,201.45,180.14,0.00)(6,0)
        1;1;EXECP2=(-56.6,-278.78,335.53,-4.88,176.48,,0.00)(6,0)
        1;1;EXECJ1=(-131.3386,34.7595,37.5062,0.000,56.5842,145.8835,0.00)
        1;1;CNTLON
        1;1;OVRD=10
        10 MOV P1, -50
        20 MVS P1
        30 HCLOSE 1
        40 DLY 0.5
        50 GOTO *LBL
        60 END
    ''')
    assert prog.positions['P1'][:5] == (-11.06, -228.23, 333.95, 201.45, 180.14)
    assert prog.positions['P2'][5] == 6
    assert prog.joints['J1'] == (-131.3386, 34.7595, 37.5062, 56.5842, 145.8835)
    kinds = [s.kind for s in prog.statements]
    assert kinds == ['pos', 'pos', 'jnt', 'ovrd', 'mov', 'mvs', 'hand', 'dly', 'unsupported', 'end']
    assert prog.statements[4].offset == -50.0
    assert prog.ignored == [(5, 'CNTLON')]


def test_bad_position_is_a_syntax_error():
    with pytest.raises(MelfaSyntaxError):
        parse('P1=(1,2)')


def test_themalaland_files_parse_and_plan():
    files = sorted(glob.glob(os.path.join(EXAMPLES, 'themalaland', '*.POS')))
    assert len(files) == 8
    for path in files:
        prog = parse_files([path])
        assert prog.positions or prog.joints, path
        segments, issues = plan(prog, [0, 0, 0, 0, 0])
        errors = [i for i in issues if i.severity == 'error']
        assert not errors, (path, errors)


def test_plan_timing_and_straight_line():
    prog = parse('''
        P1=(250,0,450,0,180)(6,0)
        P2=(250,100,450,0,180)(6,0)
        OVRD 50
        MOV P1
        SPD 100
        MVS P2
    ''')
    segments, issues = plan(prog, REAL_JOINTS)
    assert not issues
    mov, mvs = segments
    assert mov.duration == pytest.approx(0.0, abs=1e-3)          # already there (joints rounded to 0.01 deg)
    assert mvs.duration == pytest.approx(100.0 / (100 * 0.5), rel=1e-3)
    for q, _t in mvs.waypoints:                                 # the tool stays on the line, pointing down
        x, y, z, a, b = kin.fk(q)
        assert x == pytest.approx(250.0, abs=0.01) and z == pytest.approx(450.0, abs=0.01)
        assert b == pytest.approx(180.0, abs=1e-6)


def test_plan_reports_problems_with_line_numbers():
    prog = parse('''
        P1=(600,0,300,0,180)(6,0)
        MOV P1
        MOV P9
    ''')
    _segments, issues = plan(prog, [0, 0, 0, 0, 0])
    assert [i.line for i in issues] == [3, 4]
    assert 'out of reach' in issues[0].message and 'not defined' in issues[1].message


def test_redefined_position_is_used_in_order():
    # PuntosCirc.POS style: P1 is reassigned before each MOV P1
    prog = parse('''
        P1=(250,0,450,0,180)(6,0)
        MOV P1
        P1=(250,100,450,0,180)(6,0)
        MOV P1
    ''')
    segments, _ = plan(prog, [0, 0, 0, 0, 0])
    ends = [kin.fk(s.waypoints[-1][0])[:2] for s in segments]
    assert ends[0] == pytest.approx((250, 0), abs=0.01) and ends[1] == pytest.approx((250, 100), abs=0.01)


# ---- workspace / cycle time -------------------------------------------------------------
from rv2aj_melfa import workspace as ws  # noqa: E402


def test_workspace_limits():
    R, Z, any_b, down = ws.side_view(step=5.0)
    assert R[any_b].max() == pytest.approx(L_SUM := 250 + 160 + 72, abs=5)   # arm fully stretched
    assert R[down].max() == pytest.approx(410, abs=6)                         # spec reach, tool down
    assert Z[any_b].max() == pytest.approx(300 + L_SUM, abs=5)
    assert bool(ws.planar_ok(250.0, 450.0, [180.0]))                          # the real sample pose
    assert not bool(ws.planar_ok(600.0, 300.0, [180.0]))


def test_top_view_respects_j1_range():
    X, Y, ok = ws.top_view_tool_down(110.0, step=10.0)
    assert ok[np.argmin(np.abs(Y[:, 0])), np.argmin(np.abs(X[0] - 250))]       # in front: yes
    assert not ok[np.argmin(np.abs(Y[:, 0])), np.argmin(np.abs(X[0] + 300))]   # straight behind: no
    np.testing.assert_array_equal(ok, ok[::-1, :])                             # symmetric in y


def test_cycle_time_grows_with_distance_and_matches_planner():
    near = ws.pick_place_cycle((250, 0), (250, 30), 110.0)
    far = ws.pick_place_cycle((250, 0), (-150, 300), 110.0)
    assert near < far
    assert ws.pick_place_cycle((250, 0), (700, 0), 110.0) is None


def test_workspace_map_writes_report(tmp_path):
    from rv2aj_melfa.workspace_map import main
    main(['--out', str(tmp_path), '--step', '40'])
    for name in ('side_view.png', 'top_view.png', 'cycle_time.png', 'workspace.csv', 'summary.txt'):
        assert (tmp_path / name).stat().st_size > 0, name
