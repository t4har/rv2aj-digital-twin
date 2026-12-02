import pytest

from rv2aj_melfa.parser import parse
from rv2aj_melfa.planner import plan
from rv2aj_web import sequence as seq

READY = [0.0, 21.19, 72.78, 86.03, 0.0]          # X250 Y0 Z450, tool down
LOWER = [0.0, 32.0, 84.0, 64.0, 0.0]
PICK_AND_PLACE = [
    {'type': 'grip', 'close': False},
    {'type': 'move', 'name': 'P1', 'path': 'joint', 'joints': READY},
    {'type': 'move', 'name': 'P2', 'path': 'line', 'joints': LOWER},
    {'type': 'grip', 'close': True},
    {'type': 'wait', 'seconds': 0.3},
    {'type': 'move', 'name': 'P1', 'path': 'line', 'joints': READY},
    {'type': 'grip', 'close': False},                # gripper action at the very end
]


def test_validate_cleans_and_rejects():
    steps = seq.validate(PICK_AND_PLACE)
    assert [s['type'] for s in steps] == ['grip', 'move', 'move', 'grip', 'wait', 'move', 'grip']
    assert seq.validate([{'type': 'move', 'name': 'a b;c', 'joints': READY}])[0]['name'] == 'abc'
    for bad in ([], [{'type': 'fly'}], [{'type': 'move', 'joints': [1, 2]}],
                [{'type': 'wait', 'seconds': -1}], [{'type': 'move', 'joints': READY, 'path': 'arc'}],
                [{'type': 'move', 'joints': [0, 0, 0, 0, float('nan')]}]):
        with pytest.raises(seq.StepError):
            seq.validate(bad)


def test_every_step_maps_to_its_segments_in_order():
    steps = seq.validate(PICK_AND_PLACE)
    text, line_step = seq.to_melfa(steps, 40)
    segments, issues = plan(parse(text), READY)
    assert not [i for i in issues if i.severity == 'error'], issues
    assert [line_step[s.line] for s in segments] == [0, 1, 2, 3, 4, 5, 6]
    assert [s.kind for s in segments] == ['hand', 'move', 'move', 'hand', 'wait', 'move', 'hand']
    assert segments[3].close and not segments[6].close
    assert segments[2].waypoints[-1][0] == pytest.approx(LOWER, abs=1e-3)


def test_speed_sets_override():
    steps = seq.validate(PICK_AND_PLACE[1:3])
    slow = plan(parse(seq.to_melfa(steps, 10)[0]), [0, 0, 0, 0, 0])[0]
    fast = plan(parse(seq.to_melfa(steps, 100)[0]), [0, 0, 0, 0, 0])[0]
    assert slow[0].duration == pytest.approx(fast[0].duration * 10, rel=1e-6)


def test_joint_limit_is_reported_on_its_step():
    steps = seq.validate([{'type': 'move', 'joints': READY}, {'type': 'move', 'joints': [0, 0, 200, 0, 0]}])
    text, line_step = seq.to_melfa(steps, 50)
    _segments, issues = plan(parse(text), READY)
    assert [line_step[i.line] for i in issues if i.severity == 'error'] == [1]


def test_repeat_plans_the_next_cycle_from_where_the_first_ends():
    steps = seq.validate([{'type': 'move', 'joints': READY}, {'type': 'move', 'joints': LOWER},
                          {'type': 'move', 'joints': READY}, {'type': 'grip', 'close': True}])
    first, again, issues = seq.plan_program(steps, 0, [0, 0, 0, 0, 0], 50, repeat=0)
    assert not issues
    assert [k for _s, k in first] == [0, 1, 2, 3] and [k for _s, k in again] == [0, 1, 2, 3]
    assert again[0][0].duration == pytest.approx(0.0)           # already at the first waypoint: no motion
    assert first[0][0].duration > 0.1
    once = seq.plan_program(steps, 0, [0, 0, 0, 0, 0], 50, repeat=1)
    assert once[1] == []
    late = seq.plan_program(steps, 2, READY, 50, repeat=3)         # "start at" step 3, then whole cycles
    assert [k for _s, k in late[0]] == [2, 3] and [k for _s, k in late[1]] == [0, 1, 2, 3]


def _examples():
    import json
    import os
    path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'static', 'examples.json')
    with open(path) as f:
        return json.load(f)['examples']


@pytest.mark.parametrize('example', _examples(), ids=lambda e: e['id'])
def test_examples_plan_cleanly_and_move_without_stopping(example):
    trajectory = pytest.importorskip('rv2aj_driver.trajectory')
    raw = [{'type': 'grip', 'close': s['type'] == 'close'} if s['type'] in ('open', 'close') else s
           for s in example['steps']]
    steps = seq.validate(raw)
    for start_q in ([0, 0, 0, 0, 0], READY):
        first, again, issues = seq.plan_program(steps, 0, start_q, 30, example['repeat'])
        assert not issues, issues
        for seg, k in first + again:
            if seg.kind == 'move' and seg.duration > 1e-3:
                # the serial driver sends a path this close to a straight joint move as ONE MOV
                assert trajectory.straight_path_deviation([q for q, _t in seg.waypoints]) <= 2.0, (example['id'], k)
    assert (again != []) == (example['repeat'] != 1)
    for s in example['steps']:
        if s['type'] == 'move':
            assert s['tool'] == pytest.approx(list(seq.kin.fk(s['joints'])), abs=0.1)
            assert s['tool'][2] >= 190.0, s['name']                 # flange well above the table


def test_export_is_a_valid_program_that_reaches_the_same_joints():
    steps = seq.validate(PICK_AND_PLACE)
    text = seq.export_melfa(steps, 30, 'pick & place')
    assert text.splitlines()[2].startswith('10 OVRD 30') and text.rstrip().endswith('END')
    assert 'MVS P3' in text and 'MOV J2' in text and text.count('HOPEN 1') == 2
    segments, issues = plan(parse(text), READY)
    assert not [i for i in issues if i.severity == 'error'], issues
    moves = [s for s in segments if s.kind == 'move']
    assert moves[1].waypoints[-1][0] == pytest.approx(LOWER, abs=0.05)
    assert seq.flags_of(READY) == 6
