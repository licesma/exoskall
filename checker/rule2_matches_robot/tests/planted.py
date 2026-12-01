"""Planted faults for rule 2's tests: arms built from stored dumps and fixture patches, the
synthetic end link scorer-3's tests used, and small edits of a plan's geometry."""
import os

from checker.common.testing import arm_of, load_fixture, patched_dump, stored_arm, stored_dump
from checker.common.transforms import add, col, frame_of, mm, mul
from checker.rule2_matches_robot import check

RULE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FLIP_ABOUT_X = ((1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0))


def fixture_arm(name):
    """The arm an audit's patch fixture describes (tests/fixtures/<name>.patch.json)."""
    fx = load_fixture(RULE_DIR, name + '.patch.json')
    return arm_of(patched_dump(fx), fx['base']['arm'])


def codes(result):
    return [r.code for r in result.reasons]


def texts(result, code):
    """The sentences of every reason with this code."""
    return [r.text for r in result.reasons if r.code == code]


def checked(dump, key=None):
    """Rule 2 on an edited dump."""
    return check(arm_of(dump, key))


def module(dump, label):
    return [m for m in dump['modules'] if m['label'] == label][0]


def link(dump, name):
    return [L for L in dump['links'] if L['name'] == name][0]


def frame_record(T):
    return {'R': [list(r) for r in T[0]], 't': list(T[1])}


def panda_with_end_link(face=107.0, status='planned', stop=True):
    """gen-v0 Panda with a gen-v2 end link on A7's rotor (scorer-3's tests, EndLink.make): pad
    r 26, a stop block that engages the joint stop (4.95 mm radially, 3.2 axially), a mount block
    of a 14 x 14 hub and four corner pieces whose top face is at z `face` of A7's frame. The
    robot flange (panda_link8) lies at z 107 there."""
    d = stored_dump('franka_panda')
    F = frame_of(module(d, 'A7'))
    hub = [[-7.0, -7.0], [7.0, -7.0], [7.0, 7.0], [-7.0, 7.0]]
    corners = []
    for sx in (1, -1):
        for sy in (1, -1):
            pc = [[sx * x, sy * y] for x, y in ((10.5, 10.5), (20.0, 10.5), (20.0, 20.0),
                                                (10.5, 20.0))]
            corners.append(pc if sx * sy > 0 else pc[::-1])
    d['end_link'] = {
        'name': 'end_A7', 'a': 'A7', 'joint': 'panda_joint7', 'status': status,
        'reason': None if status == 'planned' else 'planted refusal',
        'frame_a': frame_record(F), 'pad': {'r': 26.0, 'z': [0.0, 8.0]},
        'stop_block': None if not stop else {'centre_deg': -10.0, 'half_deg': 5.0,
                                             'r_in': 20.0, 'r_out': 26.0, 'z': [-3.6, 0.0]},
        'mount': {'outline_xy': hub, 'pieces_xy': [hub] + corners, 'z': [8.0, face]}}
    return d


def slide_last_module(d, along, mm_, turn_over=False):
    """Move the last module and its end link `mm_` along the world vector `along`; with
    `turn_over` also turn it over (module z reversed, the opposite legal axis sign)."""
    m = d['modules'][-1]
    R, t = frame_of(m)
    if turn_over:
        R = mm(R, FLIP_ABOUT_X)
        m['axis_sign'] = -m['axis_sign']
    T = (R, add(t, mul(along, mm_)))
    m['R'], m['t'] = frame_record(T)['R'], frame_record(T)['t']
    d['end_link']['frame_a'] = frame_record(T)
    return d

