"""Planted faults for rule 2's tests: arms built from stored dumps and fixture patches, the
synthetic end link scorer-3's tests used, the stored gen-v3 dumps, and small edits of a plan's
geometry (frames, the last module, obstacles, an edited URDF)."""
import copy
import gzip
import json
import math
import os
import tempfile
import xml.etree.ElementTree as ET

from checker.common.arm import LoadedArm
from checker.common.collision import Prim
from checker.common.proxies import Part
from checker.common.testing import (arm_of, judged_against, load_fixture, patched_dump,
                                    stored_arm, stored_dump)
from checker.common.transforms import I3, add, col, frame_of, mm, mul
from checker.common.urdf import Urdf
from checker.rule2_matches_robot import check, gripper_mount

RULE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GEN_V3 = os.path.join(RULE_DIR, 'tests', 'fixtures', 'dumps_gen_v3')
FLIP_ABOUT_X = ((1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0))
_V3 = {}


def gen_v3_dump(key):
    """A fresh copy of the stored gen-v3 plan of `key` (yam, franka_panda)."""
    if key not in _V3:
        with gzip.open(os.path.join(GEN_V3, key + '.plan.json.gz'), 'rt') as fh:
            _V3[key] = json.load(fh)
    return copy.deepcopy(_V3[key])


# Where the corpus locating pin (flange_pin_direction, EXO-822) falls on each drilled gen-v3
# mount face (the last module's frame at home), measured once and kept as data: UR5e's flange -z
# (tool0 -y, the tool connector) is A6's -y; Panda's link8 +x is A7's +x; iiwa 14's flange -x is
# A7's -x. 25 mm out: half the 50 mm pitch circle.
PIN_PLACE = {'ur5e': (0.0, -25.0), 'franka_panda': (25.0, 0.0), 'kuka_iiwa14': (-25.0, 0.0)}


def planned_drilled(key):
    """A gen-v3 plan drilled for its robot's flange pattern, as planned (Panda's end link taken
    as planned: its planner refused it for the 60 x 80 x 100 mm tool box at the reference pose,
    which is not rule 2): four M6 bores at 45 deg off the planner's reference axis, its dowel
    pin 22.5 deg off that axis, channels over the rotor screws at 0, 90, 180, 270 deg."""
    d = gen_v3_dump(key)
    d['end_link'].update(status='planned', reason=None)
    return d


def bored_block(R, rb, n=24):
    """A mount block bored through as generator v5 draws one (EXO-916 4): n convex ring
    sectors from rb (each inner edge a chord of the bore circle pushed out to touch it) to R,
    its outer outline and its bore record."""
    pieces = []
    for k in range(n):
        a0, a1 = 2.0 * math.pi * k / n, 2.0 * math.pi * (k + 1) / n
        rr = rb / math.cos((a1 - a0) / 2.0)
        pieces.append([[R * math.cos(a0 + (a1 - a0) * i / 3.0),
                        R * math.sin(a0 + (a1 - a0) * i / 3.0)] for i in range(4)] +
                      [[rr * math.cos(a1), rr * math.sin(a1)], [rr * math.cos(a0),
                                                                 rr * math.sin(a0)]])
    ring = [[R * math.cos(math.radians(a)), R * math.sin(math.radians(a))]
            for a in range(0, 360, 5)]
    bore = {'x': 0.0, 'y': 0.0, 'r': rb, 'inner_xy': [
        [rb * math.cos(2.0 * math.pi * k / 72.0), rb * math.sin(2.0 * math.pi * k / 72.0)]
        for k in range(72)]}
    return {'pieces_xy': pieces, 'outline_xy': ring, 'bore': bore, 'kind': 'bore'}


def drilled(key):
    """The same plan drilled right for rule 2: the pin hole (6 mm) at its corpus place, for
    the iiwa the seven bores at the pin plus 45 k deg, on a block bored for the 31.5 mm H7
    recess and as wide as the robot's 63 mm face (the planned channels run through the pin's
    place; where they should turn is rule 5's)."""
    d = planned_drilled(key)
    E = d['end_link']
    E['mount'].update(bored_block(31.6, 15.75))
    px, py = PIN_PLACE[key]
    E['mount']['pin'] = {'x': px, 'y': py, 'r': 3.0}
    if key == 'kuka_iiwa14':
        pin = math.degrees(math.atan2(py, px))
        E['mount']['holes'] = [{'x': 25.0 * math.cos(math.radians(pin + 45.0 * k)),
                                'y': 25.0 * math.sin(math.radians(pin + 45.0 * k)), 'r': 4.05}
                               for k in range(1, 8)]
    for h in E['mount'].get('holes') or []:
        h.setdefault('depth', 10.0)        # as deep as generator v5 drills (EXO-1001: a missing
    return d                               # depth on an ISO flange hole is NOT CHECKED)


def drilled_panda():
    """gen-v3 Panda drilled right (`drilled`): rule 2 passes it."""
    return drilled('franka_panda')


def fixture_arm(name):
    """The arm an audit's patch fixture describes (tests/fixtures/<name>.patch.json)."""
    fx = load_fixture(RULE_DIR, name + '.patch.json')
    return arm_of(patched_dump(fx), fx['base']['arm'])


def codes(result):
    return [r.code for r in result.reasons]


def codes_of(result, prefix):
    return [c for c in codes(result) if c.startswith(prefix)]


def texts(result, code):
    """The sentences of every reason with this code."""
    return [r.text for r in result.reasons if r.code == code]


def checked(dump, key=None):
    """Rule 2 on an edited dump."""
    return check(arm_of(dump, key))


def as_iso(dump, key=None):
    """An arm of `dump` whose corpus tool interface is planted as an ISO 9409-1 flange: 2c's
    full check of the interface on any arm (EXO-988: the real non-ISO arms get a manual
    adapter, their parts reported, not judged)."""
    base = arm_of(dump, key)
    ti = base.entry.get('tool_interface')
    if not isinstance(ti, dict):
        return base
    return LoadedArm(dump, base.urdf, dict(base.entry, tool_interface=dict(
        ti, kind=gripper_mount.ISO_KIND)))


def checked_iso(dump, key=None):
    """Rule 2 on an edited dump, its interface planted as an ISO 9409-1 flange (`as_iso`)."""
    return check(as_iso(dump, key))


def with_entry(dump, key, **fields):
    """An arm of `dump` judged with the corpus entry of `key` changed (a test's corpus)."""
    base = arm_of(dump, key)
    return LoadedArm(dump, base.urdf, dict(base.entry, **fields))


def with_interface(dump, key, **parts):
    """An arm of `dump` judged with its corpus tool_interface changed part by part (None for
    the whole record: the arm is then judged at its flange, as one the corpus records none
    for)."""
    base = arm_of(dump, key)
    if parts.get('record', 1) is None:
        ti = None
    else:
        ti = copy.deepcopy(base.entry.get('tool_interface'))
        ti.update(dict((k, v) for k, v in parts.items() if k != 'confidence'))
        ti['confidence'] = dict(ti.get('confidence') or {}, **(parts.get('confidence') or {}))
    return LoadedArm(dump, base.urdf, dict(base.entry, tool_interface=ti))


def without_interface(dump, key):
    """An arm of `dump` judged as if the corpus recorded no tool interface for it."""
    return with_interface(dump, key, record=None)


def gen_v5_dump(key):
    """A fresh copy of the stored generator v5 plan of `key` (checker.common.testing)."""
    return stored_dump(key, 'gen-v5')


HOLE_CODES = ('R2c flange pattern not drilled', 'R2c flange holes not at the pattern',
              'R2c flange hole not the thread\'s size', 'R2c flange hole not in material',
              'R2c pin hole not at its place', 'R2c pin hole not the pin\'s size',
              'R2c radial hole not drilled', 'R2c plain hole not its size')


def hole_codes(result):
    """The codes of a result about the interface's holes and pin only."""
    return [r.code for r in result.reasons if r.code in HOLE_CODES]


def with_urdf_edit(dump, key, edit):
    """An arm of `dump` judged against a copy of its URDF changed by `edit(xml root)`; the dump
    is stamped with the copy's hash (checker.common.testing.judged_against)."""
    base = arm_of(copy.deepcopy(dump), key)
    tree = ET.parse(base.urdf_path)
    edit(tree.getroot())
    path = os.path.join(tempfile.mkdtemp(prefix='rule2_test_'), 'edited.urdf')
    tree.write(path, encoding='utf-8')
    return LoadedArm(judged_against(dump, path), Urdf(path), base.entry, urdf_path=path)


def module(dump, label):
    return [m for m in dump['modules'] if m['label'] == label][0]


def link(dump, name):
    return [L for L in dump['links'] if L['name'] == name][0]


def frame_record(T):
    return {'R': [list(r) for r in T[0]], 't': list(T[1])}


def records_on(dump, t):
    """The link and end link records whose frame_a sits at origin t (the parts on that rotor)."""
    out = [L for L in dump['links'] + [dump.get('end_link') or {}] if L.get('frame_a')]
    return [L for L in out if max(abs(a - b) for a, b in zip(L['frame_a']['t'], t)) < 1e-6]


def set_module_rotation(dump, label, R):
    """Give module `label` the rotation R (rows), and every pad on its rotor the same."""
    m = module(dump, label)
    for L in records_on(dump, m['t']):
        L['frame_a']['R'] = [list(r) for r in R]
    m['R'] = [list(r) for r in R]
    return dump


def tilted(dump, label, deg, z_length=1.0):
    """Module `label` turned `deg` about its own x, its z column made `z_length` long (1: a
    rotation; 1 / cos(deg): a stretched frame whose z dot the URDF axis reads 1)."""
    R, _t = frame_of(module(dump, label))
    a = math.radians(deg)
    R = mm(R, ((1.0, 0.0, 0.0), (0.0, math.cos(a), -math.sin(a)), (0.0, math.sin(a), math.cos(a))))
    return set_module_rotation(dump, label, [[R[i][0], R[i][1], R[i][2] * z_length]
                                             for i in range(3)])


def panda_with_end_link(face=107.0, status='planned', stop=True):
    """gen-v0 Panda with a gen-v2 end link on A7's rotor (scorer-3's tests, EndLink.make): pad
    r 26, a stop block that engages the joint stop (4.95 mm radially, 3.2 axially), a mount block
    of a 14 x 14 hub and four corner pieces whose top face is at z `face` of A7's frame. The
    robot flange (panda_link8) lies at z 107 there. Its face is blank."""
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


def with_obstacle(arm, centre, half=1.0):
    """The arm with a planted cube of half side `half` at world `centre` on the last body."""
    arm.model.add_part(Part('planted.cube', arm.model.n, [Prim('box', (half, half, half), I3,
                                                                centre)], None, 'ribbon'))
    return arm


def flange_point(arm, out_mm, side_mm=0.0):
    """A world point `out_mm` out of the robot flange along its outward normal and `side_mm`
    across it (along the flange frame's first axis square to the normal)."""
    from checker.common.flange import flange_frame, flange_normal
    R, o = flange_frame(arm.urdf, arm.entry)
    n = flange_normal(arm.urdf, arm.entry)[0]
    across = max((col(R, k) for k in range(3)), key=lambda v: 1.0 - abs(sum(a * b for a, b in
                                                                           zip(v, n))))
    return add(add(o, mul(n, out_mm)), mul(across, side_mm))
