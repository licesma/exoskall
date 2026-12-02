"""Rule 5 tests: one per CHECKLIST.md line (test_R5_NN_...), each a planted fault caught by
reason code AND verdict, or a valid arm that must pass, on the stored dumps
(checker.common.testing), the audits' fixtures (fixtures/*.patch.json) and the reviewers'
reproductions (fixtures/audit_scripts/codex_exo651, fable_exo652). Faults are isolated: one
face, one bound, one threshold at a time, so a check that skips one of them is caught.

    python3 -I -m unittest discover -s checker/rule5_printable -t .

The first measurement of a plate costs seconds (common.boundary.outline_deviation_mm); a
plate the tests reuse is measured once.
"""
import copy
import json
import math
import os
import unittest

from shapely.geometry import Point, Polygon

from checker.common.collision import Prim
from checker.common.proxies import OUTLINE_TOL_MM, Part
from checker.common.results import FAIL, NOT_CHECKED, PASS, VERDICTS, RuleResult
from checker.common.ribbon import arc_info, seg_tangent
from checker.common.testing import (arm_of, documented_joint_stops, load_fixture, patched_dump,
                                    scalloped, stored_arm, stored_dump)
from checker.common.transforms import add, col, cross, mm, mul, rod, sub, unit, xf
from checker.rule5_printable import RULE, TITLE, check
from checker.rule5_printable.check import (MEAS_TOL_MM, NOT_COVERED, OUTLINE_AGREE_TOL_MM,
                                           REASONS, WEB_MIN_MM)
from checker.rule5_printable.parts import printed_parts

RULE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STOP_ROOT = 'R5 stop root chord under 3.0'
WEB, RING, HEAD = 'R5 web under 3.0', 'R5 screw ring under 2.0', 'R5 plate or wall on a screw head'
WALL, SECTION, BEND = ('R5 counterbore wall under 1.0', 'R5 section side under 3.0',
                       'R5 bend radius')
OUTLINES, UNPLACED = 'R5 outlines disagree', 'R5 part not on its modules'
_STORED = {}


def stored_result(key, gen='gen-v0'):
    """Rule 5 on a stored dump as planned (kept: several tests read the same one)."""
    if (key, gen) not in _STORED:
        _STORED[key, gen] = check(stored_arm(key, gen))
    return _STORED[key, gen]


def fixture_result(name):
    """Rule 5 on an audit's edited dump (fixtures/<name>)."""
    fx = load_fixture(RULE_DIR, name)
    return check(arm_of(patched_dump(fx), fx['base']['arm']))


def dump_result(dump, key):
    return check(arm_of(dump, key))


def found(result, code, part=None):
    """The reasons of `result` with this code (on this part): its failures, or what it could
    not check (on a FAIL those are in information['not_checked'])."""
    reasons = [(r.code, r.numbers, r.text) for r in result.reasons]
    reasons += [(r['code'], r['numbers'], r['text'])
                for r in result.information.get('not_checked', [])
                if result.verdict == FAIL]
    return [Found(c, n, t) for c, n, t in reasons
            if c == code and (part is None or n.get('part') == part)]


class Found(object):
    """A reason as the tests read it: code, numbers, text."""

    def __init__(self, code, numbers, text):
        self.code, self.numbers, self.text = code, numbers, text


def link(dump, name):
    return [L for L in dump['links'] if L['name'] == name][0]


def scale_plate(dump, name, k):
    """A link's plate outline (polygon and exact segments) scaled by k about its origin."""
    P = link(dump, name)['plate']
    P['outline_xy'] = [[x * k, y * k] for x, y in P['outline_xy']]
    for sg in P['outline']:
        for key in ('p0', 'pm', 'p1', 'c'):
            if key in sg:
                sg[key] = [sg[key][0] * k, sg[key][1] * k]
        if 'r' in sg:
            sg['r'] *= k


def tilt_plate(dump, name, deg):
    """A link's plate frame turned `deg` about its own x axis (its outline turns with it)."""
    P = link(dump, name)['plate']
    R = tuple(tuple(r) for r in P['R'])
    P['R'] = [list(r) for r in mm(rod(col(R, 0), math.radians(deg)), R)]


def chord_pad(dump, name, x, r=26.0):
    """A link's round pad cut by a chord at x (pad module frame), as the generator's EXO-181
    chord: the circle from the chord round, and the chord itself, as a polygon."""
    a = math.degrees(math.acos(x / r))
    pts = [(r * math.cos(math.radians(t)), r * math.sin(math.radians(t)))
           for t in [a + (360.0 - 2 * a) * k / 180.0 for k in range(181)]]
    link(dump, name)['pad']['outline_xy'] = [list(p) for p in pts]


def panda_end_link(hub_half=7.0, solid=False, mount=None):
    """gen-v0 Panda with an end link on its last rotor: scorer-3's EndLink.make (a hub of half
    width `hub_half` and four corner blocks leave a slot over each rotor screw; `solid` makes
    the mount one 44 x 44 block), or the given `mount` record."""
    d = stored_dump('franka_panda')
    F = arm_of(copy.deepcopy(d), 'franka_panda').model.frames[-1]
    h = hub_half
    hub = [[-h, -h], [h, -h], [h, h], [-h, h]]
    corners = [[[sx * x, sy * y] for x, y in ((10.5, 10.5), (20.0, 10.5), (20.0, 20.0),
                                              (10.5, 20.0))] for sx in (1, -1) for sy in (1, -1)]
    corners = [pc if (pc[1][0] - pc[0][0]) * (pc[2][1] - pc[1][1]) > 0 else pc[::-1]
               for pc in corners]
    big = [[-22.0, -22.0], [22.0, -22.0], [22.0, 22.0], [-22.0, 22.0]]
    d['end_link'] = {
        'name': 'end_A7', 'a': 'A7', 'joint': 'panda_joint7', 'status': 'planned',
        'reason': None, 'frame_a': {'R': [list(r) for r in F[0]], 't': list(F[1])},
        'pad': {'r': 26.0, 'z': [0.0, 8.0]},
        'stop_block': {'centre_deg': -10.0, 'half_deg': 5.0, 'r_in': 20.0, 'r_out': 26.0,
                       'z': [-3.6, 0.0]},
        'mount': mount or {'outline_xy': big if solid else None,      # hub and corners are
                           'pieces_xy': [big] if solid else [hub] + corners,  # not one polygon
                           'z': [8.0, 107.0]}}
    return d


def gen_v3_end_link_on_panda(holes=None, pin=None):
    """gen-v0 Panda carrying the end link gen-v3 planned for it (fixtures/
    gen_v3_panda_end_link.json: pad r 31.15, the ISO 50-4-M6 holes, the moved pin), on its last
    rotor; `holes` and `pin` replace the planned ones."""
    with open(os.path.join(RULE_DIR, 'tests', 'fixtures', 'gen_v3_panda_end_link.json')) as fh:
        E = json.load(fh)['end_link']
    d = stored_dump('franka_panda')
    F = arm_of(copy.deepcopy(d), 'franka_panda').model.frames[-1]
    E = dict(E, status='planned', reason=None,
             frame_a={'R': [list(r) for r in F[0]], 't': list(F[1])})
    if holes is not None:
        E['mount']['holes'] = [{'x': x, 'y': y, 'r': r} for x, y, r in holes]
    if pin is not None:
        E['mount']['pin'] = {'x': pin[0], 'y': pin[1], 'r': pin[2]}
    d['end_link'] = E
    return d


def gen_v2_slots(dump, was, now, pieces_too=True):
    """gen-v2 YAM's end link with its slots leaving `now` mm (not `was`) from each rotor
    screw's axis to the block: the slot walls at +-now, the hub at 11 - now; in the outline and
    (unless told otherwise) in the convex pieces too."""
    mo = dump['end_link']['mount']
    moves = ((was, now), (11.0 - was, 11.0 - now))

    def move(v):
        for a, b in moves:
            if abs(abs(v) - a) < 1e-6:
                return math.copysign(b, v)
        return v
    keys = ('outline_xy', 'pieces_xy') if pieces_too else ('outline_xy',)
    for key in keys:
        if key == 'outline_xy':
            mo[key] = [[move(x), move(y)] for x, y in mo[key]]
        else:
            mo[key] = [[[move(x), move(y)] for x, y in pc] for pc in mo[key]]
    return dump


def add_solid(arm, body, prim):
    """A foreign solid fixed to a device body, added to the arm's proxy model."""
    arm.model.add_part(Part('planted', body, [prim], None, 'planted'))
    return arm


def box_in(frame, centre_local, half):
    return Prim('box', half, frame[0], xf(frame, centre_local))


def part_of(arm, name):
    return [p for p in printed_parts(arm.model) if p.name == name][0]


class Interface(unittest.TestCase):

    def test_returns_a_result_of_this_rule(self):
        for gen in ('gen-v0', 'gen-v2'):
            r = stored_result('yam', gen)
            self.assertIsInstance(r, RuleResult)
            self.assertEqual((r.rule, r.title), (RULE, TITLE))
            self.assertIn(r.verdict, VERDICTS)
            self.assertTrue(all(x.code in REASONS for x in r.reasons))
            self.assertEqual(r.not_checked[:len(NOT_COVERED)], list(NOT_COVERED))

    def test_fixtures_rebuild(self):
        for f in sorted(os.listdir(os.path.join(RULE_DIR, 'tests', 'fixtures'))):
            if f.endswith('.patch.json'):
                d = patched_dump(load_fixture(RULE_DIR, f))
                self.assertEqual(d['format'], 'exo-plan-dump/1', f)

    def test_no_plan_is_not_checked(self):
        d = stored_dump('piper')
        d['urdf_sha256'] = '0' * 64                      # a plan for another URDF
        r = dump_result(d, 'piper')
        self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, ['R5 no plan']))
        d = stored_dump('piper')
        del d['urdf_sha256']                             # nothing shows which URDF
        r = dump_result(d, 'piper')
        self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, ['R5 URDF not verified']))

    def test_no_plan_maps_onto_scorer3(self):
        # scorer-3 FAILED rule 5 on no plan; the checker cannot judge it (rule 1 fails it): the
        # parity adapter reads such a stored card as NOT CHECKED, code unchanged
        from checker.rule5_printable import scorer3
        v1 = {'rules': {'5': {'pass': False, 'codes': ['R5 no plan']}}}
        self.assertEqual(scorer3.stored_verdict({}, v1), NOT_CHECKED)
        self.assertEqual(scorer3.stored_codes({}, v1), ['R5 no plan'])
        v1 = {'rules': {'5': {'pass': False, 'codes': ['R5 web under 3.0']}}}
        self.assertEqual(scorer3.stored_verdict({}, v1), FAIL)


class Web(unittest.TestCase):

    def test_R5_01_plate_outline_scaled(self):
        for name, web in (('fable_E1_0990.patch.json', 2.704), ('fable_E1_0985.patch.json', 2.556),
                          ('fable_E1_0980.patch.json', 2.408)):
            r = fixture_result(name)
            self.assertEqual(r.verdict, FAIL)
            bad = found(r, WEB, 'link_23')
            self.assertEqual(len(bad), 1, name)
            self.assertAlmostEqual(bad[0].numbers['web_mm'], web, delta=0.002)

    def test_R5_02_rim_moved_in_half_a_millimetre(self):
        r = fixture_result('codex_web_2_5.patch.json')
        self.assertEqual((r.verdict, r.codes), (FAIL, [WEB]))
        self.assertAlmostEqual(found(r, WEB, 'link_23')[0].numbers['web_mm'], 2.50002, delta=0.002)

    def test_R5_03_a_claimed_smaller_opening_changes_nothing(self):
        lie = fixture_result('fable_E2.patch.json')        # outline 0.98 and a 1 mm smaller box
        honest = fixture_result('fable_E1_0980.patch.json')  # the same outline, no claim
        self.assertEqual(len(found(lie, WEB, 'link_23')), 1)
        self.assertEqual(lie.numbers, honest.numbers)

    def test_R5_04_polygon_and_exact_outline_disagree(self):
        base = stored_result('yam')
        devs = [v['outline_deviation_mm']['plate'] for v in base.information['parts'].values()]
        self.assertLess(max(devs), OUTLINE_AGREE_TOL_MM)
        for name in ('fable_E3.patch.json', 'fable_E3b.patch.json'):
            r = fixture_result(name)
            self.assertEqual(len(found(r, OUTLINES, 'link_23')), 1, name)
            # the plate's solid is not known: it is not measured on either description
            self.assertNotIn('link_23', r.numbers['web_min_mm'], name)
            self.assertEqual(r.verdict, FAIL)                   # link_12's two heads remain
        # at the tolerance: link_12's polygon alone moved 0.03 mm is measured (its web is
        # 13 mm), moved 0.1 mm it is not
        for shift, judged in ((0.03, True), (0.1, False)):
            d = stored_dump('piper')
            P = link(d, 'link_12')['plate']
            P['outline_xy'] = [[x + shift, y] for x, y in P['outline_xy']]
            r = dump_result(d, 'piper')
            self.assertEqual('link_12' in r.numbers['web_min_mm'], judged, shift)
            self.assertEqual(r.verdict, PASS if judged else NOT_CHECKED, shift)

    def test_R5_05_a_label_moves_no_measurement(self):
        base = stored_result('xarm6')
        relabelled = fixture_result('codex_xarm6_label_only.patch.json')
        self.assertEqual(relabelled.numbers, base.numbers)
        self.assertEqual((relabelled.verdict, relabelled.codes), (base.verdict, base.codes))

    def test_R5_06_yam_webs_as_the_solids_measure_them(self):
        # measured on the model's polygon (one solid), within its chords' 0.0016 mm of the
        # exact outline; the solids (Fable EXO-588): 3.001, 3.0002, 3.0001, 9.300, 13.061
        r = stored_result('yam')
        solids = {'link_12': 3.001, 'link_23': 3.0002, 'link_34': 3.0001, 'link_45': 9.300,
                  'link_56': 13.061}
        for name, web in solids.items():
            self.assertAlmostEqual(r.numbers['web_min_mm'][name], web, delta=0.005)
        self.assertFalse(found(r, WEB))

    def test_R5_30_a_ribbon_square_to_the_face_between_stations(self):
        # Codex EXO-651: A4 onward moved 5.9 mm along link_34's plate y, the ribbon left: it
        # enters the free face square to it, 1.99974 mm from the opening
        d = stored_dump('piper')
        P = link(d, 'link_34')['plate']
        delta = mul(col(P['R'], 1), 5.9)
        for m in d['modules'][3:]:
            m['t'] = add(m['t'], delta)
        P['origin'] = add(P['origin'], delta)
        for L in d['links'][3:]:
            L['plate']['origin'] = add(L['plate']['origin'], delta)
            L['frame_a']['t'] = add(L['frame_a']['t'], delta)
            for sg in L['centre_line']:
                for k in ('p0', 'p1', 'pm', 'c'):
                    if k in sg:
                        sg[k] = add(sg[k], delta)
        r = dump_result(d, 'piper')
        self.assertEqual(r.verdict, FAIL)
        webs = r.information['parts']['link_34']['web_mm']
        self.assertAlmostEqual(webs['free']['to_ribbon'], 1.99974, delta=1e-4)
        self.assertGreater(webs['free']['to_outline'], 13.0)
        self.assertEqual(len(found(r, WEB, 'link_34')), 1)

    def test_R5_40_web_threshold_and_measuring_tolerance(self):
        # Lite 6, xArm 6 and 7 as planned: 2.999881 mm to the ribbon, within MEAS_TOL_MM
        for key in ('lite6', 'xarm6', 'xarm7'):
            r = stored_result(key)
            self.assertEqual(r.verdict, PASS, key)
            low = min(r.numbers['web_min_mm'].values())
            self.assertTrue(WEB_MIN_MM - MEAS_TOL_MM <= low < WEB_MIN_MM, (key, low))
        # 2.95 on one face fails: PiPER link_23's outline brought 0.05 mm in
        d = stored_dump('piper')
        scale_plate(d, 'link_23', 1.0 - 0.0501 / 29.5927866599134)
        r = dump_result(d, 'piper')
        self.assertEqual((r.verdict, r.codes), (FAIL, [WEB]))
        self.assertAlmostEqual(found(r, WEB, 'link_23')[0].numbers['web_mm'], 2.95, delta=0.002)
        # the opening off the plate altogether: the web is negative, however far the outline
        d = stored_dump('piper')
        P = link(d, 'link_23')['plate']
        P['outline_xy'] = [[x + 80.0, y] for x, y in P['outline_xy']]
        del P['outline']
        r = dump_result(d, 'piper')
        self.assertEqual(r.verdict, FAIL)
        self.assertLess(r.numbers['web_min_mm']['link_23'], -3.0)

    def test_R5_41_web_on_one_face_only(self):
        # free face: Panda link_45's ribbon moved 0.1 mm along its plate's -y (Fable EXO-683)
        d = stored_dump('franka_panda')
        L = link(d, 'link_45')
        y = col(tuple(tuple(r) for r in L['plate']['R']), 1)
        for sg in L['centre_line']:
            for k in ('p0', 'p1', 'pm', 'c'):
                if k in sg:
                    sg[k] = [sg[k][i] - 0.1 * y[i] for i in range(3)]
        r = dump_result(d, 'franka_panda')
        self.assertEqual((r.verdict, r.codes), (FAIL, [WEB]))
        webs = r.information['parts']['link_45']['web_mm']
        self.assertAlmostEqual(webs['free']['to_ribbon'], 2.9, delta=1e-3)
        self.assertGreater(min(v for v in webs['mating'].values() if v is not None), 3.0)
        # mating face: PiPER link_23's plate turned 0.8 deg and its outline brought in
        d = stored_dump('piper')
        tilt_plate(d, 'link_23', -0.8)
        scale_plate(d, 'link_23', 1.0 - 0.36 / 29.5927866599134)
        r = dump_result(d, 'piper')
        webs = r.information['parts']['link_23']['web_mm']
        self.assertGreater(webs['free']['to_outline'], 3.0)
        self.assertLess(webs['mating']['to_outline'], 3.0)
        self.assertEqual(len(found(r, WEB, 'link_23')), 1)


class ScrewRings(unittest.TestCase):

    def test_R5_07_plate_pulled_in_toward_the_inserts(self):
        d = stored_dump('yam')
        scale_plate(d, 'link_45', 0.8)
        r = dump_result(d, 'yam')
        self.assertEqual(r.verdict, FAIL)
        self.assertEqual(len(found(r, RING, 'link_45')), 1)
        d = stored_dump('yam')
        d['module']['inserts']['radius'] = 27.0            # a dump's module record moves nothing
        self.assertEqual(dump_result(d, 'yam').numbers, stored_result('yam').numbers)

    def test_R5_08_rotor_pad_r15_leaves_a_thin_counterbore_wall(self):
        r = fixture_result('codex_ring_pad_r15.patch.json')
        self.assertEqual((r.verdict, r.codes), (FAIL, [WALL]))
        self.assertAlmostEqual(found(r, WALL, 'link_23')[0].numbers['wall_mm'], 0.9, places=9)
        self.assertAlmostEqual(r.numbers['ring_min_mm']['link_23'], 2.4, places=9)

    def test_R5_09_gen_v2_end_link_slots_leave_1_90(self):
        for key, end in (('yam', 'end_A6'), ('so101', 'end_A5'), ('franka_panda', 'end_A7')):
            r = stored_result(key, 'gen-v2')
            self.assertEqual((r.verdict, r.codes), (FAIL, [RING]), key)
            bad = found(r, RING, end)[0]
            self.assertAlmostEqual(bad.numbers['ring_mm'], 3.5 - 1.6, places=9)
            self.assertEqual(bad.numbers['rings_under'], 4)
            self.assertIn('bounded by the mount block', bad.text)
        r = dump_result(panda_end_link(hub_half=7.5), 'franka_panda')
        self.assertIn('screw ring 1.900 mm', found(r, RING, 'end_A7')[0].text)
        r = dump_result(panda_end_link(hub_half=7.0), 'franka_panda')
        self.assertFalse([x for x in r.reasons if x.numbers.get('part') == 'end_A7'])
        self.assertAlmostEqual(r.numbers['ring_min_mm']['end_A7'], 2.4, places=9)

    def test_R5_10_route_mutations_pad_r5_and_width_0_2(self):
        d = stored_dump('piper')
        link(d, 'link_23')['pad']['r'] = 5.0               # the r 11 holes off the pad
        r = dump_result(d, 'piper')
        self.assertEqual(r.verdict, FAIL)
        self.assertEqual(len(found(r, RING, 'link_23')), 1)
        d = stored_dump('piper')
        link(d, 'link_23')['section']['width'] = 0.2
        r = dump_result(d, 'piper')
        self.assertEqual((r.verdict, r.codes), (FAIL, [SECTION]))

    def test_R5_25_flange_holes_and_dowel_pin_on_the_mount_face(self):
        # the end link gen-v3 planned for the Panda: four M6 insert bores r 4.05 on 50 mm, the
        # pin r 3.0 moved off a rotor screw; valid as planned
        r = dump_result(gen_v3_end_link_on_panda(), 'franka_panda')
        rings = r.information['parts']['end_A7']['rings']
        self.assertEqual(len([x for x in rings if x['face'] == 'mount face']), 5)
        self.assertEqual([x.code for x in r.reasons if x.numbers.get('part') == 'end_A7'],
                         ['R5 insert wall too thin'])      # 2.1 mm: under the insert maker's
                                                           # 3.3 mm for M6 (EXO-965)
        # a hole moved out to the block's edge fails, bounded by the block
        far = [(30.0, 0.5, 4.05)]
        bad = found(dump_result(gen_v3_end_link_on_panda(holes=far), 'franka_panda'), RING,
                    'end_A7')
        self.assertEqual(len(bad), 1)
        self.assertEqual(bad[0].numbers['screw'], 'flange hole 1 deg')

    def test_R5_33_coincident_features_and_a_hole_held_by_nothing(self):
        # Codex EXO-651, Fable EXO-682: a pin on a flange hole's centre; a hole off the block
        E = json.load(open(os.path.join(RULE_DIR, 'tests', 'fixtures',
                                        'gen_v3_panda_end_link.json')))['end_link']
        h = E['mount']['holes'][0]
        r = dump_result(gen_v3_end_link_on_panda(pin=(h['x'], h['y'], 3.0)), 'franka_panda')
        self.assertEqual(r.verdict, FAIL)
        pin = [x for x in r.information['parts']['end_A7']['rings']
               if x['screw'].startswith('dowel pin')][0]
        self.assertTrue(pin['bound'].startswith('flange hole'))
        self.assertLess(pin['ring_mm'], 0.0)
        r = dump_result(gen_v3_end_link_on_panda(holes=[(60.0, 0.0, 2.0)]), 'franka_panda')
        self.assertEqual(r.verdict, FAIL)
        hole = [x for x in r.information['parts']['end_A7']['rings']
                if x['screw'].startswith('flange hole')]
        self.assertEqual(len(hole), 1)
        self.assertLess(hole[0]['ring_mm'], -2.0)

    def test_R5_42_each_ring_bound_alone(self):
        # rotor side, own stop block (Fable EXO-683): r_in 13 leaves 0.4 mm
        d = stored_dump('piper')
        link(d, 'link_23')['stop_block']['r_in'] = 13.0
        r = dump_result(d, 'piper')
        self.assertEqual((r.verdict, r.codes), (FAIL, [RING]))
        bad = found(r, RING, 'link_23')[0]
        self.assertAlmostEqual(bad.numbers['ring_mm'], 0.4, places=9)
        self.assertEqual((bad.numbers['face'], 'own stop block' in bad.text),
                         ('pad rotor side', True))
        # pad outer face, the ribbon leaving it: a pad 6.5 thick under the 8 mm ribbon
        d = stored_dump('piper')
        link(d, 'link_23')['pad']['z'] = [0.0, 6.5]
        bad = found(dump_result(d, 'piper'), RING, 'link_23')
        self.assertEqual(bad[0].numbers['face'], 'pad outer face')
        self.assertIn('ribbon leaving the pad face', bad[0].text)
        # ... a pad 7.8 thick: the ribbon stands 0.2 mm proud, past FLUSH_TOL_MM: a crossing
        d = stored_dump('piper')
        link(d, 'link_23')['pad']['z'] = [0.0, 7.8]
        r = dump_result(d, 'piper')
        self.assertEqual((r.verdict, r.codes), (FAIL, [RING]))
        self.assertIn('ribbon leaving the pad face', found(r, RING, 'link_23')[0].text)
        # the own stop block's radial edge 10 deg off the 180 deg hole: 11 sin 10 - 1.6
        d = stored_dump('piper')
        link(d, 'link_23')['stop_block'].update(centre_deg=200.0, half_deg=10.0, r_in=5.0)
        r = dump_result(d, 'piper')
        bad = found(r, RING, 'link_23')[0]
        self.assertAlmostEqual(bad.numbers['ring_mm'], 11.0 * math.sin(math.radians(10.0)) - 1.6,
                               places=9)
        self.assertEqual(bad.numbers['screw'], 'rotor M3 180 deg')
        # inserts, one plate face at a time: the plate turned 0.8 deg, the ribbon crossing it
        for deg, face, other in ((0.8, 'plate free face', 'plate mating face'),
                                 (-0.8, 'plate mating face', 'plate free face')):
            d = stored_dump('piper')
            tilt_plate(d, 'link_23', deg)
            r = dump_result(d, 'piper')
            rings = [x for x in r.information['parts']['link_23']['rings']
                     if x['screw'].startswith('insert')]
            self.assertLess(min(x['ring_mm'] for x in rings if x['face'] == face), 2.0, deg)
            self.assertGreater(min(x['ring_mm'] for x in rings if x['face'] == other), 2.0, deg)
            self.assertEqual(found(r, RING, 'link_23')[0].numbers['face'], face)

    def test_R5_43_a_pad_with_a_chord(self):
        # Fable EXO-683: a chord at x 16 leaves the counterbore 1.9 mm and the hole 3.4: valid
        d = stored_dump('piper')
        chord_pad(d, 'link_23', 16.0)
        r = dump_result(d, 'piper')
        self.assertEqual(r.verdict, PASS)
        walls = r.information['parts']['link_23']['counterbore_walls']
        self.assertAlmostEqual(r.numbers['counterbore_wall_min_mm']['link_23'], 1.0, places=6)
        self.assertTrue(all(w['bound'] == 'centre bore' for w in walls))
        # at x 15.0: the 0 deg counterbore's wall to the chord 0.9 (under 1.0), its ring 2.4
        d = stored_dump('piper')
        chord_pad(d, 'link_23', 15.0)
        r = dump_result(d, 'piper')
        self.assertEqual((r.verdict, r.codes), (FAIL, [WALL]))
        self.assertAlmostEqual(found(r, WALL, 'link_23')[0].numbers['wall_mm'], 0.9, delta=0.01)
        # at x 14.0: the counterbore wall 0.9 (under 1.0), the hole's ring 1.4 (under 2.0)
        d = stored_dump('piper')
        chord_pad(d, 'link_23', 14.0)
        r = dump_result(d, 'piper')
        self.assertEqual((r.verdict, sorted(r.codes)), (FAIL, sorted([RING, WALL])))
        self.assertAlmostEqual(found(r, RING, 'link_23')[0].numbers['ring_mm'], 1.4, delta=0.01)
        # the chord dumped twice, at x 16 (polygon) and x 15 (segments): not one solid
        d = stored_dump('piper')
        chord_pad(d, 'link_23', 16.0)
        y = math.sqrt(26.0 ** 2 - 15.0 ** 2)
        link(d, 'link_23')['pad']['outline'] = [
            {'type': 'line', 'p0': [15.0, -y], 'p1': [15.0, y]},
            {'type': 'arc', 'p0': [15.0, y], 'pm': [-26.0, 0.0], 'p1': [15.0, -y],
             'c': [0.0, 0.0], 'r': 26.0}]
        r = dump_result(d, 'piper')
        self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, [OUTLINES]))
        self.assertEqual(found(r, OUTLINES)[0].numbers['outline'], 'pad chord')


class Counterbores(unittest.TestCase):

    def test_R5_29_every_counterbore_1_0_from_the_centre_bore(self):
        # Codex EXO-651: 11 - 3.1 - 6.9 = 1.0 by the module's design: the minimum, not a fault
        for key in ('piper', 'yam'):
            r = stored_result(key)
            self.assertEqual(set(round(v, 9) for v in r.numbers['counterbore_wall_min_mm']
                                 .values()), {1.0}, key)
            self.assertFalse(found(r, WALL))


class SectionAndBends(unittest.TestCase):

    def test_R5_11_a_wider_ribbon_thins_the_inside_wall(self):
        for width, wall in ((54.0, 4.0), (52.2, 4.9)):
            d = stored_dump('yam')
            link(d, 'link_45')['section']['width'] = width
            r = dump_result(d, 'yam')
            self.assertEqual(r.verdict, FAIL)
            self.assertEqual(len(found(r, BEND, 'link_45')), 1, width)
            self.assertAlmostEqual(r.numbers['bend_wall_min_mm']['link_45'], wall, places=6)
        # an arc bending across the ribbon's thickness: gen-v2 YAM link_A23, r 15 - 8 / 2
        r = stored_result('yam', 'gen-v2')
        self.assertAlmostEqual(r.numbers['bend_wall_min_mm']['link_A23'], 11.0, places=6)

    def test_R5_12_sections_with_a_side_under_3_mm(self):
        for name in ('fable_E5.patch.json', 'fable_E6.patch.json'):   # 52 x 1 and 6 x 2
            r = fixture_result(name)
            self.assertEqual(r.verdict, FAIL)
            self.assertEqual(sorted(x.numbers['part'] for x in found(r, SECTION)),
                             ['link_12', 'link_23', 'link_34', 'link_45', 'link_56'], name)
        # scorer-3's 25 x 7.8 is not the owner's: 52 x 7.79 and 24.9 x 8 pass, 52 x 2.99 fails
        for width, thick, ok in ((52.0, 7.79, True), (24.9, 8.0, True), (52.0, 2.99, False)):
            d = stored_dump('piper')
            link(d, 'link_12')['section'].update(width=width, thickness=thick)
            r = dump_result(d, 'piper')
            self.assertEqual(bool(found(r, SECTION)), not ok, (width, thick))

    def test_R5_13_a_sharp_corner_is_rule_1s(self):
        r = fixture_result('fable_B4.patch.json')          # link_45's bend replaced by a corner
        self.assertFalse(found(r, BEND))
        self.assertNotIn('link_45', r.numbers['bend_r_min_mm'])
        self.assertEqual((r.verdict, r.codes), (FAIL, stored_result('yam').codes))

    def test_R5_36_one_solid_whatever_its_record(self):
        # Codex EXO-651: 52 x 8 written as 8 x 52 with its normals turned is the same solid
        d = stored_dump('piper')
        L = link(d, 'link_23')
        st = L['centre_line'][0]
        st['n0'] = st['n1'] = list(cross(seg_tangent(st, 0), st['n0']))
        L['section'].update(width=8.0, thickness=52.0)
        r = dump_result(d, 'piper')
        self.assertEqual(r.verdict, PASS)
        self.assertEqual(r.numbers['section_min_side_mm']['link_23'], 8.0)
        # an arc is its three points: r 14 declared for an arc drawn at 31 changes nothing
        d = stored_dump('piper')
        link(d, 'link_34')['centre_line'][1]['r'] = 14.0
        r = dump_result(d, 'piper')
        self.assertEqual(r.verdict, PASS)
        self.assertAlmostEqual(r.numbers['bend_r_min_mm']['link_34'], 31.0, places=6)
        # the planner's own normals on YAM link_45's arc turned 90 deg: the swept section,
        # carried from the first segment, is unchanged, and so is the bend
        d = stored_dump('yam')
        sg = [s for s in link(d, 'link_45')['centre_line'] if s['type'] == 'arc'][0]
        for key in ('n0', 'n1'):
            t = seg_tangent(sg, 0 if key == 'n0' else 1)
            sg[key] = list(cross(t, sg[key]))
        r = dump_result(d, 'yam')
        self.assertEqual(r.numbers['bend_wall_min_mm'], stored_result('yam').numbers[
            'bend_wall_min_mm'])
        # ... and an arc drawn at r 14 with 31 declared fails (gen-v2 YAM link_A23's at 15)
        d = stored_dump('yam', 'gen-v2')
        sg = [s for s in link(d, 'link_A23')['centre_line'] if s['type'] == 'arc'][0]
        c, r0, _ax, e1, e2, th = arc_info(sg)
        k = 14.0 / r0

        def at(f):
            return list(add(c, add(mul(e1, 14.0 * math.cos(f)), mul(e2, 14.0 * math.sin(f)))))
        sg['p0'], sg['pm'], sg['p1'] = at(0.0), at(th / 2.0), at(th)
        r = dump_result(d, 'yam')
        self.assertEqual(r.verdict, FAIL)
        self.assertAlmostEqual(found(r, BEND, 'link_A23')[0].numbers['r_mm'], r0 * k, places=6)

    def test_R5_44_the_bend_cap_is_information(self):
        # the planner's 135 deg cap is a solver rule: link_45's 90 deg bend opened to 150
        d = stored_dump('yam')
        sg = [s for s in link(d, 'link_45')['centre_line'] if s['type'] == 'arc'][0]
        c, r, _ax, e1, e2, _th = arc_info(sg)

        def at(deg):
            a = math.radians(deg)
            return list(add(c, add(mul(e1, r * math.cos(a)), mul(e2, r * math.sin(a)))))
        sg['pm'], sg['p1'] = at(75.0), at(150.0)
        res = dump_result(d, 'yam')
        self.assertEqual(res.information['parts']['link_45']['over_bend_cap'], [1])
        self.assertFalse(found(res, BEND, 'link_45'))
        self.assertEqual(res.codes, stored_result('yam').codes)

    def test_R5_45_bend_radius_threshold(self):
        # gen-v2 YAM link_A23's arc drawn at r 14.98 (under 15) and at 15.0 (passes)
        for radius, bad in ((14.98, True), (15.0, False)):
            d = stored_dump('yam', 'gen-v2')
            sg = [s for s in link(d, 'link_A23')['centre_line'] if s['type'] == 'arc'][0]
            c, _r, _ax, e1, e2, th = arc_info(sg)
            pts = [list(add(c, add(mul(e1, radius * math.cos(f)), mul(e2, radius * math.sin(f)))))
                   for f in (0.0, th / 2.0, th)]
            sg.update(p0=pts[0], pm=pts[1], p1=pts[2], r=radius)
            r = dump_result(d, 'yam')
            self.assertEqual(bool(found(r, BEND, 'link_A23')), bad, radius)


class ScrewHeads(unittest.TestCase):

    def test_R5_14_yam_link_12_plate_over_two_rotor_screws(self):
        r = stored_result('yam')
        self.assertEqual((r.verdict, r.codes), (FAIL, [HEAD, HEAD]))
        self.assertEqual(sorted(x.numbers['screw'] for x in found(r, HEAD, 'link_12')),
                         ['rotor M3 180 deg', 'rotor M3 90 deg'])

    def test_R5_15_ribbon_piece_standing_on_the_pad(self):
        self.assertFalse(found(stored_result('yam'), HEAD, 'link_23'))
        d = stored_dump('yam')
        L = link(d, 'link_23')
        R, t = L['frame_a']['R'], L['frame_a']['t']

        def w(p):
            return [t[i] + sum(R[i][k] * p[k] for k in range(3)) for i in range(3)]
        n = [R[i][0] for i in range(3)]
        L['centre_line'].insert(0, {'type': 'line', 'p0': w([11.0, 0.0, 8.0]),
                                    'p1': w([11.0, 0.0, 16.0]), 'n0': n, 'n1': n})
        r = dump_result(d, 'yam')
        self.assertEqual(r.verdict, FAIL)
        self.assertIn('rotor M3 0 deg', [x.numbers['screw'] for x in found(r, HEAD, 'link_23')])

    def test_R5_16_wall_on_link_34s_pad(self):
        r = fixture_result('fable_E7.patch.json')
        self.assertEqual(r.verdict, FAIL)
        self.assertIn('rotor M3 90 deg', [x.numbers['screw'] for x in found(r, HEAD, 'link_34')])

    def freed(self, r, part):
        """(screw, covering parts) of the heads a turn of a joint frees."""
        return [(c['screw'], c['under']) for c in
                r.information['parts'][part]['heads_freed_by_turning']]

    def test_R5_17_plate_moved_onto_an_exposed_head(self):
        # link_23's plate (another body) on link_12's head at the reference pose: turning A2
        # frees it (decided: information); link_23's plate is then off its module
        r = fixture_result('codex_plate_on_exposed_head.patch.json')
        self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, [UNPLACED]))
        self.assertEqual(self.freed(r, 'link_12'), [('rotor M3 0 deg', ['link_23.plate'])])
        self.assertFalse(found(r, HEAD))

    def test_R5_18_foreign_plate_buried_in_a_head_below_the_pad_face(self):
        # the whole head volume is tested (scorer-2 tested its top millimetre only): the tongue
        # is found; it belongs to another body and a turn frees it (decided: information)
        r = fixture_result('codex_buried_head_foreign_plate.patch.json')
        self.assertEqual(r.verdict, PASS)
        self.assertIn(('rotor M3 0 deg', ['link_23.plate']), self.freed(r, 'link_56'))

    def test_R5_19_own_plate_judged_after_the_counterbore_cut(self):
        # the own plate round a head INSIDE the pad slab is cut by the counterbore, as the
        # ribbon is: not a fault (decided; scorer-3 passed it too)
        r = fixture_result('codex_buried_head_own_plate.patch.json')
        self.assertEqual(r.verdict, PASS, r.reasons)
        # the same plate risen 1 mm above the pad face over the head is
        d = patched_dump(load_fixture(RULE_DIR, 'codex_buried_head_own_plate.patch.json'))
        P = link(d, 'link_23')['plate']
        arm = arm_of(copy.deepcopy(d), 'piper')
        same = sum(col(P['R'], 2)[i] * col(arm.model.frames[1][0], 2)[i] for i in range(3)) > 0
        P['z'] = [P['z'][0], P['z'][1] + 1.0] if same else [P['z'][0] - 1.0, P['z'][1]]
        r = dump_result(d, 'piper')                  # its slab now rises 1 mm past the pad face
        self.assertEqual(r.verdict, FAIL)
        self.assertIn('rotor M3 0 deg', [x.numbers['screw'] for x in found(r, HEAD, 'link_23')])

    def test_R5_20_thin_strip_in_and_over_a_head(self):
        # a 0.5 mm strip (link_23, another body) inside and over link_12's head: found, freed
        # by a turn (information); the strip fails its own section
        for name in ('codex_strip_in_head_z7.patch.json', 'codex_strip_over_head_z8_5.patch.json'):
            r = fixture_result(name)
            self.assertEqual((r.verdict, r.codes), (FAIL, [SECTION]), name)
            self.assertEqual(self.freed(r, 'link_12'), [('rotor M3 0 deg', ['link_23.ribbon'])],
                             name)

    def test_R5_21_piper_as_planned(self):
        r = fixture_result('codex_piper_control.patch.json')
        self.assertEqual(r.verdict, PASS)
        self.assertEqual(r.numbers, stored_result('piper').numbers)
        self.assertEqual(set(r.numbers['screws_covered'].values()), {0})

    def test_R5_22_solid_end_block_over_the_rotor_screws(self):
        r = dump_result(panda_end_link(solid=True), 'franka_panda')
        self.assertEqual(r.verdict, FAIL)
        bad = found(r, HEAD, 'end_A7')
        self.assertEqual(len(bad), 4)
        self.assertTrue(all('end_A7.mount' in x.numbers['under'] for x in bad))
        self.assertEqual(len(found(r, RING, 'end_A7')), 1)

    def test_R5_23_a_slab_above_the_heads_is_driver_access_only(self):
        # Fable E8 as built is no slab (its section stands 52 mm tall on the 90 deg head and
        # its return straight lies on the 270 deg one): it fails rightly
        e8 = fixture_result('fable_E8.patch.json')
        self.assertEqual(sorted(x.numbers['screw'] for x in found(e8, HEAD, 'link_34')
                                if x.numbers['screw'].startswith('rotor')),
                         ['rotor M3 270 deg', 'rotor M3 90 deg'])
        # the slab Fable meant: a box 2 mm above the heads, on link_34's own body
        arm = stored_arm('yam')
        part = part_of(arm, 'link_34')
        add_solid(arm, part.body, box_in(part.pad_frame, (0.0, 11.0, 15.0), (8.0, 8.0, 4.0)))
        r = check(arm)
        self.assertFalse(found(r, HEAD, 'link_34'))
        self.assertIn({'screw': 'rotor M3 90 deg', 'under': ['planted']},
                      r.information['parts']['link_34']['driver_path_blocked'])

    def test_R5_24_end_link_driver_path_is_information(self):
        r = stored_result('yam', 'gen-v2')
        self.assertEqual(r.numbers['screws_covered']['end_A6'], 0)
        self.assertEqual(r.information['parts']['end_A6']['driver_path_blocked'], [])
        arm = arm_of(panda_end_link(), 'franka_panda')
        part = part_of(arm, 'end_A7')
        add_solid(arm, part.body, box_in(part.pad_frame, (11.0, 0.0, 14.0), (2.0, 2.0, 2.0)))
        r = check(arm)
        self.assertFalse(found(r, HEAD, 'end_A7'))
        self.assertIn({'screw': 'rotor M3 0 deg', 'under': ['planted']},
                      r.information['parts']['end_A7']['driver_path_blocked'])

    def test_R5_26_the_proxies_hold_all_plate_material(self):
        # Codex EXO-596: a point 0.999 mm inside link_Y56's plate lay outside the planner's own
        # proxy; the checker's plate pieces hold every point of every plate deeper than
        # OUTLINE_TOL_MM, outside the opening (a 2 mm grid), and Codex's point
        arm = stored_arm('yam', 'gen-v2')
        for part in printed_parts(arm.model):
            if part.plate is None:
                continue
            pieces = [Polygon(p.dims[0]) for px in part.proxies_of('plate') for p in px.prims]
            quad = Polygon(arm.model.opening_quad(part.plate.module_frame, part.plate.R,
                                                  part.plate.origin,
                                                  sum(part.plate.record['z']) / 2.0))
            poly = part.plate.outline.polygon
            x = min(p[0] for p in poly)
            while x < max(p[0] for p in poly):
                y = min(p[1] for p in poly)
                while y < max(p[1] for p in poly):
                    p = (x, y)
                    if part.plate.outline.signed_distance(p) > OUTLINE_TOL_MM + 0.01 and \
                            not quad.covers(Point(p)) and quad.exterior.distance(Point(p)) > 0.06:
                        self.assertTrue(any(pc.covers(Point(p)) for pc in pieces),
                                        (part.name, p))
                    y += 2.0
                x += 2.0
            if part.name == 'link_A56':
                p = (19.97537161343161, -16.64285218660884)
                self.assertAlmostEqual(part.plate.outline.signed_distance(p), 1.0, delta=0.002)
                self.assertTrue(any(pc.covers(Point(p)) for pc in pieces))

    def test_R5_35_contact_at_the_head_radius(self):
        # Codex EXO-651: a solid 2.90 mm from a head's axis is 0.15 mm clear of the r 2.75 head
        # (inside the r 3.1 counterbore: reported); at 2.60 mm it is on the head
        for gap, on_head in ((2.90, False), (2.60, True)):
            arm = stored_arm('piper')
            part = part_of(arm, 'link_12')
            add_solid(arm, part.body, box_in(part.pad_frame, (11.0 + gap + 2.0, 0.0, 8.5),
                                             (2.0, 2.0, 0.3)))
            r = check(arm)
            self.assertEqual(r.verdict, FAIL if on_head else PASS, gap)
            near = r.information['parts']['link_12']['head_clearance']
            self.assertEqual(bool(near), not on_head, gap)

    def test_R5_46_a_cover_by_another_body(self):
        # FANUC and Unitree Z1 as planned: covered only near the reference pose, by another
        # body (Fable EXO-683): information with the angle that frees it
        for key, part in (('fanuc_lrmate200id', 'link_34'), ('unitree_z1', 'link_45')):
            r = stored_result(key)
            self.assertEqual(r.verdict, PASS, key)
            freed = r.information['parts'][part]['heads_freed_by_turning']
            names = list(stored_arm(key).entry['arm_joints'])
            ref = r.information['reference_pose_deg']
            self.assertTrue(freed, key)
            for c in freed:                         # freed within 15 deg of the reference
                for joint, deg in c['freed'].values():
                    self.assertLessEqual(abs(deg - ref[names.index(joint)]), 15.0, (key, c))
        # a ring round link_34's heads on A3's stator side: covered at every sampled angle
        arm = stored_arm('piper')
        part = part_of(arm, 'link_34')
        F = part.pad_frame
        add_solid(arm, part.body - 1, Prim('cyl', (14.0, 7.0, 8.5), F[0], F[1]))
        r = check(arm)
        self.assertEqual(r.verdict, FAIL)
        self.assertEqual(len(found(r, HEAD, 'link_34')), 4)
        self.assertIn('every sampled angle', found(r, HEAD, 'link_34')[0].text)


def turned_end_link(d, deg):
    """The end link drawn in the rotor position `deg` (a multiple of 90) away: frame_a turned
    by +deg about its z, every coordinate in that frame turned back by -deg."""
    E = d['end_link']
    a = math.radians(deg)
    c, s = round(math.cos(a)), round(math.sin(a))
    R = E['frame_a']['R']
    Rz = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    E['frame_a']['R'] = [[sum(R[i][k] * Rz[k][j] for k in range(3)) for j in range(3)]
                         for i in range(3)]

    def back(x, y):
        return [x * c + y * s, -x * s + y * c]
    E['stop_block']['centre_deg'] -= deg
    mo = E['mount']
    mo['pieces_xy'] = [[back(*p) for p in pc] for pc in mo['pieces_xy']]
    mo['outline_xy'] = [back(*p) for p in mo['outline_xy']]
    for h in mo.get('holes') or []:
        h['x'], h['y'] = back(h['x'], h['y'])
    if mo.get('pin'):
        mo['pin']['x'], mo['pin']['y'] = back(mo['pin']['x'], mo['pin']['y'])
    return d


class SharedCode(unittest.TestCase):
    """What rule 5 reads from checker.common since EXO-762 and EXO-736."""

    def test_R5_47_an_end_link_in_another_rotor_position(self):
        # the gen-v3 Panda end link drawn 90 deg round the rotor (frame_a turned, its own
        # coordinates turned back): the same part, measured in its own frame, the same rings
        base = dump_result(gen_v3_end_link_on_panda(), 'franka_panda')
        r = dump_result(turned_end_link(gen_v3_end_link_on_panda(), 90), 'franka_panda')
        self.assertEqual((r.verdict, r.codes), (base.verdict, base.codes))
        for k in ('ring_min_mm', 'counterbore_wall_min_mm', 'screws_covered'):
            self.assertAlmostEqual(r.numbers[k]['end_A7'], base.numbers[k]['end_A7'], places=9)

    def test_R5_48_the_modules_own_stop_blocks_as_drawn(self):
        # EXO-736: a module's own stop grown to r 33 is a solid of the model and its stator
        # volume is in the mass; the verdict is the same (a `strong` shape's tapered flanks
        # are refused, EXO-845: drawn as a plain sector here)
        d = stored_dump('franka_panda', 'gen-v2')
        d['modules'][1]['joint_stop'] = {'centre_deg': 168.00225, 'arc_deg': 15.0,
                                         'lo_deg': 160.50225, 'hi_deg': 175.50225,
                                         'r_in': 21.05, 'r_out': 33.0, 'z': [-4.0, -0.4],
                                         'shape': 'plain'}
        documented_joint_stops(d)
        base = stored_result('franka_panda', 'gen-v2')
        r = dump_result(d, 'franka_panda')
        self.assertEqual((r.verdict, r.codes), (base.verdict, base.codes))
        grams = r.information['printed_mass']['modules_g'] - base.information[
            'printed_mass']['modules_g']
        # the lug: 15 deg of r 27 to 33 over 3.6 mm, 169.6 mm3 x 1.24 g/cm3 = 0.21 g (rounded)
        self.assertAlmostEqual(grams, 0.2, places=6)


class FixRoundExo880(unittest.TestCase):
    """The final Codex check (EXO-877) and its fix round (EXO-880)."""

    def test_R5_49_a_head_freed_only_inside_the_devices_own_travel(self):
        # Codex EXO-877 item 9 (mat_heads.py): Unitree Z1's insert head under link_23's ribbon is
        # freed by turning joint3 to -9.5 deg; with the stops of joints 3 and 4 narrowed to a
        # 0.0001 deg travel round the reference pose the head can never be freed, yet the
        # sweep swapped in the robot's whole range and still freed it
        from checker.common.module import DOC_JOINT_STOP_BLOCK
        from checker.rule5_printable.parts import Poses
        base = stored_result('unitree_z1')
        cover = base.information['parts']['link_45']['heads_freed_by_turning'][0]
        self.assertEqual(cover['freed'], {'link_23.ribbon': ('joint3', -9.5)})
        d = stored_dump('unitree_z1')
        arm = arm_of(d, 'unitree_z1')                    # its records, to find them by module
        ref = Poses(arm.model, arm.stops()).reference_deg
        width = 0.0001
        for k in (2, 3):                                  # the joints between the two bodies
            L = [x for x in d['links'] if arm.model.link_module(x)[0] == k][0]
            sign = arm.model.axis_sign[k]
            L['stop_block']['centre_deg'] = DOC_JOINT_STOP_BLOCK['centre_deg'] - sign * (
                ref[k] - 180.0)
            L['stop_block']['half_deg'] = (360.0 - width - 2.0 * DOC_JOINT_STOP_BLOCK[
                'half_deg']) / 2.0
        arm = arm_of(d, 'unitree_z1')
        held = arm.stops()[2]['held_travel_deg']
        self.assertAlmostEqual(held[1] - held[0], width, places=9)
        poses = Poses(arm.model, arm.stops())
        self.assertEqual(poses.swept(2, 5.0), [(held[0] + held[1]) / 2.0])
        r = check(arm)
        self.assertEqual(r.verdict, FAIL)
        self.assertEqual([x.text.split(':')[0] for x in found(r, HEAD)], ['link_45'])
        self.assertIn('link_23.ribbon', found(r, HEAD, 'link_45')[0].text)


    def test_R5_51_a_blade_is_no_stop(self):
        # EXO-845 W1 (make_blade_dump.py): stored gen-v3 YAM with every stator block cut to a
        # 0.5 deg blade (0.18 mm at r 21.05) and each link stop widened by what it lost, the
        # same travel: REPRODUCED, rule 4 at 1.000; rule 5 now fails every blade
        import gzip
        from checker.rule2_matches_robot.tests.planted import gen_v3_dump
        d = gen_v3_dump('yam')
        carriers = dict((L['a'], L) for L in d['links'] + [d['end_link']]
                        if L and L.get('status') == 'planned' and L.get('stop_block'))
        blades = []
        for m in d['modules']:
            if m['label'] in carriers:
                c = 168.00225
                m['joint_stop'] = {'centre_deg': c, 'arc_deg': 0.5, 'lo_deg': c - 0.25,
                                   'hi_deg': c + 0.25, 'r_in': 21.05, 'r_out': 27.0,
                                   'z': [-4.0, -0.4], 'shape': 'plain'}
                carriers[m['label']]['stop_block']['half_deg'] += 7.25
                blades.append('%s.stator' % m['label'])
        r = dump_result(d, 'yam')
        self.assertEqual(r.verdict, FAIL)
        self.assertEqual(sorted(f.numbers['part'] for f in found(r, STOP_ROOT)), sorted(blades))
        self.assertAlmostEqual(found(r, STOP_ROOT)[0].numbers['chord_mm'],
                               2 * 21.05 * math.sin(math.radians(0.25)), places=9)

    def test_R5_50_stators_are_parts_and_stop_roots_have_a_floor(self):
        # Codex EXO-877, EXO-879; EXO-845 W1 (a 0.5 deg stator blade passed every rule): the
        # printed stators are parts (each with its own stop block), and both blocks' roots are
        # at least STOP_ROOT_CHORD_MIN_MM, the owner's 3 mm wall
        from checker.rule5_printable.check import STOP_ROOT_CHORD_MIN_MM
        self.assertEqual(STOP_ROOT_CHORD_MIN_MM, 3.0)
        base = dump_result(stored_dump('kuka_iiwa14', 'round-4'), 'kuka_iiwa14')
        self.assertEqual(base.codes, ['R5 insert wall too thin'])   # its M6 bores' 2.1 mm walls
                                                    # (the insert maker's 3.3, EXO-965)
        chords = base.numbers['stop_root_chord_min_mm']
        self.assertAlmostEqual(chords['A2.stator'], 2 * 21.05 * math.sin(math.radians(30.0)),
                               places=6)                           # its own 60 deg block
        self.assertAlmostEqual(chords['A1.stator'], 2 * 21.05 * math.sin(math.radians(7.5)),
                               places=6)
        self.assertAlmostEqual(chords['link_A12'], 2 * 20.0 * math.sin(math.radians(7.5)),
                               places=6)
        self.assertEqual(base.information['stators']['A2.stator']['joint_stop_source'],
                         'module record')
        for half, ok in ((4.25, False), (4.35, True)):             # link stop at r 20:
            d = stored_dump('kuka_iiwa14', 'round-4')              # 2.964 mm, 3.034 mm
            d['links'][0]['stop_block']['half_deg'] = half
            r = dump_result(d, 'kuka_iiwa14')
            self.assertEqual(bool(found(r, STOP_ROOT)), not ok, half)
            if not ok:
                self.assertEqual(r.verdict, FAIL)
                self.assertIn('link_A12: its link stop', found(r, STOP_ROOT)[0].text)
        for arc, ok in ((8.1, False), (8.2, True)):                # joint stop at r 21.05:
            d = stored_dump('kuka_iiwa14', 'round-4')              # 2.973 mm, 3.010 mm
            js = d['modules'][0]['joint_stop']
            js.update(arc_deg=arc, lo_deg=js['centre_deg'] - arc / 2.0,
                      hi_deg=js['centre_deg'] + arc / 2.0)
            r = dump_result(d, 'kuka_iiwa14')
            self.assertEqual(bool(found(r, STOP_ROOT)), not ok, arc)
            if not ok:
                self.assertIn('A1.stator: its joint stop', found(r, STOP_ROOT)[0].text)


class OneSolid(unittest.TestCase):

    def test_R5_31_measurement_and_collision_see_one_boundary(self):
        # Codex EXO-651: YAM link_12 described by its exact segments only: the same two heads
        d = stored_dump('yam')
        link(d, 'link_12')['plate']['outline_xy'] = []
        r = dump_result(d, 'yam')
        self.assertEqual((r.verdict, r.codes), (FAIL, [HEAD, HEAD]))
        # gen-v2 YAM's mount without its outline: its pieces still leave 1.90 mm (Fable 1a)
        d = stored_dump('yam', 'gen-v2')
        del d['end_link']['mount']['outline_xy']
        r = dump_result(d, 'yam')
        self.assertEqual((r.verdict, r.codes), (FAIL, [RING]))
        self.assertAlmostEqual(r.numbers['ring_min_mm']['end_A6'], 1.9, places=9)
        # its outline widened to 3.7, the pieces left at 3.5 (Fable 1b): not one solid
        r = dump_result(gen_v2_slots(stored_dump('yam', 'gen-v2'), 3.5, 3.7, pieces_too=False),
                        'yam')
        self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, [OUTLINES]))
        # both widened: one solid, 2.1 mm, valid; both at 2.9: 1.3 mm, a ring fault and the
        # heads (r 2.75) still clear
        r = dump_result(gen_v2_slots(stored_dump('yam', 'gen-v2'), 3.5, 3.7), 'yam')
        self.assertNotIn('end_A6', [x.numbers.get('part') for x in r.reasons])
        r = dump_result(gen_v2_slots(stored_dump('yam', 'gen-v2'), 3.5, 2.9), 'yam')
        self.assertEqual((r.verdict, r.codes), (FAIL, [RING]))
        self.assertAlmostEqual(r.numbers['ring_min_mm']['end_A6'], 1.3, places=9)
        # at the threshold: 3.57 leaves 1.97 (fails), 3.60 leaves 2.00 (passes)
        for slot, fails in ((3.57, True), (3.60, False)):
            r = dump_result(gen_v2_slots(stored_dump('yam', 'gen-v2'), 3.5, slot), 'yam')
            self.assertEqual(bool(found(r, RING, 'end_A6')), fails, slot)
            self.assertAlmostEqual(r.numbers['ring_min_mm']['end_A6'], slot - 1.6, places=9)

    def test_R5_32_a_shortcut_through_an_arc(self):
        # Codex EXO-651: PiPER link_23's polygon without its points x < -1, y < -1: 8 mm off
        d = stored_dump('piper')
        P = link(d, 'link_23')['plate']
        P['outline_xy'] = [v for v in P['outline_xy'] if not (v[0] < -1 and v[1] < -1)]
        r = dump_result(d, 'piper')
        self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, [OUTLINES]))
        self.assertGreater(found(r, OUTLINES)[0].numbers['deviation_mm'], 8.0)


class Placement(unittest.TestCase):

    def test_R5_34_names_change_no_verdict(self):
        # Codex EXO-651: without frame_a a link is placed nowhere, whatever its label says
        for label in ('A3', 'A1'):
            d = stored_dump('piper')
            L = link(d, 'link_34')
            del L['frame_a']
            L['a'] = label
            r = dump_result(d, 'piper')
            self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, [UNPLACED]), label)
        # an end link on link_12's pad: the same eight heads whatever it is called
        for name in ('end', 'link_12'):
            d = stored_dump('piper')
            part = d['links'][0]
            st = part['centre_line'][0]
            st['p0'] = add(st['p0'], mul(unit(sub(st['p1'], st['p0'])), 16))
            end = dict((k, copy.deepcopy(part[k])) for k in ('a', 'status', 'frame_a', 'pad',
                                                              'stop_block'))
            sq = [[-5, -5], [5, -5], [5, 5], [-5, 5]]
            end.update(name=name, mount={'outline_xy': sq, 'pieces_xy': [sq], 'z': [8, 12]})
            d['end_link'] = end
            r = dump_result(d, 'piper')
            self.assertEqual((r.verdict, r.codes), (FAIL, [HEAD] * 8), name)

    def test_R5_37_no_printed_part_is_not_checked(self):
        d = stored_dump('piper')
        for L in d['links']:
            L['status'] = 'refused'
        r = dump_result(d, 'piper')
        self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, ['R5 no printed part']))

    def test_R5_38_a_wrong_joint_label_does_not_raise(self):
        d = stored_dump('piper')
        d['modules'][2]['joint'] = 'no_such_joint'
        r = dump_result(d, 'piper')
        self.assertEqual(r.verdict, PASS)
        self.assertEqual(r.numbers, stored_result('piper').numbers)

    def test_R5_39_part_local_checks_run_before_placement(self):
        # Codex EXO-651: an unplaced link 0.2 mm wide fails on its section
        d = stored_dump('piper')
        L = link(d, 'link_34')
        L['frame_a']['t'][0] += 1.0
        L['section']['width'] = 0.2
        r = dump_result(d, 'piper')
        self.assertEqual((r.verdict, r.codes), (FAIL, [SECTION]))
        self.assertTrue(any('link_34' in x for x in r.not_checked))
        # ... and valid otherwise: NOT CHECKED, never a pass
        d = stored_dump('piper')
        link(d, 'link_34')['frame_a']['t'][0] += 1.0
        r = dump_result(d, 'piper')
        self.assertEqual((r.verdict, r.codes), (NOT_CHECKED, [UNPLACED]))


class GenV5Mounts(unittest.TestCase):
    """Generator v5's mounts and stop supports (EXO-916, EXO-965), on real plans
    (common/tests/fixtures/dumps_gen_v5): R5-52 to R5-62."""

    INSERT_SHALLOW, INSERT_THROUGH = 'R5 insert bore too shallow', 'R5 insert bore through its part'
    INSERT_WALL, SCREW = 'R5 insert wall too thin', 'R5 screw does not hold'

    def test_R5_52_a_bored_mount_is_one_outline_with_its_inner_loop(self):
        # the 24 ring sectors and the declared outer outline plus the bore's circle: one solid
        # (it was NOT CHECKED, 16.683 mm apart, the inner loop not read)
        r = dump_result(stored_dump('ur5e', 'gen-v5'), 'ur5e')
        self.assertEqual(r.verdict, PASS, [x.text for x in r.reasons])
        self.assertLess(r.information['parts']['end_A6']['outline_deviation_mm']
                        ['mount block'], OUTLINE_AGREE_TOL_MM)
        for edit in (lambda b: b.update(x=1.0), lambda b: b.update(r=15.0),
                     lambda b: b['inner_xy'].__setitem__(0, [16.5, 0.0])):
            d = stored_dump('ur5e', 'gen-v5')
            edit(d['end_link']['mount']['bore'])
            r = dump_result(d, 'ur5e')
            self.assertEqual(r.verdict, NOT_CHECKED)
            self.assertTrue(found(r, OUTLINES, 'end_A6'))

    def test_R5_53_rings_round_every_bore(self):
        # an insert bore's ring to the inner bore: the bore grown to r 20 leaves 0.95 mm
        d = stored_dump('ur5e', 'gen-v5')
        mo = d['end_link']['mount']
        R = max(math.hypot(*q) for q in mo['outline_xy'])
        mo.update(bored(R, 20.0))
        r = dump_result(d, 'ur5e')
        rings = found(r, RING, 'end_A6')                # to the 24-gon round the bore: its
        self.assertTrue(rings)                          # corners 0.17 mm past the circle
        self.assertTrue(0.7 < rings[0].numbers['ring_mm'] < 25.0 - 4.05 - 20.0)

    def test_R5_54_an_insert_bore_as_deep_as_its_insert_inside_its_part(self):
        d = stored_dump('ur5e', 'gen-v5')               # M6: 12.7 mm long, bored 13.7
        d['end_link']['mount']['holes'][0]['depth'] = 10.0
        self.assertTrue(found(dump_result(d, 'ur5e'), self.INSERT_SHALLOW, 'end_A6'))
        d = stored_dump('ur5e', 'gen-v5')               # face z 16 over the pad's z 0
        d['end_link']['mount']['holes'][0]['depth'] = 16.5
        self.assertTrue(found(dump_result(d, 'ur5e'), self.INSERT_THROUGH, 'end_A6'))
        r = dump_result(stored_dump('unitree_z1', 'gen-v5'), 'unitree_z1')
        rows = r.information['parts']['end_A6']['insert_bores']
        self.assertEqual(set(x['thread'] for x in rows), {'M3'})
        self.assertEqual([x['length_mm'] for x in rows[:1]], [5.7])

    def test_R5_55_an_insert_walled_as_its_maker_asks_and_as_declared(self):
        d = stored_dump('kuka_iiwa14', 'gen-v5')        # M6 bores: the maker's 3.3 mm wall
        self.assertEqual(dump_result(d, 'kuka_iiwa14').verdict, PASS)
        mo = d['end_link']['mount']
        R = max(math.hypot(*q) for q in mo['outline_xy'])
        mo.update(bored(R - 0.4, 15.75))                # 2.97 mm to the rim: over 2, under 3.3
        r = dump_result(d, 'kuka_iiwa14')
        self.assertEqual([x.code for x in r.reasons], [self.INSERT_WALL])
        self.assertIn('the insert maker', r.reasons[0].text)
        d = stored_dump('kuka_iiwa14', 'gen-v5')        # a wall declared thicker than drawn
        d['end_link']['mount']['holes'][0]['wall'] = 4.0
        self.assertTrue(found(dump_result(d, 'kuka_iiwa14'), self.INSERT_WALL, 'end_A7'))

    def test_R5_56_a_cup_is_its_own_printed_part(self):
        # SO-101: the pad and the cup, each judged on its own; the rotor screws are driven
        # before the cup goes on (their heads free), the cup's own screws end 34.2 mm short
        r = dump_result(stored_dump('so101', 'gen-v5'), 'so101')
        self.assertEqual(sorted(r.information['parts']), ['end_A5', 'end_A5.cup', 'link_A12',
                                                          'link_A23', 'link_A34', 'link_A45'])
        self.assertEqual(sorted(set(x.code for x in r.reasons)), [self.SCREW])
        self.assertEqual(len(found(r, self.SCREW, 'end_A5.cup')), 4)
        self.assertFalse(found(r, HEAD))
        self.assertEqual(r.information['part_count']['printed_parts'], 6 + 2 * 5)

    def test_R5_57_a_cup_screw_engages_its_insert(self):
        # ViperX: M3 x 8 from a seat at z 12 end 4.0 mm into the pad's insert (an ISO 4032
        # M3 nut is 2.4 high); x 6 reaches 2.0, x 14 ends below the bore
        r = dump_result(stored_dump('vx300s', 'gen-v5'), 'vx300s')
        self.assertFalse(found(r, self.SCREW))
        for length, why in ((6.0, 'reaches 2.00 mm'), (14.0, 'below its insert')):
            d = stored_dump('vx300s', 'gen-v5')
            for sc in d['end_link']['mount']['second_body']['screws']:
                sc['length_mm'] = length
            got = found(dump_result(d, 'vx300s'), self.SCREW, 'end_A6.cup')
            self.assertEqual(len(got), 4, length)
            self.assertIn(why, got[0].text)

    def test_R5_58_the_cup_does_not_press_on_a_rotor_head(self):
        d = stored_dump('vx300s', 'gen-v5')
        d['end_link']['mount']['second_body']['head_pockets'].pop(0)
        got = found(dump_result(d, 'vx300s'), HEAD, 'end_A6.cup')
        self.assertEqual(len(got), 1)
        self.assertIn('rotor M3 at (11.0, 0.0)', got[0].text)

    def test_R5_59_the_pads_inserts_and_dowel_under_a_cup(self):
        d = stored_dump('vx300s', 'gen-v5')
        sb = d['end_link']['mount']['second_body']
        sb['pad_inserts'][0].update(x=13.0, y=3.0)       # next to the rotor screw at 0 deg
        sb['screws'][0].update(x=13.0, y=3.0)
        rings = found(dump_result(d, 'vx300s'), RING, 'end_A6')
        self.assertTrue(rings)
        self.assertIn('pad insert', rings[0].text)

    def test_R5_60_a_stop_supports_root(self):
        # a buttress or a pad ear is part of the stator or the link, its root the 3 mm wall too
        r = dump_result(stored_dump('kuka_iiwa14', 'gen-v5'), 'kuka_iiwa14')
        self.assertEqual(r.information['stators']['A7.stator']['stop_roots'][1]['block'],
                         'buttress')
        d = stored_dump('kuka_iiwa14', 'gen-v5')
        d['modules'][6]['joint_stop']['buttress']['arc_deg'] = 5.0       # 2.36 mm at r 27
        self.assertTrue(found(dump_result(d, 'kuka_iiwa14'), STOP_ROOT))
        d = stored_dump('kuka_iiwa14', 'gen-v5')
        d['end_link']['stop_block']['pad_ear']['arc_deg'] = 5.0          # 2.27 mm at r 26
        got = found(dump_result(d, 'kuka_iiwa14'), STOP_ROOT, 'end_A7')
        self.assertTrue(got)
        self.assertEqual(got[0].numbers['block'], 'pad ear')

    def test_R5_61_holes_beside_a_register_boss(self):
        # Z1: the 56 mm boss covers 0.25 mm of each M3 insert bore on 59.5 (the robot's boss
        # has scallops for them); a 50 mm boss leaves them clear
        r = dump_result(stored_dump('unitree_z1', 'gen-v5'), 'unitree_z1')
        rings = found(r, RING, 'end_A6')
        self.assertTrue(rings)
        self.assertAlmostEqual(rings[0].numbers['ring_mm'], -0.25, places=2)
        d = stored_dump('unitree_z1', 'gen-v5')
        d['end_link']['mount']['register'].update(d=50.0, r=25.0)
        self.assertFalse(found(dump_result(d, 'unitree_z1'), RING, 'end_A6'))

    def test_R5_63_holes_beside_a_cut_boss(self):
        # EXO-983: Z1's boss cut back r 4.1 round each M3 bore (generator v5 at c179ffa,
        # register.scallops) leaves them clear and their walls whole; cut-outs of r 1.5 leave
        # the boss over each bore by 0.25 mm, and so does a bore left uncut
        d = scalloped(stored_dump('unitree_z1', 'gen-v5'))
        r = dump_result(d, 'unitree_z1')
        self.assertEqual(r.verdict, PASS)
        self.assertFalse(found(r, RING, 'end_A6'))
        for d in (scalloped(stored_dump('unitree_z1', 'gen-v5'), 1.5),
                  scalloped(stored_dump('unitree_z1', 'gen-v5'), holes=[(-29.75, 0.0)])):
            rings = found(dump_result(d, 'unitree_z1'), RING, 'end_A6')
            self.assertTrue(rings)
            self.assertAlmostEqual(rings[0].numbers['ring_mm'], -0.25, places=2)
        # a cut-out that cuts the boss but too little (r 1.0, 1.25 mm inside each bore's centre)
        k = 28.5 / 29.75
        d = stored_dump('unitree_z1', 'gen-v5')
        scalloped(d, 1.0, [(h['x'] * k, h['y'] * k) for h in d['end_link']['mount']['holes']])
        rings = found(dump_result(d, 'unitree_z1'), RING, 'end_A6')
        self.assertTrue(rings)
        self.assertAlmostEqual(rings[0].numbers['ring_mm'], -0.039, delta=0.002)

    def test_R5_62_holes_in_a_recess_pocket(self):
        # Gen3: the four M5 open in the floor of the 71.05 recess pocket (no bound); one moved
        # across its edge has none
        d = stored_dump('kinova_gen3', 'gen-v5')
        self.assertEqual(dump_result(d, 'kinova_gen3').verdict, PASS)
        h = d['end_link']['mount']['holes'][0]
        k = 35.525 / math.hypot(h['x'], h['y'])
        h.update(x=h['x'] * k, y=h['y'] * k)
        rings = found(dump_result(d, 'kinova_gen3'), RING, 'end_A7')
        self.assertTrue(rings)
        self.assertIn('register pocket', rings[0].text)


def bored(R, rb, n=24):
    """A mount block bored through (generator v5's bore: n ring sectors, its outer outline and
    its bore record)."""
    pieces = []
    for k in range(n):
        a0, a1 = 2.0 * math.pi * k / n, 2.0 * math.pi * (k + 1) / n
        rr = rb / math.cos((a1 - a0) / 2.0)
        pieces.append([[R * math.cos(a0 + (a1 - a0) * i / 3.0),
                        R * math.sin(a0 + (a1 - a0) * i / 3.0)] for i in range(4)] +
                      [[rr * math.cos(a1), rr * math.sin(a1)],
                       [rr * math.cos(a0), rr * math.sin(a0)]])
    return {'pieces_xy': pieces,
            'outline_xy': [[R * math.cos(math.radians(a)), R * math.sin(math.radians(a))]
                           for a in range(0, 360, 5)],
            'bore': {'x': 0.0, 'y': 0.0, 'r': rb, 'inner_xy': [
                [rb * math.cos(2.0 * math.pi * k / 72.0), rb * math.sin(2.0 * math.pi * k / 72.0)]
                for k in range(72)]}}


class Information(unittest.TestCase):

    def test_R5_27_bed_fit_is_information(self):
        for key in ('ur5e', 'ur10e', 'kinova_jaco2'):
            r = stored_result(key)
            self.assertEqual(r.verdict, PASS, key)
            bed = r.information['bed_fit']
            self.assertIn('link_23', bed['fits_no_printer'], key)
            self.assertEqual(bed['longest_part'], 'link_23')
            self.assertFalse(any(bed['longest']['beds'][p]['diagonal'] for p in ('P1S', 'H2S')))
        r = stored_result('yam')
        self.assertEqual(r.information['bed_fit']['fits_no_printer'], [])
        self.assertTrue(r.information['bed_fit']['longest']['beds']['H2S']['straight'])
        self.assertGreater(r.information['printed_mass']['total_g'], 0.0)
        self.assertEqual(r.information['part_count']['printed_parts'], 5 + 2 * 6)

    def test_R5_28_plate_thickness_is_rule_1s(self):
        r = fixture_result('fable_E4.patch.json')          # link_23's plate 1 mm thick
        self.assertTrue(any('plate and pad thickness' in x for x in r.not_checked))
        # what fails on link_23 is measured, not the thickness: the ribbon now crosses the
        # thin plate's free face at the opening and under the insert heads
        self.assertEqual(r.verdict, FAIL)
        self.assertEqual(sorted(set(x.code for x in r.reasons
                                    if x.numbers.get('part') == 'link_23')), [HEAD, RING, WEB])
        self.assertEqual(sorted(x.numbers['screw'] for x in found(r, HEAD, 'link_23')),
                         ['insert M3 0 deg', 'insert M3 180 deg', 'insert M3 270 deg'])


if __name__ == '__main__':
    unittest.main()
