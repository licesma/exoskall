"""Rule 5 tests: one per CHECKLIST.md line (test_R5_NN_...), planted faults caught by reason
code and valid arms that must pass, on the stored dumps (checker.common.testing) and the
audits' fixtures (fixtures/*.patch.json). Plus the interface and the rule's own conventions.

    python3 -I -m unittest checker.rule5_printable.tests.test_check
"""
import copy
import math
import os
import unittest

from checker.common.collision import Prim
from checker.common.geometry2d import point_in_poly, seg_dist
from checker.common.proxies import OUTLINE_TOL_MM, Part
from checker.common.results import FAIL, NOT_CHECKED, PASS, VERDICTS, RuleResult
from checker.common.ribbon import arc_info
from checker.common.testing import arm_of, load_fixture, patched_dump, stored_arm, stored_dump
from checker.common.transforms import add, mul, xf
from checker.rule5_printable import RULE, TITLE, check
from checker.rule5_printable.check import (NOT_COVERED, OUTLINE_AGREE_TOL_MM, REASONS,
                                           WEB_MIN_MM)
from checker.rule5_printable.parts import printed_parts

RULE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WEB, RING, HEAD = 'R5 web under 3.0', 'R5 screw ring under 2.0', 'R5 plate or wall on a screw head'
SECTION, BEND = 'R5 section under the smallest printed link', 'R5 bend radius'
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
    """The reasons of `result` with this code (on this part)."""
    return [r for r in result.reasons
            if r.code == code and (part is None or r.numbers.get('part') == part)]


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


def panda_end_link(hub_half=7.0, solid=False):
    """gen-v0 Panda with a synthetic gen-v2 end link on its last rotor (scorer-3's
    EndLink.make): a hub of half width `hub_half` and four corner blocks leave a slot over
    each rotor screw; `solid` makes the mount one 44 x 44 block."""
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
        'mount': {'outline_xy': big if solid else hub,
                  'pieces_xy': [big] if solid else [hub] + corners, 'z': [8.0, 107.0]}}
    return d


def yam_v2_channelled(holes=(), pin=None):
    """gen-v2 YAM with its end link's slots widened to channels leaving 3.7 mm from each rotor
    screw to the block (gen-v3's 2.1 mm ring by construction, b94b593: the slot walls from
    3.5 to 3.7, the hub from 7.5 to 7.3) and the tool's flange holes and pin (x, y, r)."""
    d = stored_dump('yam', 'gen-v2')
    mo = d['end_link']['mount']

    def widen(v):
        for was, now in ((3.5, 3.7), (7.5, 7.3)):
            if abs(abs(v) - was) < 1e-6:
                return math.copysign(now, v)
        return v
    mo['outline_xy'] = [[widen(x), widen(y)] for x, y in mo['outline_xy']]
    mo['holes'] = [{'x': x, 'y': y, 'r': r} for x, y, r in holes]
    mo['pin'] = None if pin is None else {'x': pin[0], 'y': pin[1], 'r': pin[2]}
    return d


def add_box(arm, body, frame, centre_local, half):
    """A foreign solid, a box in a module frame, added to the arm's proxy model."""
    arm.model.add_part(Part('planted', body, [Prim('box', half, frame[0],
                                                   xf(frame, centre_local))], None, 'planted'))
    return arm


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

    def test_no_plan_fails_and_an_unplaced_part_is_not_checked(self):
        d = stored_dump('piper')
        d['urdf_sha256'] = '0' * 64                      # a plan for another URDF
        r = dump_result(d, 'piper')
        self.assertEqual((r.verdict, r.codes), (FAIL, ['R5 no plan']))
        d = stored_dump('piper')
        fa = link(d, 'link_34')['frame_a']
        fa['t'] = [fa['t'][0] + 1.0, fa['t'][1], fa['t'][2]]   # its pad off module A3's rotor
        r = dump_result(d, 'piper')
        self.assertEqual(r.verdict, NOT_CHECKED)
        self.assertEqual(r.codes, ['R5 part not on its modules'])
        self.assertNotIn('link_34', r.numbers['ring_min_mm'])

    def test_bend_cap(self):
        # the planner's cap (pairgen.BEND_MAX_DEG 135): link_45's 90 deg bend opened to 150
        d = stored_dump('yam')
        sg = [s for s in link(d, 'link_45')['centre_line'] if s['type'] == 'arc'][0]
        c, r, _ax, e1, e2, _th = arc_info(sg)

        def at(deg):
            a = math.radians(deg)
            return list(add(c, add(mul(e1, r * math.cos(a)), mul(e2, r * math.sin(a)))))
        sg['pm'], sg['p1'] = at(75.0), at(150.0)
        res = dump_result(d, 'yam')
        bad = found(res, 'R5 bend over 135 deg', 'link_45')
        self.assertEqual(len(bad), 1, res.reasons)
        self.assertAlmostEqual(bad[0].numbers['turn_deg'], 150.0, places=6)
        self.assertFalse(found(stored_result('yam'), 'R5 bend over 135 deg'))


class Web(unittest.TestCase):

    def test_R5_01_plate_outline_scaled(self):
        for name, web in (('fable_E1_0990.patch.json', 2.704), ('fable_E1_0985.patch.json', 2.556),
                          ('fable_E1_0980.patch.json', 2.408)):
            bad = found(fixture_result(name), WEB, 'link_23')
            self.assertEqual(len(bad), 1, name)
            self.assertAlmostEqual(bad[0].numbers['web_mm'], web, delta=0.001)

    def test_R5_02_rim_moved_in_half_a_millimetre(self):
        bad = found(fixture_result('codex_web_2_5.patch.json'), WEB, 'link_23')
        self.assertEqual(len(bad), 1)
        self.assertAlmostEqual(bad[0].numbers['web_mm'], 2.50002, delta=1e-4)

    def test_R5_03_a_claimed_smaller_opening_changes_nothing(self):
        lie = fixture_result('fable_E2.patch.json')        # outline 0.98 and a 1 mm smaller box
        honest = fixture_result('fable_E1_0980.patch.json')  # the same outline, no claim
        self.assertEqual(len(found(lie, WEB, 'link_23')), 1)
        self.assertEqual(lie.numbers, honest.numbers)

    def test_R5_04_polygon_and_exact_outline_disagree(self):
        base = stored_result('yam')
        self.assertFalse(found(base, 'R5 outlines disagree'))
        gaps = [v['outline_gap_mm']['plate'] for v in base.information['parts'].values()]
        self.assertLess(max(gaps), OUTLINE_AGREE_TOL_MM)
        for name in ('fable_E3.patch.json', 'fable_E3b.patch.json'):
            r = fixture_result(name)
            self.assertEqual(len(found(r, 'R5 outlines disagree', 'link_23')), 1, name)
        # E3b shrinks the exact segments (the geometry measured): the web fails as well;
        # E3 shrinks only the polygon: the web on the exact outline is the base's
        self.assertEqual(len(found(fixture_result('fable_E3b.patch.json'), WEB, 'link_23')), 1)
        e3 = fixture_result('fable_E3.patch.json')
        self.assertEqual(e3.numbers['web_min_mm']['link_23'], base.numbers['web_min_mm']['link_23'])

    def test_R5_05_a_label_moves_no_measurement(self):
        base = stored_result('xarm6')
        relabelled = fixture_result('codex_xarm6_label_only.patch.json')
        self.assertEqual(relabelled.numbers, base.numbers)
        self.assertEqual(relabelled.codes, base.codes)
        self.assertAlmostEqual(base.numbers['web_min_mm']['link_56'], 2.999881, delta=1e-6)

    def test_R5_06_yam_webs_as_the_solids_measure_them(self):
        r = stored_result('yam')
        want = {'link_12': 3.0006, 'link_23': 3.0002, 'link_34': 3.0001, 'link_45': 9.2995,
                'link_56': 13.0655}
        for name, web in want.items():
            self.assertAlmostEqual(r.numbers['web_min_mm'][name], web, delta=1e-4)
            self.assertGreaterEqual(r.numbers['web_min_mm'][name], WEB_MIN_MM)
        self.assertFalse(found(r, WEB))


class ScrewRings(unittest.TestCase):

    def test_R5_07_plate_pulled_in_toward_the_inserts(self):
        d = stored_dump('yam')
        scale_plate(d, 'link_45', 0.8)
        bad = found(dump_result(d, 'yam'), RING, 'link_45')
        self.assertEqual(len(bad), 1)
        d = stored_dump('yam')
        d['module']['inserts']['radius'] = 27.0            # a dump's module record moves nothing
        self.assertEqual(dump_result(d, 'yam').numbers, stored_result('yam').numbers)

    def test_R5_08_rotor_pad_r15_leaves_a_thin_counterbore_wall(self):
        bad = found(fixture_result('codex_ring_pad_r15.patch.json'), RING, 'link_23')
        self.assertEqual(len(bad), 1)
        self.assertAlmostEqual(bad[0].numbers['ring_mm'], 15.0 - 11.0 - 3.1, places=9)
        self.assertIn('pad rim (counterbore wall)', bad[0].text)

    def test_R5_09_gen_v2_end_link_slots_leave_1_90(self):
        for key, end in (('yam', 'end_A6'), ('so101', 'end_A5'), ('franka_panda', 'end_A7')):
            r = stored_result(key, 'gen-v2')
            self.assertEqual(r.codes, [RING], key)
            bad = found(r, RING, end)
            self.assertEqual(len(bad), 1, key)
            self.assertAlmostEqual(bad[0].numbers['ring_mm'], 3.5 - 1.6, places=9)
            self.assertEqual(bad[0].numbers['rings_under'], 4)
            self.assertIn('bounded by the mount block', bad[0].text)
        # the synthetic end link of scorer-3's test: 1.900 with a 7.5 hub, 2.4 with a 7.0 one
        r = dump_result(panda_end_link(hub_half=7.5), 'franka_panda')
        self.assertIn('screw ring 1.900 mm', found(r, RING, 'end_A7')[0].text)
        r = dump_result(panda_end_link(hub_half=7.0), 'franka_panda')
        self.assertFalse([x for x in r.reasons if x.numbers.get('part') == 'end_A7'])
        self.assertAlmostEqual(r.numbers['ring_min_mm']['end_A7'], 2.4, places=9)

    def test_R5_10_route_mutations_pad_r5_and_width_0_2(self):
        d = stored_dump('piper')
        link(d, 'link_23')['pad']['r'] = 5.0               # the r 11 holes off the pad
        self.assertEqual(len(found(dump_result(d, 'piper'), RING, 'link_23')), 1)
        d = stored_dump('piper')
        link(d, 'link_23')['section']['width'] = 0.2
        self.assertEqual(len(found(dump_result(d, 'piper'), SECTION, 'link_23')), 1)

    def test_R5_25_flange_holes_and_dowel_pin_on_the_mount_face(self):
        s = 15.75 / math.sqrt(2.0)                          # a 31.5 mm pitch circle
        holes = [(sx * s, sy * s, 2.0) for sx in (1, -1) for sy in (1, -1)]
        pin = (20.0 * math.cos(math.radians(22.5)), 20.0 * math.sin(math.radians(22.5)), 1.5)
        r = dump_result(yam_v2_channelled(holes, pin), 'yam')
        rings = r.information['parts']['end_A6']['rings']
        self.assertEqual(len([x for x in rings if x['face'] == 'mount face']), 5)
        self.assertFalse(found(r, RING, 'end_A6'))          # gen-v3's channels: 2.1 mm
        self.assertAlmostEqual(r.numbers['ring_min_mm']['end_A6'], 2.1, places=9)
        far = [(22.0 / math.sqrt(2.0), 22.0 / math.sqrt(2.0), 2.0)] + holes[1:]
        bad = found(dump_result(yam_v2_channelled(far, pin), 'yam'), RING, 'end_A6')
        self.assertEqual(len(bad), 1)
        self.assertIn('flange hole 45 deg, mount face, bounded by the mount block outline',
                      bad[0].text)
        r = dump_result(yam_v2_channelled(holes, (13.0, 12.5, 1.5)), 'yam')   # pin on a hole
        self.assertEqual(len(found(r, RING, 'end_A6')), 1)
        pin_ring = [x for x in r.information['parts']['end_A6']['rings']
                    if x['screw'].startswith('dowel pin')][0]
        self.assertEqual(pin_ring['bound'], 'flange hole')
        self.assertLess(pin_ring['ring_mm'], 0.0)


class BendsAndSection(unittest.TestCase):

    def test_R5_11_a_wider_ribbon_thins_the_inside_wall(self):
        d = stored_dump('yam')
        link(d, 'link_45')['section']['width'] = 54.0
        r = dump_result(d, 'yam')
        bad = found(r, BEND, 'link_45')
        self.assertEqual(len(bad), 1)
        self.assertAlmostEqual(r.numbers['bend_wall_min_mm']['link_45'], 4.0, places=6)
        self.assertAlmostEqual(stored_result('yam').numbers['bend_wall_min_mm']['link_45'], 5.0,
                               places=6)

    def test_R5_12_sections_under_the_smallest_printed_link(self):
        for name in ('fable_E5.patch.json', 'fable_E6.patch.json'):
            r = fixture_result(name)
            self.assertEqual(sorted(x.numbers['part'] for x in found(r, SECTION)),
                             ['link_12', 'link_23', 'link_34', 'link_45', 'link_56'], name)

    def test_R5_13_a_sharp_corner_is_rule_1s(self):
        r = fixture_result('fable_B4.patch.json')          # link_45's bend replaced by a corner
        self.assertFalse(found(r, BEND) + found(r, 'R5 bend over 135 deg'))
        self.assertNotIn('link_45', r.numbers['bend_r_min_mm'])
        self.assertEqual(r.codes, stored_result('yam').codes)


class ScrewHeads(unittest.TestCase):

    def test_R5_14_yam_link_12_plate_over_two_rotor_screws(self):
        r = stored_result('yam')
        self.assertEqual(r.verdict, FAIL)
        self.assertEqual(r.codes, [HEAD, HEAD])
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
        screws = [x.numbers['screw'] for x in found(dump_result(d, 'yam'), HEAD, 'link_23')]
        self.assertIn('rotor M3 0 deg', screws)

    def test_R5_16_wall_on_link_34s_pad(self):
        screws = [x.numbers['screw'] for x in found(fixture_result('fable_E7.patch.json'), HEAD,
                                                    'link_34')]
        self.assertIn('rotor M3 90 deg', screws)

    def test_R5_17_plate_moved_onto_an_exposed_head(self):
        bad = found(fixture_result('codex_plate_on_exposed_head.patch.json'), HEAD, 'link_12')
        self.assertEqual([(x.numbers['screw'], x.numbers['under']) for x in bad],
                         [('rotor M3 0 deg', ['link_23.plate'])])

    def test_R5_18_foreign_plate_buried_in_a_head_below_the_pad_face(self):
        bad = found(fixture_result('codex_buried_head_foreign_plate.patch.json'), HEAD, 'link_56')
        self.assertTrue(any(x.numbers['screw'] == 'rotor M3 0 deg' and
                            'link_23.plate' in x.numbers['under'] for x in bad), bad)

    def test_R5_19_own_plate_round_a_head_below_the_pad_face(self):
        # scorer-3 passed this (it tested the link's own plate in the top millimetre only)
        self.assertEqual(stored_result('piper').verdict, PASS)
        bad = found(fixture_result('codex_buried_head_own_plate.patch.json'), HEAD, 'link_23')
        self.assertTrue(any(x.numbers['screw'] == 'rotor M3 0 deg' and
                            x.numbers['under'] == ['link_23.plate'] for x in bad), bad)

    def test_R5_20_thin_strip_in_and_over_a_head(self):
        for name in ('codex_strip_in_head_z7.patch.json', 'codex_strip_over_head_z8_5.patch.json'):
            bad = found(fixture_result(name), HEAD, 'link_12')
            self.assertEqual([(x.numbers['screw'], x.numbers['under']) for x in bad],
                             [('rotor M3 0 deg', ['link_23.ribbon'])], name)

    def test_R5_21_piper_as_planned(self):
        # the stored PiPER cards are scorer failures; scorer-3's rule5 on this dump passes
        r = fixture_result('codex_piper_control.patch.json')
        self.assertEqual(r.verdict, PASS)
        self.assertEqual(r.numbers, stored_result('piper').numbers)
        self.assertEqual(set(r.numbers['screws_covered'].values()), {0})

    def test_R5_22_solid_end_block_over_the_rotor_screws(self):
        r = dump_result(panda_end_link(solid=True), 'franka_panda')
        bad = found(r, HEAD, 'end_A7')
        self.assertEqual(len(bad), 4)
        self.assertTrue(all('end_A7.mount' in x.numbers['under'] for x in bad))
        self.assertEqual(len(found(r, RING, 'end_A7')), 1)

    def test_R5_23_a_slab_above_the_heads_is_driver_access_only(self):
        # Fable E8 as built is no slab: the swept section stands 52 mm tall on the 90 deg head
        # and its return straight lies on the 270 deg head (the checker sweeps one transported
        # section), so it fails rightly. The slab Fable meant: a box 2 mm above the heads.
        e8 = fixture_result('fable_E8.patch.json')
        self.assertEqual(sorted(x.numbers['screw'] for x in found(e8, HEAD, 'link_34')
                                if x.numbers['screw'].startswith('rotor')),
                         ['rotor M3 270 deg', 'rotor M3 90 deg'])
        arm = stored_arm('yam')
        part = [p for p in printed_parts(arm.model) if p.name == 'link_34'][0]
        add_box(arm, part.body, part.pad_frame, (0.0, 11.0, 15.0), (8.0, 8.0, 4.0))  # z 11..19
        r = check(arm)
        self.assertFalse(found(r, HEAD, 'link_34'))
        paths = r.information['parts']['link_34']['driver_path_blocked']
        self.assertIn({'screw': 'rotor M3 90 deg', 'under': ['planted']}, paths)

    def test_R5_24_end_link_driver_path_is_information(self):
        r = stored_result('yam', 'gen-v2')
        self.assertEqual(r.numbers['screws_covered']['end_A6'], 0)
        self.assertEqual(r.information['parts']['end_A6']['driver_path_blocked'], [])
        arm = arm_of(panda_end_link(), 'franka_panda')
        part = [p for p in printed_parts(arm.model) if p.is_end_link][0]
        add_box(arm, part.body, part.pad_frame, (11.0, 0.0, 14.0), (2.0, 2.0, 2.0))  # z 12..16
        r = check(arm)
        self.assertFalse(found(r, HEAD, 'end_A7'))
        self.assertIn({'screw': 'rotor M3 0 deg', 'under': ['planted']},
                      r.information['parts']['end_A7']['driver_path_blocked'])

    def test_R5_26_the_proxies_hold_all_plate_material(self):
        # Codex EXO-596: a point 0.999 mm inside link_Y56's plate lay outside the planner's own
        # proxy; the checker's plate pieces (outline simplified to OUTLINE_TOL_MM) hold it and
        # every point of every plate deeper than that, outside the opening
        arm = stored_arm('yam', 'gen-v2')
        for part in printed_parts(arm.model):
            if part.plate is None:
                continue
            pieces = [p.dims[0] for px in part.proxies if px.role == 'plate' for p in px.prims]
            zm = sum(part.plate.record['z']) / 2.0
            quad = arm.model.opening_quad(part.plate.module_frame, part.plate.R,
                                          part.plate.origin, zm)
            xs = [p[0] for p in part.plate.outline.polygon]
            ys = [p[1] for p in part.plate.outline.polygon]
            x = min(xs)
            while x < max(xs):
                y = min(ys)
                while y < max(ys):
                    p = (x, y)
                    if part.plate.outline.signed_distance(p) > OUTLINE_TOL_MM + 0.01 and \
                            not point_in_poly(p, quad) and \
                            min(seg_dist(p, quad[k], quad[(k + 1) % 4]) for k in range(4)) > 0.06:
                        self.assertTrue(any(point_in_poly(p, pc) for pc in pieces),
                                        (part.name, p))
                    y += 2.0
                x += 2.0
            if part.name == 'link_A56':
                p = (19.97537161343161, -16.64285218660884)
                self.assertAlmostEqual(part.plate.outline.signed_distance(p), 1.0, places=6)
                self.assertTrue(any(point_in_poly(p, pc) for pc in pieces))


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

    def test_R5_28_plate_thickness_has_no_threshold(self):
        r = fixture_result('fable_E4.patch.json')          # link_23's plate 1 mm thick
        self.assertTrue(any('plate thickness' in x for x in r.not_checked))
        # what fails on link_23 is measured, not the thickness: the ribbon now crosses the
        # thin plate's free face at the opening and under the insert heads
        self.assertEqual(sorted(set(x.code for x in r.reasons
                                    if x.numbers.get('part') == 'link_23')), [HEAD, RING, WEB])
        self.assertAlmostEqual(found(r, RING, 'link_23')[0].numbers['ring_mm'], -1.6, places=6)


if __name__ == '__main__':
    unittest.main()
