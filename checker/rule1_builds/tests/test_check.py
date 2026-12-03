"""Rule 1 tests: planted faults that must be caught and valid arms that must pass.

One test per CHECKLIST.md line, named after its id (test_R1_NN_...), each built on a stored dump
(checker.common.testing): a fixture patch from fixtures/ or the recipe the checklist gives; the
reviewers' reproductions (Codex EXO-645, Fable EXO-646) are lines R1-46 to R1-63. A fault is
asserted by its reason code and the words that name it; a valid arm by PASS.
`Checklist.test_every_line_has_a_test` keeps the two in step. Also here: valid stored plans, the
interface, every tolerance from both sides (`ToleranceEdges`), the run records one field at a
time, placement, the end link, numbers and information.
"""
import copy
import inspect
import math
import os
import re
import sys
import unittest

from checker.common.collision import Prim
from checker.common.dump import CLAIM_FIELDS
from checker.common.proxies import Part
from checker.common.results import FAIL, NOT_CHECKED, PASS, VERDICTS, RuleResult
from checker.common.testing import (arm_of, documented_joint_stops, load_fixture, patched_dump,
                                    stored_arm, stored_dump)
from checker.common.transforms import I3, add, col, cross, frame_of, mm, mul, mv, rod, sub, unit
from checker.rule1_builds import RULE, TITLE, check
from checker.rule1_builds.check import (CONNECT_OVERLAP_MM, CONNECT_TOL_MM, DIMENSION_TOL_MM,
                                        END_LINK_INVALID, END_LINK_NONE, END_LINK_NOT_MEASURED,
                                        END_LINK_VALID, NUMBERS, PLATE_SEAT_TOL_MM,
                                        SECTION_TOL_DEG, TANGENT_TOL_DEG)

RULE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SEED = 'R1 rescued by the adapter seed'
ONE_BODY = 'R1 link not one connected body'
NOT_BETWEEN = 'R1 link not between consecutive modules'
LANDING = 'R1 link runs into its own module'
INVALID = 'R1 plan record invalid'
PARTS = 'R1 part dimensions differ from the doc'
MODULE_DIMS = 'R1 module dimensions differ from the doc'
HUB = [[-7.5, -7.5], [7.5, -7.5], [7.5, 7.5], [-7.5, 7.5]]
SQUARE_1 = [[-1, -1], [1, -1], [1, 1], [-1, 1]]


def fixture(name):
    """The dump a fixture patch in tests/fixtures/ describes."""
    return patched_dump(load_fixture(RULE_DIR, name))


def judge(dump, **kw):
    """Rule 1 on a dump dict (the corpus URDF unless urdf_path is given)."""
    return check(arm_of(dump, **kw))


def link(d, name):
    return [L for L in d['links'] if L['name'] == name][0]


def module(d, label):
    return [m for m in d['modules'] if m['label'] == label][0]


def tangent(sg):
    return unit(sub(tuple(sg['p1']), tuple(sg['p0'])))


def width_direction(sg):
    """The ribbon's width direction on a straight: tangent x section normal."""
    return unit(cross(tangent(sg), tuple(sg['n0'])))


def shorten_last_segment(L, mm_):
    """Move the end of a link's last straight back by mm_ along it."""
    sg = L['centre_line'][-1]
    sg['p1'] = list(sub(tuple(sg['p1']), mul(tangent(sg), mm_)))


def turn_planned_section(sg, deg, keys=('n0', 'n1')):
    """Turn the planner's section normals of one segment about its tangent: the swept section,
    carried from the link's first normal, stays where it was."""
    for k in keys:
        sg[k] = list(mv(rod(tangent(sg), math.radians(deg)), tuple(sg[k])))


def split_first_straight(L, f=0.5):
    """The link's first straight as two collinear records meeting at fraction f."""
    sg = L['centre_line'][0]
    m = list(add(tuple(sg['p0']), mul(sub(tuple(sg['p1']), tuple(sg['p0'])), f)))
    L['centre_line'][0:1] = [dict(sg, p1=m), dict(sg, p0=list(m))]
    return L['centre_line'][0], L['centre_line'][1]


def move_straight(sg, v):
    for k in ('p0', 'p1'):
        sg[k] = list(add(tuple(sg[k]), v))


def move_arc_end(L, k, mm_):
    """Move arc k's end p1 (and the segment after it) radially out by mm_: the arc's declared
    end, centre and radius then disagree with its three points."""
    arc, after = L['centre_line'][k], L['centre_line'][k + 1]
    dv = mul(unit(sub(tuple(arc['p1']), tuple(arc['c']))), mm_)
    arc['p1'] = list(add(tuple(arc['p1']), dv))
    move_straight(after, dv)


def tilt_plate(P, deg):
    """Turn a plate frame about its own x axis."""
    P['R'] = [list(r) for r in mm(tuple(tuple(r) for r in P['R']),
                                  rod((1.0, 0.0, 0.0), math.radians(deg)))]


def sliver(shift_mm):
    """gen-v0 YAM with link_56's straight moved shift_mm across its width: past about 50.9 mm
    the ribbon meets its pad only in a thin cap (Fable EXO-675 #3: 51.3 mm, a 0.69 mm join)."""
    d = stored_dump('yam')
    sg = link(d, 'link_56')['centre_line'][0]
    move_straight(sg, mul(width_direction(sg), shift_mm))
    return d


def yam_with_end_link(status='planned'):
    """gen-v0 YAM with an end link on A6's rotor: a 15 x 15 mm hub standing on its pad
    (tools/test_score_arm.OwnerRule1.with_end_link)."""
    d = stored_dump('yam')
    F = frame_of(module(d, 'A6'))
    d['end_link'] = {'name': 'end_A6', 'a': 'A6', 'status': status,
                     'reason': None if status == 'planned' else 'planted refusal',
                     'frame_a': {'R': [list(r) for r in F[0]], 't': list(F[1])},
                     'pad': {'r': 26.0, 'z': [0.0, 8.0]}, 'stop_block': None,
                     'mount': {'outline_xy': HUB, 'pieces_xy': [HUB], 'z': [8.0, 20.0]}}
    return d


def plant_seed_rescue(d, events=True, crash=True):
    """The adapter's first-module seed, as gen-v0 records it (either field alone, or both)."""
    d['seed'] = {'crash_without_seed': 'planted' if crash else None,
                 'events': [{'joint': 'A1'}] if events else []}
    return d


class RuleOneTest(unittest.TestCase):

    def assertPasses(self, r):
        self.assertEqual(r.verdict, PASS, [x.text for x in r.reasons])

    def assertFailsWith(self, r, code, *words):
        """r FAILS with a reason of `code` whose text holds every one of `words`."""
        self.assertEqual(r.verdict, FAIL, [x.text for x in r.reasons])
        texts = [x.text for x in r.reasons if x.code == code]
        self.assertTrue(texts, 'no %r among %r' % (code, r.codes))
        self.assertTrue(any(all(w in t for w in words) for t in texts), (words, texts))

    def assertNotChecked(self, r, code, *words):
        self.assertEqual(r.verdict, NOT_CHECKED, [x.text for x in r.reasons])
        self.assertTrue(any(x.code == code and all(w in x.text for w in words)
                            for x in r.reasons), [(x.code, x.text) for x in r.reasons])

    def reason(self, r, code, word=''):
        return [x for x in r.reasons if x.code == code and word in x.text][0]


class GenV5(RuleOneTest):
    """Generator v5's stop supports and second body (EXO-916, EXO-965) on real plans
    (common/tests/fixtures/dumps_gen_v5): R1-70 to R1-73."""

    def test_R1_70_a_pad_ear_is_one_body_with_its_pad(self):
        d = stored_dump('kuka_iiwa14', 'gen-v5')
        self.assertPasses(judge(d))
        d['end_link']['stop_block']['pad_ear'].update(r_in=34.0, r_out=40.0, z=[-20.0, -12.0])
        r = judge(d)                                    # off its pad and under its block: a
        self.assertFailsWith(r, ONE_BODY, 'end_A7')     # second body, its record carrying
        self.assertFailsWith(r, INVALID, 'end_A7', 'pad ear')   # nothing

    def test_R1_71_a_block_standing_out_is_carried(self):
        # a block past its part's edge carried by nothing: the stator's r 27, the pad's r 26
        d = stored_dump('kuka_iiwa14', 'gen-v5')
        module(d, 'A1')['joint_stop']['buttress'] = None
        self.assertFailsWith(judge(d), INVALID, 'module 1 (A1)', 'no buttress')
        d = stored_dump('kuka_iiwa14', 'gen-v5')
        link(d, 'link_A12')['stop_block']['pad_ear'] = None
        self.assertFailsWith(judge(d), INVALID, 'link_A12', 'no pad ear')
        d = stored_dump('kuka_iiwa14', 'gen-v5')        # a buttress off the stator wall,
        module(d, 'A1')['joint_stop']['buttress'].update(z=[-40.0, -4.0])   # below it
        self.assertFailsWith(judge(d), INVALID, 'module 1 (A1)', 'leaves the stator wall')
        d = stored_dump('kuka_iiwa14', 'gen-v5')        # a lane stated that is not drawn
        module(d, 'A1')['joint_stop']['lane_r_out'] = 33.0
        self.assertFailsWith(judge(d), INVALID, 'module 1 (A1)', 'lane r 33')

    def test_R1_72_a_link_against_the_buttress_of_the_module_it_lands_on(self):
        d = stored_dump('kuka_iiwa14', 'gen-v5')
        arm = arm_of(d)
        bt = [p for p in arm.model.module_parts(2) if p.role == 'buttress'][0]   # A3's
        L = link(d, 'link_A23')                         # lands on A3
        part = Part('planted.over_the_buttress', 2, [Prim('box', (1.0, 1.0, 1.0), I3, bt.c)],
                    1, 'ribbon')
        arm.model.add_part(part)
        arm.model.link_parts[id(L)].append(part)
        self.assertFailsWith(check(arm), LANDING, 'A3.buttress')

    def test_R1_74_a_cups_screw_holes_take_its_screws(self):
        # Codex EXO-993 (EXO-1001): M3 cup screws drawn through 0.02 mm holes into 0.04 mm
        # counterbores passed; each hole is now held to its thread's clearance and head
        d = stored_dump('vx300s', 'gen-v5')
        for s in d['end_link']['mount']['second_body']['screws']:
            s.update(through_r=0.01, cbore_r=0.02)
        r = judge(d)
        self.assertFailsWith(r, 'R1 plan record invalid', 'ISO 273 fine clearance')
        self.assertFailsWith(r, 'R1 plan record invalid', 'ISO 4762')

    def test_R1_73_a_cup_is_a_second_body_seated_on_its_pad(self):
        for key in ('so101', 'vx300s'):
            self.assertPasses(judge(stored_dump(key, 'gen-v5')))
        d = stored_dump('vx300s', 'gen-v5')             # lifted 1 mm: it stands on nothing
        d['end_link']['mount']['z'][0] = 9.0
        d['end_link']['mount']['second_body']['z'][0] = 9.0
        self.assertFailsWith(judge(d), 'R1 second body not seated', 'end_A6')
        d = stored_dump('vx300s', 'gen-v5')             # two discs apart: two bodies
        disc = d['end_link']['mount']['pieces_xy'][0]
        d['end_link']['mount']['pieces_xy'] = [disc, [[x + 80.0, y] for x, y in disc]]
        self.assertFailsWith(judge(d), ONE_BODY, 'its cup')
        d = stored_dump('vx300s', 'gen-v5')             # a screw over no insert
        d['end_link']['mount']['second_body']['pad_inserts'].pop()
        self.assertFailsWith(judge(d), INVALID, 'second body', 'no pad insert under it')


class Interface(RuleOneTest):

    def test_returns_a_result_of_this_rule(self):
        for gen in ('gen-v0', 'gen-v2'):
            r = check(stored_arm('yam', gen))
            self.assertIsInstance(r, RuleResult)
            self.assertEqual((r.rule, r.title), (RULE, TITLE))
            self.assertIn(r.verdict, VERDICTS)
            self.assertEqual(sorted(r.numbers), sorted(NUMBERS))
            self.assertTrue(r.not_checked)

    def test_fixtures_rebuild(self):
        for f in sorted(os.listdir(os.path.join(RULE_DIR, 'tests', 'fixtures'))):
            if f.endswith('.patch.json'):
                self.assertEqual(fixture(f)['format'], 'exo-plan-dump/1', f)

    def test_pure_the_dump_is_not_changed(self):
        arm = stored_arm('so101', 'gen-v2')
        before = copy.deepcopy(arm.dump)
        first, second = check(arm), check(arm)
        self.assertEqual(arm.dump, before)
        self.assertEqual(first.to_dict(), second.to_dict())


class ValidPlans(RuleOneTest):
    """Stored plans that are complete and valid pass, with their numbers and information."""

    def test_stored_valid_plans_pass(self):
        for key, gen in (('yam', 'gen-v0'), ('so101', 'gen-v0'), ('ur3e', 'gen-v0'),
                         ('ur5e', 'gen-v0'), ('ur10e', 'gen-v0'), ('doosan_m1013', 'gen-v0'),
                         ('fanuc_lrmate200id', 'gen-v0'), ('yam', 'gen-v2'),
                         ('franka_panda', 'gen-v2')):
            r = check(stored_arm(key, gen))
            self.assertPasses(r)
            self.assertEqual(r.numbers['links_planned'], r.numbers['links_needed'], key)

    def test_numbers_and_information(self):
        r = check(stored_arm('yam'))
        self.assertEqual(r.numbers, {'links_planned': 5, 'links_needed': 5,
                                     'end_link': END_LINK_NONE})
        self.assertEqual(r.information['provenance']['label'], 'native, finished')
        self.assertEqual(r.information['urdf_identity'], 'matches')
        self.assertEqual([(x['name'], x['placement'], x['modules'], x['failed'])
                          for x in r.information['links']],
                         [('link_%d%d' % (k, k + 1), 'frame_a', [k - 1, k], [])
                          for k in range(1, 6)])
        self.assertEqual(check(stored_arm('yam', 'gen-v2')).numbers['end_link'], END_LINK_VALID)

    def test_link_rows_name_the_codes_and_a_refusal(self):
        r = check(stored_arm('so101', 'gen-v2'))
        rows = dict((x['name'], x) for x in r.information['links'])
        self.assertEqual(rows['link_A45']['failed'], ['R1 link refused'])
        said = link(stored_dump('so101', 'gen-v2'), 'link_A45')['reason']
        self.assertTrue(said)
        self.assertEqual(rows['link_A45']['reason'], said[:300])
        r = judge(fixture('fable_B4.patch.json'))
        self.assertEqual(r.information['links'][3]['failed'], ['R1 sharp corner'])


class PlantedFaults(RuleOneTest):
    """CHECKLIST R1-01 to R1-34, in order."""

    def test_R1_01_link_ends_10_mm_short_of_its_plate(self):
        r = judge(fixture('fable_B1.patch.json'))
        self.assertFailsWith(r, ONE_BODY, 'link_56', 'ribbon')

    def test_R1_02_link_2_mm_short_still_overlaps(self):
        self.assertPasses(judge(fixture('fable_B1b.patch.json')))

    def test_R1_03_link_starts_off_its_pad(self):
        self.assertFailsWith(judge(fixture('fable_B2.patch.json')), ONE_BODY, 'link_23')

    def test_R1_04_gap_in_the_centre_line(self):
        d = stored_dump('yam')
        del link(d, 'link_45')['centre_line'][1]
        self.assertFailsWith(judge(d), 'R1 centre line broken', 'link_45', 'breaks')

    def test_R1_05_link_cut_short_at_an_edge_entry(self):
        d = stored_dump('yam')
        shorten_last_segment(link(d, 'link_23'), 60.0)
        self.assertFailsWith(judge(d), ONE_BODY, 'link_23')

    def test_R1_06_module_slid_along_its_axis(self):
        # the fixture slides modules[1] (A2): link_12's plate and link_23's pad leave it
        r = judge(fixture('fable_A5.patch.json'))
        self.assertFailsWith(r, NOT_BETWEEN, 'link_12', 'plate sits under no module stator')
        self.assertFailsWith(r, NOT_BETWEEN, 'link_23', 'pad sits on no module rotor')
        self.assertEqual(r.codes.count('R1 link missing'), 2)

    def test_R1_07_module_spun_about_its_axis(self):
        # A4 spun: link_45's frame_a no longer matches A4's frame, so its pad is on no rotor
        # (link_34's plate still sits under A4: origin and axis unchanged)
        r = judge(fixture('fable_A6.patch.json'))
        self.assertFailsWith(r, NOT_BETWEEN, 'link_45', 'pad sits on no module rotor')
        self.assertFailsWith(r, 'R1 link missing', 'module 4 and module 5')

    def test_R1_08_link_absent_nothing_recorded(self):
        r = judge(fixture('fable_G1.patch.json'))
        self.assertEqual(r.codes, ['R1 link missing'])
        self.assertEqual(r.numbers['links_planned'], 4)

    def test_R1_09_links_1_deleted(self):
        r = judge(fixture('codex_missing_link.patch.json'))
        self.assertFailsWith(r, 'R1 link missing', 'module 2 and module 3')

    def test_R1_10_every_link_removed(self):
        r = judge(fixture('codex_no_links.patch.json'))
        self.assertEqual(r.codes, ['R1 link missing'] * 5)
        self.assertEqual(r.numbers['links_planned'], 0)

    def test_R1_11_ghost_copy_of_the_last_link(self):
        r = judge(fixture('codex_ghost_link_and_frame_mount.patch.json'))
        self.assertFailsWith(r, 'R1 extra link', 'link_56', 'ghost')

    def test_R1_12_counterfeit_piper(self):
        r = judge(fixture('codex_counterfeit_piper.patch.json'))
        self.assertFailsWith(r, 'R1 extra link', 'counterfeit')
        self.assertFalse([c for c in r.codes if 'budget' in c or 'returned' in c])
        self.assertEqual(r.information['provenance']['label'], 'native, stopped by budget')

    def test_R1_13_last_straight_10_mm_short(self):
        r = judge(fixture('codex_short_ribbon.patch.json'))
        self.assertFailsWith(r, ONE_BODY, 'link_56')

    def test_R1_14_centre_line_off_the_plate_material_on_it(self):
        self.assertPasses(judge(fixture('codex_connected_off_centre.patch.json')))

    def test_R1_15_twist_exported_flat(self):
        r = judge(fixture('codex_twist_exported_flat.patch.json'))
        self.assertFailsWith(r, 'R1 section not the one swept', 'link_23',
                             'turns 90.00 deg with no recorded roll')

    def test_R1_16_planned_section_rolled_swept_flat(self):
        r = judge(fixture('fable_F1.patch.json'))
        self.assertFailsWith(r, 'R1 section not the one swept', 'link_23',
                             'turns 30.00 deg with no recorded roll')

    def test_R1_17_section_rolled_30_deg(self):
        # planner and builder agree on the rolled section; the tilted ribbon cuts its module
        r = judge(fixture('fable_F2.patch.json'))
        self.assertFailsWith(r, LANDING, 'link_23.ribbon runs into A3.stator')
        self.assertNotIn('R1 section not the one swept', r.codes)

    def test_R1_18_section_rolled_90_deg(self):
        self.assertFailsWith(judge(fixture('fable_F3.patch.json')), LANDING,
                             'link_23.ribbon runs into A3.stator')

    def test_R1_19_link_through_its_own_landing_module(self):
        for f in ('fable_B3b_fp_run4.patch.json', 'fable_B3b_fp_run5.patch.json',
                  'fable_B3b_fp_run6.patch.json'):
            r = judge(fixture(f))
            self.assertIn('link_56.ribbon x A6.stator', self.reason(r, LANDING).numbers['hits'],
                          f)

    def test_R1_20_link_on_the_actuator_opening(self):
        self.assertFailsWith(judge(fixture('fable_B3c.patch.json')), LANDING,
                             'link_56.ribbon runs into A6.actuator below the plate')

    def test_R1_21_link_cuts_the_stator_rim(self):
        self.assertFailsWith(judge(fixture('fable_B3d.patch.json')), LANDING,
                             'link_56.ribbon runs into A6.stator')

    def test_R1_22_ribbon_across_the_opening_inside_the_plate(self):
        self.assertPasses(judge(fixture('fable_B3a.patch.json')))

    def test_R1_23_sharp_corner(self):
        r = judge(fixture('fable_B4.patch.json'))
        self.assertEqual(r.codes, ['R1 sharp corner'])
        self.assertAlmostEqual(self.reason(r, 'R1 sharp corner').numbers['turn_deg'], 90.0,
                               places=2)

    def test_R1_24_dump_claims_another_joint_stop_radius(self):
        self.assertFailsWith(judge(fixture('fable_C5.patch.json')), MODULE_DIMS,
                             'joint_stop.r_in')

    def test_R1_25_dump_claims_a_25_deg_joint_stop(self):
        self.assertFailsWith(judge(fixture('fable_C6.patch.json')), MODULE_DIMS,
                             'joint_stop.lo_deg')

    def test_R1_26_dump_claims_a_smaller_actuator_opening(self):
        self.assertFailsWith(judge(fixture('fable_E2.patch.json')), MODULE_DIMS,
                             'actuator_box.x')

    def test_R1_27_plate_1_mm_thick(self):
        # owner (2026-12-01): plate and pad thickness are rule 1's documented dimensions
        r = judge(fixture('fable_E4.patch.json'))
        self.assertFailsWith(r, PARTS, 'link_23', 'plate z is [-25.5, -24.5]')
        self.assertFailsWith(r, LANDING, 'link_23.ribbon runs into A3.actuator below the plate')

    def test_R1_28_plan_made_for_another_urdf(self):
        d = stored_dump('yam')
        d['urdf_sha256'] = '0' * 64
        arm = arm_of(d)
        self.assertIsNone(arm.model)
        r = check(arm)
        self.assertNotChecked(r, 'R1 URDF not verified', 'made for a URDF of sha256 000000')
        self.assertEqual(r.codes, ['R1 URDF not verified'])
        self.assertEqual(r.numbers['links_planned'], 0)

    def test_R1_29_rescued_panda_with_its_failure_records_removed(self):
        r = judge(fixture('fable_G2b.patch.json'))
        self.assertFailsWith(r, SEED)
        self.assertNotIn('R1 crash', r.codes)

    def test_R1_30_refusal_and_seed_crash_with_failures_emptied(self):
        d = plant_seed_rescue(stored_dump('yam'))
        link(d, 'link_34')['status'] = 'refused'
        d['failures'] = []
        r = judge(d)
        self.assertFailsWith(r, 'R1 link refused', 'link_34')
        self.assertFailsWith(r, 'R1 link missing', 'module 3 and module 4')
        self.assertIn(SEED, r.codes)

    def test_R1_31_complete_plan_stopped_by_the_budget_passes(self):
        d = yam_with_end_link()
        d['status'] = 'partial'
        d['solve'] = dict(d['solve'], combos_tried=4, combos_total=32, stopped_by_budget=True)
        r = judge(d)
        self.assertPasses(r)
        p = r.information['provenance']
        self.assertEqual(p['label'], 'native, stopped by budget')
        self.assertEqual(p['search']['combos_fully_solved'], 4)
        self.assertEqual(r.numbers['end_link'], END_LINK_VALID)

    def test_R1_32_end_link_refused(self):
        r = judge(yam_with_end_link('refused'))
        self.assertFailsWith(r, 'R1 end link refused', 'planted refusal')
        self.assertEqual(r.numbers['end_link'], END_LINK_INVALID)

    def test_R1_33_end_link_mount_1_mm_above_its_pad(self):
        d = yam_with_end_link()
        d['end_link']['mount']['z'] = [9.0, 20.0]
        r = judge(d)
        self.assertFailsWith(r, ONE_BODY, 'end_A6', 'mount')
        self.assertEqual(r.numbers['end_link'], END_LINK_INVALID)

    def test_R1_34_rescued_plan_otherwise_valid(self):
        r = judge(plant_seed_rescue(yam_with_end_link()))
        self.assertEqual(r.codes, [SEED])
        self.assertEqual(r.information['provenance']['label'], 'rescued, finished')


class Findings(RuleOneTest):
    """CHECKLIST R1-35 to R1-43: what the audits found the scorer must hold to."""

    def test_R1_35_claims_are_not_read(self):
        # the failure list may claim refusals, a budget stop and a crash: a whole plan passes
        d = stored_dump('yam')
        d['failures'] = [{'kind': 'refusal', 'where': L['name'], 'message': 'claimed'}
                         for L in d['links']] + [{'kind': 'budget', 'message': 'claimed'},
                                                 {'kind': 'crash', 'message': 'claimed'}]
        self.assertPasses(judge(d))
        # labels a and b are not read: a link labelled for another pair stays where it is
        d = stored_dump('yam')
        link(d, 'link_23').update(a='A5', b='A6', name='link_56b')
        r = judge(d)
        self.assertPasses(r)
        self.assertEqual(r.information['links'][1]['modules'], [1, 2])

    def test_R1_36_exactly_one_link_per_pair(self):
        d = stored_dump('yam')
        d['links'] += copy.deepcopy(d['links'])
        r = judge(d)
        self.assertEqual(r.codes, ['R1 extra link'] * 5)
        self.assertEqual(r.numbers['links_planned'], 0)

    def test_R1_37_refused_link_fails_whatever_the_status(self):
        r = check(stored_arm('so101', 'gen-v2'))
        self.assertFailsWith(r, 'R1 link refused', 'link_A45')
        self.assertFailsWith(r, 'R1 link missing', 'module 4 and module 5')
        d = stored_dump('so101', 'gen-v2')
        d['status'] = 'complete'
        d['solve'] = dict(d['solve'], stopped_by_budget=False,
                          combos_tried=d['solve'].get('combos_total'))
        d['failures'] = []
        self.assertFailsWith(judge(d), 'R1 link refused', 'link_A45')

    def test_R1_38_end_link_refused_under_a_full_planner_coverage(self):
        d = stored_dump('yam', 'gen-v2')
        d['end_link'].update(status='refused', reason='planted refusal')
        d['planner_coverage'] = {'share': 1.0}
        self.assertFailsWith(judge(d), 'R1 end link refused')

    def test_R1_39_section_normal_jumps_60_deg_on_a_riser(self):
        d = stored_dump('franka_panda', 'gen-v2')
        riser = link(d, 'link_A23')['centre_line'][3]
        self.assertGreater(abs(tangent(riser)[2]), 0.99)
        turn_planned_section(riser, 60.0)
        self.assertFailsWith(judge(d), 'R1 section not the one swept', 'link_A23', 'straight 3',
                             'stands 60.00 deg from the planned one')

    def test_R1_40_reflected_plate_and_80_deg_roll_jump(self):
        d = stored_dump('yam')
        P = link(d, 'link_23')['plate']
        P['R'] = [[-row[0], row[1], row[2]] for row in P['R']]     # x column negated
        self.assertFailsWith(judge(d), INVALID, 'link_23 plate', 'determinant -1')
        # one straight of link_45 split in three, the planner's middle third turned 80 deg
        d = stored_dump('yam')
        cl = link(d, 'link_45')['centre_line']
        sg = cl[0]
        a, b = [list(add(tuple(sg['p0']), mul(sub(tuple(sg['p1']), tuple(sg['p0'])), f)))
                for f in (0.4, 0.6)]
        mid = dict(sg, p0=a, p1=b)
        turn_planned_section(mid, 80.0)
        cl[0:1] = [dict(sg, p1=a), mid, dict(sg, p0=b)]
        self.assertFailsWith(judge(d), 'R1 section not the one swept', 'link_45', 'straight 1',
                             'stands 80.00 deg from the planned one')

    def test_R1_41_provenance_is_information(self):
        d = stored_dump('yam')
        finished = judge(copy.deepcopy(d))
        d['solve'] = dict(d['solve'], stopped_by_budget=True)
        stopped = judge(d)
        self.assertEqual((finished.verdict, finished.codes), (stopped.verdict, stopped.codes))
        self.assertEqual(finished.information['provenance']['label'], 'native, finished')
        self.assertEqual(stopped.information['provenance']['label'],
                         'native, stopped by budget')

    def test_R1_42_seed_crash_counted_once(self):
        d = plant_seed_rescue(stored_dump('yam'))
        d['failures'] = [{'kind': 'crash', 'where': 'first module seed', 'message': 'planted'}]
        r = judge(d)
        self.assertEqual(r.codes, [SEED])
        self.assertFalse(r.information['provenance']['crashed'])

    def test_R1_43_gen_v3_planner_claims_decide_nothing(self):
        d = stored_dump('so101', 'gen-v2')
        d.update(planner_plan_status='complete', planner_refused=[],
                 planner_joints_without_stop=[])
        self.assertFailsWith(judge(d), 'R1 link refused')
        d = stored_dump('yam', 'gen-v2')
        d.update(planner_plan_status='refused', planner_refused=['link_A34', 'end_A6'],
                 planner_joints_without_stop=['A3'])
        self.assertPasses(judge(d))
        self.assertTrue(set(('planner_plan_status', 'planner_refused')) <= set(CLAIM_FIELDS))


class OwnerDecisions(RuleOneTest):
    """CHECKLIST R1-44 and R1-45 (the open points, settled on 2026-12-01)."""

    def test_R1_44_E8_fails_on_its_planted_corners_not_on_the_slab(self):
        # Fable E8 was built as straights joined at right angles with the planner's section
        # turned 90 deg, its ribbon through A4: real rule 1 faults; the slab's height over the
        # screws is not judged
        r = judge(fixture('fable_E8.patch.json'))
        self.assertFailsWith(r, 'R1 sharp corner', 'link_34', '90.00 deg')
        self.assertFailsWith(r, 'R1 section not the one swept', 'link_34', '90.00 deg')
        self.assertFailsWith(r, LANDING, 'link_34.ribbon runs into A4.stator')
        self.assertFalse([x for x in r.reasons if 'screw' in x.text])

    def test_R1_45_link_without_frame_a_fails(self):
        # owner: nothing is placed by a label
        d = stored_dump('yam')
        del link(d, 'link_23')['frame_a']
        r = judge(d)
        self.assertFailsWith(r, NOT_BETWEEN, 'link_23', 'no frame_a')
        self.assertFailsWith(r, 'R1 link missing', 'module 2 and module 3')
        self.assertEqual(r.information['links'][1]['placement'], 'no frame_a')


class ReviewFaults(RuleOneTest):
    """CHECKLIST R1-46 to R1-63: the faults of the Codex (EXO-645) and Fable (EXO-646, EXO-675,
    EXO-676) checks of this rule, one test per distinct fault, built as their reproductions
    (copies in tests/fixtures/audit_scripts/codex_exo645 and fable_exo646)."""

    def test_R1_46_plate_cut_away_by_the_actuator_opening(self):
        d = stored_dump('yam')
        P = link(d, 'link_23')['plate']
        P['outline_xy'] = SQUARE_1
        P['outline'] = [dict(type='line', p0=a, p1=b)
                        for a, b in zip(SQUARE_1, SQUARE_1[1:] + SQUARE_1[:1])]
        r = judge(d)
        self.assertFailsWith(r, ONE_BODY, 'link_23', 'no material left: plate')

    def test_R1_47_ribbon_that_touches_nothing(self):
        # Codex: 1,000 mm up; Fable: 500 mm along x; link_12's pad and plate touch directly
        for axis, mm_ in ((2, 1000.0), (0, 500.0)):
            d = stored_dump('yam')
            v = [0.0, 0.0, 0.0]
            v[axis] = mm_
            for sg in link(d, 'link_12')['centre_line']:
                move_straight(sg, tuple(v))
            r = judge(d)
            self.assertFailsWith(r, ONE_BODY, 'link_12', '2 bodies', 'ribbon')

    def test_R1_48_stop_block_detached(self):
        # Codex: 500 mm off; Fable: 1 mm below the rotor face, out of touch with its pad
        for z in ([500.0, 505.0], [-3.6, -1.0]):
            d = stored_dump('yam')
            link(d, 'link_34')['stop_block']['z'] = z
            self.assertFailsWith(judge(d), ONE_BODY, 'link_34', 'link_stop')

    def test_R1_49_straight_split_into_100_records_passes(self):
        d = stored_dump('yam')
        L = link(d, 'link_56')
        sg = L['centre_line'][0]
        at = lambda f: list(add(tuple(sg['p0']), mul(sub(tuple(sg['p1']), tuple(sg['p0'])), f)))
        L['centre_line'] = [dict(sg, p0=at(i / 100.0), p1=at((i + 1) / 100.0))
                            for i in range(100)]
        self.assertPasses(judge(d))

    def test_R1_50_end_link_mount_must_stand_on_its_pad(self):
        for z in ([-30.0, -20.0], [-50.0, -40.0]):                     # below its pad
            d = stored_dump('yam', 'gen-v2')
            d['end_link']['mount']['z'] = z
            self.assertFailsWith(judge(d), ONE_BODY, 'end_A6', 'mount')
        for half in (1.0, 4.0):                                       # over the 6.9 mm bore
            sq = [[-half, -half], [half, -half], [half, half], [-half, half]]
            d = stored_dump('yam', 'gen-v2')
            d['end_link']['mount'].update(outline_xy=sq, pieces_xy=[sq])
            self.assertFailsWith(judge(d), ONE_BODY, 'end_A6', 'mount')
        for f in (1.02, 1.05):                                        # wider than its pad
            d = stored_dump('yam', 'gen-v2')
            m = d['end_link']['mount']
            m['outline_xy'] = [[f * x, f * y] for x, y in m['outline_xy']]
            m['pieces_xy'] = [[[f * x, f * y] for x, y in pc] for pc in m['pieces_xy']]
            self.assertPasses(judge(d))

    def test_R1_51_corner_behind_a_zero_length_straight(self):
        d = fixture('fable_B4.patch.json')
        segs = link(d, 'link_45')['centre_line']
        segs.insert(1, dict(segs[0], p0=list(segs[0]['p1'])))
        self.assertFailsWith(judge(d), 'R1 sharp corner', 'link_45', '90.00 deg')

    def test_R1_52_arc_not_the_arc_through_its_three_points(self):
        # Codex: link_45's arc end moved out of the plane of its entry (a 17 deg kink)
        d = stored_dump('yam')
        incoming, arc, outgoing = link(d, 'link_45')['centre_line']
        new_end = [59.49731739853682, 11.054132530802264, 204.50075723081406]
        delta = sub(tuple(new_end), tuple(arc['p1']))
        arc['p1'] = new_end
        move_straight(outgoing, delta)
        r = judge(d)
        self.assertFailsWith(r, 'R1 centre line broken', 'link_45', 'arc 1', 'end_off_mm')
        self.assertIn('R1 sharp corner', r.codes)
        # its middle point on its end: three points fix no arc
        d = stored_dump('yam')
        arc = link(d, 'link_45')['centre_line'][1]
        arc['pm'] = list(arc['p1'])
        self.assertFailsWith(judge(d), 'R1 centre line broken', 'arc 1',
                             'three points fix no arc')

    def test_R1_53_refused_record_beside_a_complete_chain(self):
        d = stored_dump('yam')
        d['links'].append(dict(name='link_12', a='A1', b='A2', status='refused', reason='bad'))
        r = judge(d)
        self.assertEqual(r.codes, ['R1 link refused'])
        self.assertEqual(r.numbers['links_planned'], 5)

    def test_R1_54_plan_without_its_urdf_hash_is_not_checked(self):
        # Codex: the YAM plan judged against PiPER's URDF (the same six joint names)
        d = stored_dump('yam')
        d['arm'] = 'piper'
        del d['urdf_sha256']
        self.assertNotChecked(judge(d), 'R1 URDF not verified', 'no urdf_sha256')

    def test_R1_55_missing_run_records_are_not_checked(self):
        d = stored_dump('unitree_z1')
        self.assertFailsWith(judge(copy.deepcopy(d)), SEED)
        del d['seed']                       # the seed's failure record stays: explanation only
        r = judge(d)
        self.assertNotChecked(r, 'R1 run record missing', 'seed')
        self.assertNotIn('native', r.information['provenance']['label'])
        d = stored_dump('yam')
        d['solve'] = d['seed'] = d['failures'] = None
        self.assertNotChecked(judge(d), 'R1 run record missing', 'seed or solve')

    def test_R1_68_an_emptied_seed_record_says_nothing(self):
        # Codex EXO-877 item 5 (mat_seed.py): gen-v0 Unitree Z1, rescued by the adapter's seed;
        # its seed record replaced by {} turned the FAIL into a PASS
        for seed in ({}, {'crash_without_seed': False}, {'events': []}):
            d = stored_dump('unitree_z1')
            d['seed'] = seed
            r = judge(d)
            self.assertNotChecked(r, 'R1 run record missing', 'seed')
            self.assertEqual(r.information['provenance']['rescued'], None, seed)
        d = stored_dump('yam')                                   # a native plan says so
        self.assertEqual(sorted(d['seed']), ['crash_without_seed', 'events'])
        self.assertPasses(judge(d))

    def test_R1_56_the_budget_is_not_judged_a_killed_run_is(self):
        # 61 s of CPU against a budget of 60: the clock is information
        d = stored_dump('yam')
        d.update(status='partial', time_s=61, cpu_s=61)
        d['solve'].update(combos_tried=1, budget_s=60, budget_clock='process CPU time',
                          stopped_by_budget=True)
        r = judge(d)
        self.assertPasses(r)
        search = r.information['provenance']['search']
        self.assertEqual((search['budget_s'], search['budget_clock'], search['cpu_s'],
                          search['cpu_over_budget_s']), (60, 'process CPU time', 61, 1))
        # the run killed at its hard limit: not the generator's returned plan (owner)
        r = judge(stored_dump('yam', 'gen-v2'), timeout_s=4050.0)
        self.assertFailsWith(r, 'R1 plan not returned', 'killed at 4050 s')

    def test_R1_57_interim_candidate_of_a_run_that_died(self):
        d = stored_dump('yam')
        d['status'] = 'partial'
        d['solve'].pop('stopped_by_budget')
        d['solve']['combos_tried'] = 1
        r = judge(d)
        self.assertFailsWith(r, 'R1 plan not returned', 'written while the search ran')
        self.assertTrue(r.information['provenance']['interim'])

    def test_R1_58_a_shared_display_label_changes_nothing(self):
        d = stored_dump('yam')
        d['modules'][2]['label'] = d['modules'][1]['label']
        self.assertPasses(judge(d))

    def test_R1_59_frame_that_is_no_rotation(self):
        d = stored_dump('yam')
        F = d['links'][0]['frame_a']
        F['R'] = [[2 * x for x in row] for row in F['R']]
        r = judge(d)
        self.assertFailsWith(r, INVALID, 'link_12 frame_a', 'not orthonormal')
        self.assertFailsWith(r, 'R1 link missing', 'module 1 and module 2')
        self.assertNotIn(NOT_BETWEEN, r.codes)        # named once, by step 5
        d = stored_dump('yam')
        P = link(d, 'link_23')['plate']
        P['R'] = [[1.01 * x for x in row] for row in P['R']]           # plate scaled by 1 %
        self.assertFailsWith(judge(d), INVALID, 'link_23 plate', 'not orthonormal')

    def test_R1_60_dimension_that_is_not_a_number(self):
        d = stored_dump('yam')
        d['module']['stator_r'] = 'NaN'
        self.assertFailsWith(judge(d), MODULE_DIMS, 'stator_r', 'not a finite number')

    def test_R1_61_link_held_by_a_sliver(self):
        r = judge(sliver(51.3))
        self.assertFailsWith(r, ONE_BODY, 'link_56', 'thinnest join shares 0.')
        self.assertEqual(self.reason(r, ONE_BODY).numbers['overlap_mm'], CONNECT_OVERLAP_MM)
        width = self.reason(r, ONE_BODY).numbers['join_width_mm']      # common.material
        self.assertTrue(0.6 < width < 0.8, width)                      # Fable: 0.69 mm

    def test_R1_62_plate_1_mm_thick_on_a_link_without_ribbon(self):
        d = stored_dump('yam')
        P = link(d, 'link_12')['plate']
        P['z'] = [P['z'][1] - 1.0, P['z'][1]]
        self.assertFailsWith(judge(d), PARTS, 'link_12', 'plate z')

    def test_R1_63_malformed_records_are_named_never_raised(self):
        d = stored_dump('yam')
        d['status'] = 'crash'
        d['failures'] = [{'kind': 'crash'}]                       # a crash record, no message
        self.assertFailsWith(judge(d), 'R1 crash', 'status crash')
        d = stored_dump('yam')
        d['links'][1]['plate'] = None
        r = judge(d)
        self.assertFailsWith(r, INVALID, 'link_23 plate')
        self.assertFailsWith(r, 'R1 link missing', 'module 2 and module 3')


class SharedRequests(RuleOneTest):
    """What rule 1 asked of checker.common (EXO-761, EXO-762), now read from there."""

    def test_R1_64_a_planner_process_that_died(self):
        # the run record's exit status (LoadedArm.returncode): a dump that looks final, from a
        # process that did not exit 0, is not the generator's returned plan
        r = judge(stored_dump('yam'), returncode=-9)
        self.assertFailsWith(r, 'R1 plan not returned', 'exit status -9')
        # EXO-893 K105: a positive exit status is a death too (only negative ones were tested)
        self.assertFailsWith(judge(stored_dump('yam'), returncode=1), 'R1 plan not returned',
                             'exit status 1')
        self.assertEqual(r.information['provenance']['returncode'], -9)
        self.assertPasses(judge(stored_dump('yam'), returncode=0))
        self.assertPasses(judge(stored_dump('yam')))                   # no run record

    def test_R1_65_a_module_joint_stop_that_is_no_block(self):
        # EXO-736: a module's own joint stop record checked by common (declared 30 deg, drawn
        # 20): a plan record problem by its fields, never matched by its sentence
        d = stored_dump('yam', 'gen-v2')
        d['modules'][2]['joint_stop'] = {'centre_deg': 168.00225, 'arc_deg': 30.0,
                                         'lo_deg': 158.00225, 'hi_deg': 178.00225,
                                         'r_in': 21.05, 'r_out': 27.0, 'z': [-4.0, -0.4]}
        documented_joint_stops(d)                   # the others carry theirs (EXO-845 W2)
        self.assertFailsWith(judge(d), INVALID, 'module 3 (A3) joint_stop', 'two blocks')
        d['modules'][2]['joint_stop']['arc_deg'] = 20.0
        self.assertPasses(judge(d))

    def test_R1_66_a_joint_stop_off_the_stator_material_or_a_turn_round(self):
        # Codex EXO-877 items 3 and 6: the round 4 iiwa's A2 joint stop inside the bearing
        # seat (r 19.5 to 21.04) stands on nothing; its centre written 360 deg round is the same
        # block (it was `R1 plan record invalid`)
        d = stored_dump('kuka_iiwa14', 'round-4')
        self.assertPasses(judge(d))
        d['modules'][1]['joint_stop'].update(r_in=19.5, r_out=21.04)
        self.assertFailsWith(judge(d), INVALID, 'module 2 (A2) joint_stop', 'bearing seat')
        d = stored_dump('kuka_iiwa14', 'round-4')
        d['modules'][1]['joint_stop']['centre_deg'] -= 360.0
        self.assertPasses(judge(d))

    def test_R1_67_the_mount_face_after_the_holes_and_split_faces(self):
        # Codex EXO-877 item 9 (mat_body.py): gen-v2 YAM's end mount as one 1.9 mm square over
        # the empty r 3.1 rotor counterbore at r 11 passed; a 1.2 mm square on the pad split in
        # two 0.72 mm2 rectangles failed (one solid in both builds)
        from checker.common.tests.test_one_body import square_at

        def judged(*square):
            d = stored_dump('yam', 'gen-v2')
            outline, pieces = square_at(*square)
            d['end_link']['mount'].update(outline_xy=outline, pieces_xy=pieces)
            return judge(d)
        self.assertFailsWith(judged(11.0, 0.0, 1.9), ONE_BODY, 'end_A6')
        for square in ((18.0, 0.0, 1.2), (18.0, 7.5, 1.2), (18.0, 7.5, 1.2, True)):
            self.assertPasses(judged(*square))

    def test_R1_69_a_link_against_the_module_it_turns_on(self):
        # EXO-845 (probe joint_stop_tower): the round 4 iiwa's A2 stator block risen to z +12,
        # through link_A23's pad: rules 1, 2, 3, 5 passed, only rule 4 saw it at home
        d = stored_dump('kuka_iiwa14', 'round-4')
        d['modules'][1]['joint_stop']['z'] = [-4.0, 12.0]
        self.assertFailsWith(judge(d), LANDING, 'link_A23', 'A2.joint_stop',
                             'the module it turns on')
        d['modules'][1]['joint_stop']['z'] = [-4.0, -0.4]
        self.assertPasses(judge(d))

    def test_owned_elsewhere_by_fields(self):
        d = stored_dump('yam')
        del d['links'][0]['frame_a']                    # step 9's, not step 5's
        del d['modules'][1]['label']                    # never read
        del d['links'][1]['section']['width']           # step 5's
        r = judge(d)
        texts = [x.text for x in r.reasons if x.code == INVALID]
        self.assertIn('dump: link link_23 section: no width', texts)
        self.assertFalse([t for t in texts if 'no frame_a' in t or 'no label' in t], texts)


class ToleranceEdges(RuleOneTest):
    """Every tolerance held from both sides: a case just inside passes, just outside fails. The
    edges are the agreed values written out, never derived from the constants, so a changed
    constant fails here."""

    def test_the_agreed_values(self):
        self.assertEqual((CONNECT_TOL_MM, TANGENT_TOL_DEG, SECTION_TOL_DEG, CONNECT_OVERLAP_MM,
                          PLATE_SEAT_TOL_MM, DIMENSION_TOL_MM), (1e-3, 0.5, 0.1, 1.0, 0.1, 1e-3))

    def test_connect_tol_gap_between_segments(self):
        for gap, fails in ((0.0009, False), (0.0011, True)):
            d = stored_dump('yam')
            a, b = split_first_straight(link(d, 'link_23'))
            b['p0'] = list(add(tuple(b['p0']), mul(width_direction(a), gap)))
            self.assertEqual('R1 centre line broken' in judge(d).codes, fails, gap)

    def test_connect_tol_arc_end(self):
        # the arc's centre moves about twice as far as its end: 0.5 um keeps every defect
        # under 1e-3 mm (0.92 um), 0.6 um does not (1.11 um)
        for dl, fails in ((0.0005, False), (0.0006, True)):
            d = stored_dump('yam')
            move_arc_end(link(d, 'link_45'), 1, dl)
            self.assertEqual('R1 centre line broken' in judge(d).codes, fails, dl)

    def test_a_bend_whose_three_points_coincide_is_a_point(self):
        # stored gen-v0 bends of 0.0001 to 0.0003 mm (mycobot_280 link_45, sawyer link_67):
        # their points fix no arc but lie within CONNECT_TOL_MM; scorer-3 passed them
        for key in ('mycobot_280', 'sawyer'):
            self.assertEqual(check(stored_arm(key)).codes, [SEED], key)

    def test_tangent_tol(self):
        for deg, fails in ((0.45, False), (0.55, True)):
            d = stored_dump('yam')
            a, b = split_first_straight(link(d, 'link_23'))
            v = sub(tuple(b['p1']), tuple(b['p0']))
            b['p1'] = list(add(tuple(b['p0']), mv(rod(unit(tuple(a['n0'])), math.radians(deg)),
                                                 v)))
            self.assertEqual(judge(d).codes, ['R1 sharp corner'] if fails else [], deg)

    def test_section_tol(self):
        for deg, fails in ((0.09, False), (0.11, True)):
            d = stored_dump('yam')
            turn_planned_section(link(d, 'link_23')['centre_line'][0], deg, keys=('n1',))
            self.assertEqual(judge(d).codes, ['R1 section not the one swept'] if fails else [])

    def test_section_tol_at_a_segment_start(self):
        # the planner's section turned at the start of the arc only
        d = stored_dump('yam')
        arc = link(d, 'link_45')['centre_line'][1]
        t0 = unit(sub(tuple(arc['pm']), tuple(arc['p0'])))
        arc['n0'] = list(mv(rod(t0, math.radians(5.0)), tuple(arc['n0'])))
        self.assertFailsWith(judge(d), 'R1 section not the one swept', 'arc 1', 'start')

    def test_section_tol_at_a_segment_end(self):
        # the planner's section turned at the end of the arc only
        d = stored_dump('yam')
        arc = link(d, 'link_45')['centre_line'][1]
        t1 = unit(sub(tuple(arc['p1']), tuple(arc['pm'])))
        arc['n1'] = list(mv(rod(t1, math.radians(5.0)), tuple(arc['n1'])))
        self.assertFailsWith(judge(d), 'R1 section not the one swept', 'arc 1', 'end')

    def test_a_normal_turned_over_is_the_same_section(self):
        # link_45's arc and last straight with the planner's normals negated, its first
        # straight (where the swept section starts) as it was
        d = stored_dump('yam')
        for sg in link(d, 'link_45')['centre_line'][1:]:
            sg['n0'] = [-v for v in sg['n0']]
            sg['n1'] = [-v for v in sg['n1']]
        self.assertPasses(judge(d))

    def test_connect_overlap(self):
        # the ribbon's join with its pad thins as it slides across: 50.9 mm keeps about
        # 1.08 mm of shared material, 51.0 mm 0.98 mm (scratch measurement, EXO-636)
        self.assertPasses(judge(sliver(50.9)))
        self.assertFailsWith(judge(sliver(51.0)), ONE_BODY, 'link_56')

    def test_plate_seat_tol(self):
        # a plate turned about its x axis: 0.2679 deg lifts an insert 0.0897 mm, 0.3274 deg
        # 0.1096 mm (the tilted slab also grazes its stator: only the seat code is asserted)
        for deg, fails in ((0.2679, False), (0.3274, True)):
            d = stored_dump('yam')
            tilt_plate(link(d, 'link_23')['plate'], deg)
            r = judge(d)
            self.assertEqual('R1 plate not seated' in r.codes, fails, deg)
            if fails:
                off = self.reason(r, 'R1 plate not seated').numbers['offset_mm']
                self.assertTrue(0.1 < off < 0.11, off)

    def test_dimension_tol(self):
        for top, fails in ((8.0005, False), (8.0015, True)):
            d = stored_dump('yam')
            link(d, 'link_23')['pad']['z'] = [0.0, top]
            self.assertEqual(PARTS in judge(d).codes, fails, top)

    def test_pad_below_the_rotor_face(self):
        d = stored_dump('yam')
        link(d, 'link_23')['pad']['z'] = [-0.5, 7.5]
        self.assertFailsWith(judge(d), PARTS, 'link_23', 'pad z')


class RunRecordsOneAtATime(RuleOneTest):
    """Each run record field decides on its own (status, seed, solve); the failure list never."""

    def test_either_seed_field_is_a_rescue(self):
        for events, crash in ((True, False), (False, True)):
            r = judge(plant_seed_rescue(stored_dump('yam'), events=events, crash=crash))
            self.assertEqual(r.codes, [SEED], (events, crash))

    def test_status_crash_alone_is_a_crash(self):
        d = stored_dump('yam')
        d['status'] = 'crash'
        d['failures'] = []
        self.assertEqual(sorted(judge(d).codes), ['R1 crash', 'R1 no plan'])

    def test_a_crashed_sign_combination_alone_is_a_crash(self):
        d = stored_dump('yam')
        d['solve'] = dict(d['solve'], crashes=[{'k': 1, 'error': 'E: y'}])
        d['failures'] = []
        self.assertFailsWith(judge(d), 'R1 crash', 'sign combination 1: E: y')

    def test_the_search_state_from_each_record(self):
        cases = ((dict(combos_tried=1, combos_total=2), 'complete', 'stopped by budget'),
                 (dict(), 'partial', 'stopped by budget'),
                 (dict(stopped_by_budget=True), 'complete', 'stopped by budget'),
                 (dict(combos_tried=None, combos_total=None), 'complete', 'unknown'),
                 (dict(), 'complete', 'finished'))
        for change, status, state in cases:
            d = stored_dump('yam')
            d['status'] = status
            d['solve'] = dict(d['solve'], **change)
            p = judge(d).information['provenance']
            self.assertEqual(p['search']['state'], state, (change, status))
            self.assertEqual(p['label'], 'native, %s' % state)

    def test_no_plan_three_ways(self):
        for change in (dict(modules=[]), dict(links=None), dict(status='no_plan')):
            d = stored_dump('yam')
            d.update(change)
            r = judge(d)
            self.assertIn('R1 no plan', r.codes, change)
            self.assertEqual(r.information['provenance']['label'], 'no plan')

    def test_still_running_is_no_plan(self):
        d = stored_dump('yam')
        d['status'] = 'running'
        self.assertEqual(judge(d).codes, ['R1 no plan'])

    def test_no_module_record(self):
        d = stored_dump('yam')
        d['module'] = None
        self.assertFailsWith(judge(d), MODULE_DIMS, 'no module record')


class Placement(RuleOneTest):

    def test_plates_swapped_between_two_links(self):
        d = stored_dump('yam')
        a, b = link(d, 'link_23'), link(d, 'link_45')
        a['plate'], b['plate'] = b['plate'], a['plate']
        r = judge(d)
        self.assertFailsWith(r, NOT_BETWEEN, 'link_23', 'module 2 to module 5')
        self.assertFailsWith(r, NOT_BETWEEN, 'link_45', 'module 4 to module 3')

    def test_link_onto_a_module_beyond_the_arm_joints(self):
        d = stored_dump('yam')
        m6 = module(d, 'A6')
        m7 = dict(copy.deepcopy(m6), label='A7')
        m7['t'] = list(add(tuple(m6['t']), mul(col(frame_of(m6)[0], 1), 200.0)))
        d['modules'].append(m7)
        g = dict(copy.deepcopy(link(d, 'link_56')), name='link_67')
        g['frame_a'] = {'R': m6['R'], 't': m6['t']}
        g['plate'].update(origin=m7['t'], R=m7['R'])
        d['links'].append(g)
        r = judge(d)
        self.assertFailsWith(r, 'R1 modules do not match the arm joints', '7 modules for 6')
        self.assertFailsWith(r, NOT_BETWEEN, 'link_67', 'not two consecutive arm joints')

    def test_a_module_short(self):
        d = stored_dump('yam')
        del d['modules'][-1]
        r = judge(d)
        self.assertFailsWith(r, 'R1 modules do not match the arm joints', '5 modules for 6')
        self.assertFailsWith(r, NOT_BETWEEN, 'link_56', 'plate sits under no module stator')

    def test_link_into_the_joint_stop_of_its_landing_module(self):
        # a thin straight inside A6's joint stop sector (r 21 to 27, z -4 to -0.4) and clear
        # of its stator: only the joint stop is hit
        d = stored_dump('yam')
        L = link(d, 'link_56')
        F = frame_of(module(d, 'A6'))
        ang = math.radians(168.0)
        at = lambda r, z: list(add(F[1], mv(F[0], (r * math.cos(ang), r * math.sin(ang), z))))
        L['section'] = {'width': 2.0, 'thickness': 1.0}
        n = list(mv(F[0], (0.0, 0.0, 1.0)))
        L['centre_line'] = [{'type': 'line', 'p0': at(22.0, -2.2), 'p1': at(26.0, -2.2),
                             'n0': n, 'n1': n}]
        hits = self.reason(judge(d), LANDING).numbers['hits']
        self.assertEqual(hits, ['link_56.ribbon x A6.joint_stop'])


class EndLink(RuleOneTest):

    def test_end_link_on_another_rotor(self):
        d = stored_dump('yam', 'gen-v2')
        m5 = module(d, 'A5')
        d['end_link']['frame_a'] = {'R': m5['R'], 't': m5['t']}
        r = judge(d)
        self.assertFailsWith(r, NOT_BETWEEN, 'end link', 'module 5, not the last arm joint 6')

    def test_end_link_on_a_module_beyond_the_arm_joints(self):
        d = stored_dump('yam', 'gen-v2')
        m6 = d['modules'][-1]
        m7 = dict(copy.deepcopy(m6), label='A7')
        m7['t'] = list(add(tuple(m6['t']), mul(col(frame_of(m6)[0], 1), 200.0)))
        d['modules'].append(m7)
        d['end_link']['frame_a'] = {'R': m7['R'], 't': m7['t']}
        self.assertFailsWith(judge(d), NOT_BETWEEN, 'end link', 'module 7')

    def test_end_link_pad_off_the_rotor_face(self):
        d = stored_dump('yam', 'gen-v2')
        E = d['end_link']
        E['pad']['z'] = [1.0, 9.0]
        E['mount']['z'] = [9.0, E['mount']['z'][1] + 1.0]
        self.assertFailsWith(judge(d), PARTS, 'end_A6', 'pad z')

    def test_end_link_without_mount_pieces(self):
        d = stored_dump('yam', 'gen-v2')
        d['end_link']['mount']['pieces_xy'] = []
        self.assertFailsWith(judge(d), ONE_BODY, 'end_A6', 'no material left: mount')

    def test_end_link_through_its_own_module(self):
        d = stored_dump('yam', 'gen-v2')
        d['end_link']['mount']['z'] = [-30.0, 20.0]       # down through A6's stator
        r = judge(d)
        self.assertFailsWith(r, LANDING, 'end_A6.mount runs into A6.stator')
        self.assertNotIn(ONE_BODY, r.codes)

    def test_no_model_end_link_not_measured(self):
        d = stored_dump('yam', 'gen-v2')
        d['urdf_sha256'] = '0' * 64
        self.assertEqual(judge(d).numbers['end_link'], END_LINK_NOT_MEASURED)


class Checklist(unittest.TestCase):

    def test_every_line_has_a_test(self):
        with open(os.path.join(RULE_DIR, 'CHECKLIST.md')) as fh:
            text = fh.read()
        ids = re.findall(r'\*\*(R1-\d\d)\*\*', text)
        tests = [n for _c, cls in inspect.getmembers(sys.modules[__name__], inspect.isclass)
                 for n in dir(cls) if n.startswith('test_R1_')]
        for i in ids:
            self.assertTrue([n for n in tests if n.startswith('test_%s_' % i.replace('-', '_'))],
                            'CHECKLIST %s has no test' % i)
        self.assertEqual(len(set(tests)), len(ids))


if __name__ == '__main__':
    unittest.main()
