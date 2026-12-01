"""Rule 1 tests: planted faults that must be caught and valid arms that must pass.

One test per CHECKLIST.md line, named after its id (test_R1_NN_...), each built on a stored dump
(checker.common.testing): a fixture patch from fixtures/ or the recipe the checklist gives. A
fault is asserted by its reason code and the words that name it; a valid arm by PASS.
`Checklist.test_every_line_has_a_test` keeps the two in step. Also here: valid stored plans, the
interface, what this rule fixes in scorer-3 (README "Parity with scorer-3") and the open points.
"""
import copy
import inspect
import math
import os
import re
import sys
import unittest

from checker.common.dump import CLAIM_FIELDS
from checker.common.results import FAIL, PASS, VERDICTS, RuleResult
from checker.common.testing import arm_of, load_fixture, patched_dump, stored_arm, stored_dump
from checker.common.transforms import add, col, frame_of, mul, mv, rod, sub, unit
from checker.rule1_builds import RULE, TITLE, check
from checker.rule1_builds.check import (END_LINK_INVALID, END_LINK_NONE, END_LINK_VALID,
                                        NUMBERS, TANGENT_TOL_DEG)

RULE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SEED = 'R1 crash: first-joint seed (first_hint, EXO-524)'
ONE_BODY = 'R1 link not one connected body'
NOT_BETWEEN = 'R1 link not between consecutive modules'
HUB = [[-7.5, -7.5], [7.5, -7.5], [7.5, 7.5], [-7.5, 7.5]]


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


def shorten_last_segment(L, mm):
    """Move the end of a link's last straight back by mm along it."""
    sg = L['centre_line'][-1]
    v = sub(tuple(sg['p1']), tuple(sg['p0']))
    sg['p1'] = list(sub(tuple(sg['p1']), mul(unit(v), mm)))


def turn_planned_section(sg, deg):
    """Turn the planner's section normals (n0, n1) of one segment about its tangent: the swept
    section, carried from the link's first normal, stays where it was."""
    t = unit(sub(tuple(sg['p1']), tuple(sg['p0'])))
    for k in ('n0', 'n1'):
        sg[k] = list(mv(rod(t, math.radians(deg)), tuple(sg[k])))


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


def plant_seed_rescue(d):
    """The adapter's first-module seed, as gen-v0 records it."""
    d['seed'] = {'crash_without_seed': 'planted', 'events': [{'joint': 'A1'}]}
    return d


class RuleOneTest(unittest.TestCase):

    def assertPasses(self, r):
        self.assertEqual(r.verdict, PASS, [x.text for x in r.reasons])

    def assertFailsWith(self, r, code, *words):
        """r FAILS with a reason of `code` whose text holds every one of `words`."""
        self.assertEqual(r.verdict, FAIL)
        texts = [x.text for x in r.reasons if x.code == code]
        self.assertTrue(texts, 'no %r among %r' % (code, r.codes))
        self.assertTrue(any(all(w in t for w in words) for t in texts), (words, texts))

    def reason(self, r, code, word=''):
        return [x for x in r.reasons if x.code == code and word in x.text][0]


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
        self.assertEqual([(x['name'], x['modules'], x['connected'])
                          for x in r.information['links']],
                         [('link_%d%d' % (k, k + 1), [k - 1, k], True) for k in range(1, 6)])
        self.assertEqual(check(stored_arm('yam', 'gen-v2')).numbers['end_link'], END_LINK_VALID)


class PlantedFaults(RuleOneTest):
    """CHECKLIST R1-01 to R1-34, in order."""

    def test_R1_01_link_ends_10_mm_short_of_its_plate(self):
        r = judge(fixture('fable_B1.patch.json'))
        self.assertFailsWith(r, ONE_BODY, 'link_56', 'no material joins')
        self.assertFalse(self.reason(r, ONE_BODY).numbers['ribbon_plate_join'])

    def test_R1_02_link_2_mm_short_still_overlaps(self):
        self.assertPasses(judge(fixture('fable_B1b.patch.json')))

    def test_R1_03_link_starts_off_its_pad(self):
        r = judge(fixture('fable_B2.patch.json'))
        self.assertFailsWith(r, ONE_BODY, 'link_23', 'no material joins')
        self.assertFalse(self.reason(r, ONE_BODY).numbers['pad_ribbon_join'])

    def test_R1_04_gap_in_the_centre_line(self):
        d = stored_dump('yam')
        del link(d, 'link_45')['centre_line'][1]
        self.assertFailsWith(judge(d), ONE_BODY, 'link_45', 'centre line breaks')

    def test_R1_05_link_cut_short_at_an_edge_entry(self):
        d = stored_dump('yam')
        shorten_last_segment(link(d, 'link_23'), 60.0)
        self.assertFailsWith(judge(d), ONE_BODY, 'link_23', 'no material joins')

    def test_R1_06_module_slid_along_its_axis(self):
        # the fixture slides modules[1] (A2): link_12's plate and link_23's pad leave it
        r = judge(fixture('fable_A5.patch.json'))
        self.assertFailsWith(r, NOT_BETWEEN, 'link_12', 'plate sits under no module stator')
        self.assertFailsWith(r, NOT_BETWEEN, 'link_23', 'pad sits on no module rotor')
        self.assertEqual(r.codes.count('R1 link missing'), 2)

    def test_R1_07_module_spun_about_its_axis(self):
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
        self.assertEqual(r.verdict, FAIL)
        self.assertTrue(set(r.codes) & {'R1 extra link', NOT_BETWEEN}, r.codes)
        self.assertFalse([c for c in r.codes if 'budget' in c])
        self.assertEqual(r.information['provenance']['label'], 'native, stopped by budget')

    def test_R1_13_last_straight_10_mm_short(self):
        r = judge(fixture('codex_short_ribbon.patch.json'))
        self.assertFailsWith(r, ONE_BODY, 'link_56', 'no material joins')

    def test_R1_14_centre_line_off_the_plate_material_on_it(self):
        self.assertPasses(judge(fixture('codex_connected_off_centre.patch.json')))

    def test_R1_15_twist_exported_flat(self):
        r = judge(fixture('codex_twist_exported_flat.patch.json'))
        self.assertFailsWith(r, ONE_BODY, 'link_23', 'turns 90.00 deg with no recorded roll')

    def test_R1_16_planned_section_rolled_swept_flat(self):
        r = judge(fixture('fable_F1.patch.json'))
        self.assertFailsWith(r, ONE_BODY, 'link_23', 'turns 30.00 deg with no recorded roll')

    def test_R1_17_section_rolled_30_deg(self):
        # planner and builder agree on the rolled section; the tilted ribbon cuts its module
        r = judge(fixture('fable_F2.patch.json'))
        self.assertFailsWith(r, ONE_BODY, 'link_23.ribbon runs into A3.stator')

    def test_R1_18_section_rolled_90_deg(self):
        r = judge(fixture('fable_F3.patch.json'))
        self.assertFailsWith(r, ONE_BODY, 'link_23.ribbon runs into A3.stator')

    def test_R1_19_link_through_its_own_landing_module(self):
        for f in ('fable_B3b_fp_run4.patch.json', 'fable_B3b_fp_run5.patch.json',
                  'fable_B3b_fp_run6.patch.json'):
            r = judge(fixture(f))
            self.assertFailsWith(r, ONE_BODY, 'link_56.ribbon runs into A6.stator')
            self.assertIn('link_56.ribbon x A6.stator',
                          self.reason(r, ONE_BODY).numbers['landing_module_hits'], f)

    def test_R1_20_link_on_the_actuator_opening(self):
        r = judge(fixture('fable_B3c.patch.json'))
        self.assertFailsWith(r, ONE_BODY, 'link_56.ribbon runs into A6.actuator below the plate')

    def test_R1_21_link_cuts_the_stator_rim(self):
        r = judge(fixture('fable_B3d.patch.json'))
        self.assertFailsWith(r, ONE_BODY, 'link_56.ribbon runs into A6.stator')

    def test_R1_22_ribbon_across_the_opening_inside_the_plate(self):
        self.assertPasses(judge(fixture('fable_B3a.patch.json')))

    def test_R1_23_sharp_corner(self):
        r = judge(fixture('fable_B4.patch.json'))
        self.assertFailsWith(r, ONE_BODY, 'link_45', 'sharp corner', '90.00 deg')
        self.assertGreater(self.reason(r, ONE_BODY).numbers['corner_turn_deg'], TANGENT_TOL_DEG)

    def test_R1_24_dump_claims_another_joint_stop_radius(self):
        r = judge(fixture('fable_C5.patch.json'))
        self.assertFailsWith(r, 'R1 module dimensions differ from the doc', 'joint_stop.r_in')

    def test_R1_25_dump_claims_a_25_deg_joint_stop(self):
        r = judge(fixture('fable_C6.patch.json'))
        self.assertFailsWith(r, 'R1 module dimensions differ from the doc', 'joint_stop.lo_deg')

    def test_R1_26_dump_claims_a_smaller_actuator_opening(self):
        r = judge(fixture('fable_E2.patch.json'))
        self.assertFailsWith(r, 'R1 module dimensions differ from the doc', 'actuator_box.x')

    def test_R1_27_plate_1_mm_thick(self):
        # scorer-3 fails it, but not for the reason the audit noted: the mating face stays on
        # the stator; with a 1 mm plate the ribbon crosses the actuator opening BELOW the plate,
        # where the builder's opening cut would sever it
        r = judge(fixture('fable_E4.patch.json'))
        self.assertFailsWith(r, ONE_BODY, 'link_23.ribbon runs into A3.actuator below the plate')
        self.assertNotIn('mating face', self.reason(r, ONE_BODY).text)

    def test_R1_28_plan_made_for_another_urdf(self):
        d = stored_dump('yam')
        d['urdf_sha256'] = '0' * 64
        arm = arm_of(d)
        self.assertIsNone(arm.model)
        r = check(arm)
        self.assertEqual(r.codes, ['R1 plan made for another URDF'])
        self.assertEqual(r.numbers['links_planned'], 0)

    def test_R1_29_rescued_panda_with_its_failure_records_removed(self):
        r = judge(fixture('fable_G2b.patch.json'))
        self.assertEqual(r.verdict, FAIL)
        self.assertIn(SEED, r.codes)
        self.assertNotIn('R1 crash', r.codes)

    def test_R1_30_refusal_and_seed_crash_with_failures_emptied(self):
        d = plant_seed_rescue(stored_dump('yam'))
        link(d, 'link_34')['status'] = 'refused'
        d['failures'] = []
        r = judge(d)
        self.assertFailsWith(r, 'R1 link refused', 'module 3 and module 4')
        self.assertIn(SEED, r.codes)

    def test_R1_31_complete_plan_stopped_by_the_budget_passes(self):
        d = yam_with_end_link()
        d['status'] = 'partial'
        d['solve'] = dict(d['solve'], combos_tried=4, combos_total=32, stopped_by_budget=True)
        r = judge(d)
        self.assertPasses(r)
        p = r.information['provenance']
        self.assertEqual(p['label'], 'native, stopped by budget')
        self.assertTrue(p['counts_in_headline'])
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
        self.assertFailsWith(r, ONE_BODY, 'end_A6', 'mount block does not stand on its pad')
        self.assertAlmostEqual(self.reason(r, ONE_BODY).numbers['mount_gap_mm'], 1.0)

    def test_R1_34_rescued_plan_otherwise_valid(self):
        r = judge(plant_seed_rescue(yam_with_end_link()))
        self.assertEqual(r.codes, [SEED])
        self.assertEqual(r.information['provenance']['label'], 'rescued, finished')
        self.assertFalse(r.information['provenance']['counts_in_headline'])


class Findings(RuleOneTest):
    """CHECKLIST R1-35 to R1-43: what the audits found the scorer must hold to."""

    def test_R1_35_claims_are_not_read(self):
        # the failure list may claim refusals and a budget stop: a plan that is whole passes
        d = stored_dump('yam')
        d['failures'] = [{'kind': 'refusal', 'where': L['name'], 'message': 'claimed'}
                         for L in d['links']] + [{'kind': 'budget', 'message': 'claimed'}]
        self.assertPasses(judge(d))
        # labels a and b are not read: a link labelled for another pair stays where it is
        d = stored_dump('yam')
        link(d, 'link_23').update(a='A5', b='A6', name='link_56b')
        r = judge(d)
        self.assertPasses(r)
        self.assertEqual(r.information['links'][1]['modules'], [1, 2])
        # the module record is compared, never used: R1-24 to R1-26

    def test_R1_36_exactly_one_link_per_pair(self):
        d = stored_dump('yam')
        d['links'] += copy.deepcopy(d['links'])
        r = judge(d)
        self.assertEqual(r.codes, ['R1 extra link'] * 5)
        self.assertEqual(r.numbers['links_planned'], 0)

    def test_R1_37_refused_link_fails_whatever_the_status(self):
        r = check(stored_arm('so101', 'gen-v2'))
        self.assertFailsWith(r, 'R1 link refused', 'module 4 and module 5')
        self.assertEqual(self.reason(r, 'R1 link refused').numbers['refused_links'],
                         ['link_A45'])
        d = stored_dump('so101', 'gen-v2')
        d['status'] = 'complete'
        d['solve'] = dict(d['solve'], stopped_by_budget=False,
                          combos_tried=d['solve'].get('combos_total'))
        d['failures'] = []
        self.assertFailsWith(judge(d), 'R1 link refused')

    def test_R1_38_end_link_refused_under_a_full_planner_coverage(self):
        d = stored_dump('yam', 'gen-v2')
        d['end_link'].update(status='refused', reason='planted refusal')
        d['planner_coverage'] = {'share': 1.0}
        self.assertFailsWith(judge(d), 'R1 end link refused')

    def test_R1_39_section_normal_jumps_60_deg_on_a_riser(self):
        d = stored_dump('franka_panda', 'gen-v2')
        riser = link(d, 'link_A23')['centre_line'][3]
        self.assertGreater(abs(unit(sub(tuple(riser['p1']), tuple(riser['p0'])))[2]), 0.99)
        turn_planned_section(riser, 60.0)
        r = judge(d)
        self.assertFailsWith(r, ONE_BODY, 'link_A23', 'straight 3',
                             'the swept section stands 60.00 deg from the planned one')

    def test_R1_40_reflected_plate_and_80_deg_roll_jump(self):
        d = stored_dump('yam')
        P = link(d, 'link_23')['plate']
        P['R'] = [[-row[0], row[1], row[2]] for row in P['R']]     # x column negated
        r = judge(d)
        self.assertFailsWith(r, ONE_BODY, 'link_23', 'plate frame is not a rotation')
        self.assertAlmostEqual(self.reason(r, ONE_BODY).numbers['plate_frame_det'], -1.0)
        # one straight of link_45 split in three, the planner's middle third turned 80 deg
        d = stored_dump('yam')
        cl = link(d, 'link_45')['centre_line']
        sg = cl[0]
        a, b = [list(add(tuple(sg['p0']), mul(sub(tuple(sg['p1']), tuple(sg['p0'])), f)))
                for f in (0.4, 0.6)]
        mid = dict(sg, p0=a, p1=b)
        turn_planned_section(mid, 80.0)
        cl[0:1] = [dict(sg, p1=a), mid, dict(sg, p0=b)]
        self.assertFailsWith(judge(d), ONE_BODY, 'link_45', 'straight 1',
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


class FixesOfScorer3(RuleOneTest):
    """Where rule 1 differs from scorer-3 on purpose (README "Parity with scorer-3"); no stored
    dump reaches these."""

    def test_link_onto_a_module_beyond_the_arm_joints(self):
        # scorer-3 raised KeyError (5, 6)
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

    def test_modules_without_a_link_list_is_no_plan(self):
        # scorer-3 passed it with 0 links planned
        d = stored_dump('yam')
        del d['links']
        r = judge(d)
        self.assertFailsWith(r, 'R1 no plan', 'no link list')
        self.assertEqual(r.numbers['links_planned'], 0)

    def test_end_link_pad_off_the_rotor_face(self):
        # scorer-3 checked the pad of links only
        d = stored_dump('yam', 'gen-v2')
        E = d['end_link']
        E['pad']['z'] = [1.0, 9.0]
        E['mount']['z'] = [9.0, E['mount']['z'][1] + 1.0]
        self.assertFailsWith(judge(d), ONE_BODY, 'end_A6', 'does not sit on the rotor face')

    def test_end_link_on_another_rotor(self):
        d = stored_dump('yam', 'gen-v2')
        m5 = module(d, 'A5')
        d['end_link']['frame_a'] = {'R': m5['R'], 't': m5['t']}
        r = judge(d)
        self.assertFailsWith(r, NOT_BETWEEN, 'end link')
        self.assertEqual(self.reason(r, NOT_BETWEEN).numbers['pad_module'], 5)


class SubChecksNoAuditIsolates(RuleOneTest):
    """Sub-checks that no CHECKLIST line triggers alone (a mutation run that disabled each
    sub-check in turn found the plate seat untested: E4, R1-27, fails elsewhere)."""

    def test_plate_1_mm_below_the_stator(self):
        d = stored_dump('yam')
        P = link(d, 'link_23')['plate']
        P['z'] = [P['z'][0] - 1.0, P['z'][1] - 1.0]
        r = judge(d)
        self.assertFailsWith(r, ONE_BODY, 'link_23', 'mating face stands 1.000 mm off')
        self.assertEqual(len(r.reasons), 1)

    def test_link_pad_lifted_off_the_rotor_face(self):
        d = stored_dump('yam')
        link(d, 'link_23')['pad']['z'] = [0.5, 8.5]
        self.assertFailsWith(judge(d), ONE_BODY, 'link_23',
                             'does not sit on the rotor face (z 0.500)')

    def test_arc_point_off_its_radius(self):
        d = stored_dump('yam')
        arc = link(d, 'link_45')['centre_line'][1]
        self.assertEqual(arc['type'], 'arc')
        c, r = tuple(arc['c']), float(arc['r'])
        arc['pm'] = list(add(c, mul(sub(tuple(arc['pm']), c), (r + 0.01) / r)))
        self.assertFailsWith(judge(d), ONE_BODY, 'link_45', 'arc 1: pm is 0.0100 mm off')

    def test_a_module_short(self):
        d = stored_dump('yam')
        del d['modules'][-1]
        r = judge(d)
        self.assertFailsWith(r, 'R1 modules do not match the arm joints', '5 modules for 6')
        self.assertFailsWith(r, NOT_BETWEEN, 'link_56', 'plate sits under no module stator')
        self.assertFailsWith(r, 'R1 link missing', 'module 5 and module 6')


class RunRecords(RuleOneTest):
    """No plan, crash and timeout, from the run records."""

    def test_crash_without_a_plan(self):
        d = stored_dump('yam')
        for k in ('modules', 'links'):
            del d[k]
        d['status'] = 'crash'
        d['failures'] = [{'kind': 'crash', 'where': 'sweepgen.plan_arm', 'message': 'E: x'}]
        r = judge(d)
        self.assertEqual(sorted(r.codes), ['R1 crash', 'R1 no plan'])
        self.assertFailsWith(r, 'R1 crash', 'E: x')

    def test_crashed_sign_combination_without_its_record(self):
        d = stored_dump('yam')
        d['solve'] = dict(d['solve'], crashes=[{'k': 1, 'error': 'E: y'}])
        d['failures'] = []
        self.assertFailsWith(judge(d), 'R1 crash', 'status complete')

    def test_still_running_is_no_plan(self):
        d = stored_dump('yam')
        d['status'] = 'running'
        self.assertEqual(judge(d).codes, ['R1 no plan'])

    def test_timeout(self):
        r = judge(stored_dump('yam'), timeout_s=4050.0)
        self.assertFailsWith(r, 'R1 timeout', '4050 s')


class Open(RuleOneTest):
    """CHECKLIST "Open": the rule's present answer, kept until the owner decides."""

    def test_R1_44_E8_fails_on_its_planted_corners_not_on_the_slab(self):
        # Fable E8 (a slab 2 mm above link_34's rotor screw heads) was built as straights
        # joined at right angles with the planner's section turned 90 deg: those are real rule
        # 1 faults; the slab's height over the screws is not judged by rule 1
        r = judge(fixture('fable_E8.patch.json'))
        self.assertFailsWith(r, ONE_BODY, 'link_34', 'sharp corner', '90.00 deg')
        self.assertFalse([x for x in r.reasons if 'screw' in x.text])

    def test_R1_45_link_without_frame_a_is_placed_by_its_label(self):
        d = stored_dump('yam')
        del link(d, 'link_23')['frame_a']
        r = judge(d)
        self.assertPasses(r)
        self.assertIn('link_23 placed by its label: no frame_a in the dump',
                      r.information['model_notes'])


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
