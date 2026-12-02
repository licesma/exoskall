"""Dimensions, frames and placement (EXO-653 fix 2): each test is a reviewer's case.

Codex EXO-645 (rule 1) and EXO-648 (rule 2) passed a "NaN" stator radius, pad_t 999, a frame_a
scaled by two, a sheared module frame and axis_sign 1.5, and failed unchanged geometry whose
module shared another module's display label. Their scripts: fixtures/audit_scripts/.
"""
import copy
import unittest

from checker.common import model as M
from checker.common import validate as V
from checker.common.module import module_differences
from checker.common.testing import arm_of, stored_arm, stored_dump


class ModuleRecord(unittest.TestCase):

    def test_stored_records_match(self):
        for key, gen in (('yam', 'gen-v0'), ('yam', 'gen-v2'), ('franka_panda', 'gen-v2')):
            self.assertEqual(module_differences(stored_dump(key, gen)['module']), [])

    def test_nan_strings_and_absurd_pad_thickness_fail(self):
        for field, bad in (('stator_r', 'NaN'), ('stator_r', float('nan')), ('pad_t', 999),
                           ('stator_r', True), ('stator_r', 'abc')):
            rec = stored_dump('yam', 'gen-v2')['module']
            rec[field] = bad
            diffs = module_differences(rec)
            self.assertEqual(len(diffs), 1, (field, bad))
            self.assertTrue(diffs[0].startswith(field), diffs)

    def test_undocumented_fields_must_be_finite(self):
        rec = stored_dump('yam', 'gen-v2')['module']
        self.assertEqual(module_differences(rec), [])
        rec['planner_rules']['bend_r'] = float('inf')
        self.assertEqual(module_differences(rec),
                         ['planner_rules.bend_r: dump inf (not a finite number)'])

    def test_no_record_is_a_difference_not_an_exception(self):
        self.assertEqual(module_differences(None)[0], 'stator_r missing in the dump')
        self.assertEqual(module_differences('x')[0], 'stator_r missing in the dump')


class Frames(unittest.TestCase):

    def test_rotation_problems(self):
        I = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
        self.assertIsNone(V.rotation_problem(I))
        self.assertIn('not orthonormal', V.rotation_problem([[2 * v for v in r] for r in I]))
        self.assertIn('determinant', V.rotation_problem([[-1, 0, 0], [0, 1, 0], [0, 0, 1]]))
        self.assertIn('finite', V.rotation_problem([[1, 0, 0], [0, 'NaN', 0], [0, 0, 1]]))
        self.assertIn('finite', V.rotation_problem([[1, 0], [0, 1]]))
        self.assertIsNone(V.axis_sign_problem(-1))
        self.assertIsNotNone(V.axis_sign_problem(1.5))
        self.assertIsNotNone(V.axis_sign_problem('1'))

    def test_stored_plans_have_no_frame_problem(self):
        for key, gen in (('yam', 'gen-v0'), ('yam', 'gen-v2'), ('franka_panda', 'gen-v2'),
                         ('kinova_gen3', 'gen-v0')):
            self.assertEqual(stored_arm(key, gen).model.frame_problems, [])

    def test_frame_a_scaled_by_two_places_nothing(self):
        d = stored_dump('yam')
        F = d['links'][0]['frame_a']
        F['R'] = [[2 * x for x in row] for row in F['R']]       # EXO-645: det 8 passed
        m = arm_of(d).model
        self.assertEqual(m.link_module(d['links'][0])[0], None)
        self.assertEqual(m.placement_of(d['links'][0]), M.INVALID_FRAME)
        self.assertEqual([w for w, _p in m.frame_problems], ['link link_12 frame_a'])

    def test_sheared_last_module_and_end_frame(self):
        d = stored_dump('yam', 'gen-v2')                         # EXO-648: read 0 deg, passed
        R = d['modules'][-1]['R']
        for row in R:
            row[2] += .005 * row[0]
        d['end_link']['frame_a']['R'] = copy.deepcopy(R)
        m = arm_of(d).model
        self.assertIsNone(m.end_link)
        self.assertEqual(m.placement_of(d['end_link']), M.INVALID_FRAME)
        where = [w for w, _p in m.frame_problems]
        self.assertIn('module 6 (A6)', where)
        self.assertIn('end link end_A6 frame_a', where)

    def test_fractional_axis_sign_is_a_problem(self):
        d = stored_dump('yam', 'gen-v2')
        d['modules'][0]['axis_sign'] = 1.5
        self.assertEqual(arm_of(d).model.frame_problems,
                         [('module 1 (A1)', 'axis_sign 1.5 is not +1 or -1')])


class PlacementByIndex(unittest.TestCase):

    def test_duplicated_label_changes_no_part_and_no_collision(self):
        base = stored_arm('yam').model
        d = stored_dump('yam')
        d['modules'][2]['label'] = d['modules'][1]['label']     # EXO-645: failed unchanged
        m = arm_of(d).model
        self.assertEqual(m.mod_names[1:3], ['A2#2', 'A2#3'])
        self.assertEqual(len(m.exempt), len(base.exempt))
        for i in range(m.n):
            got = [(p.role, [q.t for q in p.prims]) for p in m.module_parts(i)]
            want = [(p.role, [q.t for q in p.prims]) for p in base.module_parts(i)]
            self.assertEqual(got, want)
        home = m.body_T([0.0] * m.n)
        for bi in range(m.n + 1):
            for bj in range(bi + 1, m.n + 1):
                self.assertEqual(len(m.pair_hits(bi, bj, home)),
                                 len(base.pair_hits(bi, bj, home)))
        for q in ([0, 0, 0, 0, -30.0, 0], [10, 20, -30, 40, 0, 0]):
            self.assertEqual(M.collides(m, q), M.collides(base, q))

    def test_missing_frame_a_places_nothing_whatever_the_label(self):
        # EXO-651: PiPER link_34 without frame_a passed as A3 and failed as A1
        for label, module in (('A3', 2), ('A1', 0)):
            d = stored_dump('piper')
            L = d['links'][2]
            del L['frame_a']
            L['a'] = label
            m = arm_of(d).model
            self.assertEqual(m.placement_of(L), M.NO_FRAME_A)
            self.assertEqual(m.link_module(L)[0], None)
            self.assertEqual(m.without_frame_a(), ['link_34'])
            self.assertEqual(m.label_module[id(L)], module)        # information only
            self.assertFalse(any(p.name.startswith('link_34') for p in m.parts))
        a = stored_arm('piper')
        self.assertEqual(a.model.placement_of(a.dump['links'][2]), M.PLACED_BY_FRAME)


class PlacementTolerances(unittest.TestCase):
    """EXO-845 (EXO-893 P02, P05): the placement tolerances held from the loose side."""

    def test_a_frame_a_turned_off_the_rotor_positions_sits_on_no_rotor(self):
        # P02: a frame_a 8 deg off one of the rotor's four positions sat on the rotor
        import math
        for deg in (8.0, 0.1):
            d = stored_dump('yam')
            R = d['links'][1]['frame_a']['R']
            a = math.radians(deg)
            Rz = [[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0],
                  [0.0, 0.0, 1.0]]
            d['links'][1]['frame_a']['R'] = [[sum(R[i][k] * Rz[k][j] for k in range(3))
                                             for j in range(3)] for i in range(3)]
            arm = arm_of(d, 'yam')
            self.assertEqual(arm.model.placement_of(arm.dump['links'][1]), M.UNPLACED, deg)

    def test_a_plate_tilted_past_its_axis_tolerance_lands_on_no_module(self):
        # P05: a plate normal 30 deg off its module axis still landed (tolerance 1 deg)
        import math
        for deg, lands in ((2.0, False), (0.5, True)):
            d = stored_dump('yam')
            P = d['links'][1]['plate']
            a = math.radians(deg)
            Rx = [[1.0, 0.0, 0.0], [0.0, math.cos(a), -math.sin(a)],
                  [0.0, math.sin(a), math.cos(a)]]
            P['R'] = [[sum(P['R'][i][k] * Rx[k][j] for k in range(3)) for j in range(3)]
                      for i in range(3)]
            arm = arm_of(d, 'yam')
            plate = arm.model.link_module(arm.dump['links'][1])[1]
            self.assertEqual(plate is not None, lands, deg)
        self.assertEqual(M.PLATE_AXIS_TOL_RAD, V.PLACED_ON_TOL_RAD)


class ExemptByIdentity(unittest.TestCase):

    def coincident(self, name):
        """EXO-651: an end link on A1's rotor where link_12 already sits (reproduce_rule5.py)."""
        d = stored_dump('piper')
        part = d['links'][0]
        end = dict((k, copy.deepcopy(part[k])) for k in ('a', 'status', 'frame_a', 'pad',
                                                          'stop_block'))
        square = [[-5, -5], [5, -5], [5, 5], [-5, 5]]
        end.update(name=name, mount={'outline_xy': square, 'pieces_xy': [square], 'z': [8, 12]})
        d['end_link'] = end
        return arm_of(d).model

    def test_a_record_named_like_another_shares_no_part_name(self):
        m = self.coincident('link_12')
        names = [p.name for p in m.parts]
        self.assertEqual(len(names), len(set(names)))
        self.assertIn('link_12#5.top', names)

    def test_exemptions_follow_the_parts_not_their_names(self):
        for name in ('end', 'link_12'):
            m = self.coincident(name)
            tops = [p for p in m.parts if p.role == 'top' and p.joint == 0]
            stator = m.module_parts(0, ('stator',))[0]
            self.assertEqual(len(tops), 2)
            for top in tops:
                self.assertTrue(m.is_exempt(top, stator))
            other = m.module_parts(1, ('stator',))[0]
            self.assertFalse(m.is_exempt(tops[0], other))

    def test_stored_exemptions_by_identity_equal_those_by_name(self):
        m = stored_arm('yam', 'gen-v2').model
        by_id = set()
        for pa in m.parts:
            for pb in m.parts:
                if pa is not pb and m.is_exempt(pa, pb):
                    by_id.add(frozenset((pa.name, pb.name)))
        self.assertEqual(by_id, m.exempt)


if __name__ == '__main__':
    unittest.main()
