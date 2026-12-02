"""checker.common.dump, arm, results and testing: reading a plan, loading an arm, results."""
import json
import os
import tempfile
import unittest

from checker.common import dump as D
from checker.common import results as R
from checker.common.arm import REPO, load_arm
from checker.common.testing import (apply_patch, arm_of, stored_dump, stored_dump_path,
                                    urdf_with_limits)


class Dump(unittest.TestCase):

    def test_every_stored_dump_reads(self):
        for gen in ('gen-v0', 'gen-v2'):
            for key in ('yam', 'franka_panda'):
                d = stored_dump(key, gen)
                self.assertEqual(D.generator_version(d), gen)
                self.assertEqual(D.schema_records(d), [])
                self.assertTrue(D.has_geometry(d))
        self.assertIsNone(D.end_link(stored_dump('yam')))
        self.assertEqual(D.end_link(stored_dump('yam', 'gen-v2'))['status'], 'planned')
        self.assertEqual([L['name'] for L in D.refused_links(stored_dump('so101', 'gen-v2'))],
                         ['link_A45'])

    def test_missing_fields_are_named(self):
        d = stored_dump('yam')
        del d['links'][1]['plate']['outline_xy']
        del d['links'][2]['centre_line'][0]['n1']
        d['links'][0]['centre_line'][0]['roll_rad'] = [0.1]
        probs = [p.what for p in D.schema_records(d)]
        self.assertIn('link link_23 plate: no outline_xy', probs)
        self.assertIn('link link_34 segment 0: no n1', probs)
        self.assertIn('link link_12 segment 0: roll_rad is not [r0, r1]', probs)

    def test_units_other_than_mm_and_deg_are_refused(self):
        # Codex EXO-877 item 6 (mat_preflight.py): the dump's units were never read
        self.assertEqual(D.UNITS, stored_dump('yam')['units'])
        folder = tempfile.mkdtemp(prefix='checker_dump_')
        for units in ('in and deg unless a key says _rad, _m or _s', None, 'mm and rad'):
            d = stored_dump('yam')
            if units is None:
                del d['units']
            else:
                d['units'] = units
            self.assertIsNotNone(D.units_problem(d), units)
            with self.assertRaises(D.DumpError):
                arm_of(d, 'yam')
            p = os.path.join(folder, 'yam.plan.json')
            with open(p, 'w') as fh:
                json.dump(d, fh)
            with self.assertRaises(D.DumpError):
                D.load_dump(p)
        import contextlib
        import io
        from checker import run
        out = io.StringIO()
        with contextlib.redirect_stdout(out):               # not loaded: exit status 1
            self.assertEqual(run.main(['--dumps', folder, '--rules', '1']), 1)
        self.assertIn('| yam | - | - | NOT LOADED |', out.getvalue())

    def test_not_a_dump(self):
        p = os.path.join(tempfile.mkdtemp(prefix='checker_dump_'), 'x.json')
        with open(p, 'w') as fh:
            json.dump({'format': 'exo-scorecard/1'}, fh)
        with self.assertRaises(D.DumpError):
            D.load_dump(p)


class Arm(unittest.TestCase):

    def test_load_from_files(self):
        arm = load_arm(stored_dump_path('yam'))
        self.assertEqual(arm.key, 'yam')
        self.assertTrue(arm.has_plan)
        self.assertIsNone(arm.urdf_mismatch)
        self.assertIsNone(arm.timeout_s)
        arm = load_arm(stored_dump_path('so101', 'gen-v2'))          # gzipped fixture
        self.assertEqual(arm.dump['end_link']['name'], 'end_A5')

    def test_another_urdf_is_no_plan(self):
        d = stored_dump('yam')
        d['urdf_sha256'] = '0' * 64                                # Fable EXO-588
        arm = arm_of(d, 'yam')
        self.assertIsNone(arm.model)
        self.assertTrue(arm.urdf_mismatch.endswith('judged as no plan'))
        self.assertIsNone(arm.stops())

    def test_other_arm_joints_are_refused(self):
        d = stored_dump('yam')
        d['arm_joints'] = list(reversed(d['arm_joints']))
        with self.assertRaises(ValueError):
            arm_of(d, 'yam')

    def test_edited_urdf(self):
        d = stored_dump('yam')
        d.pop('urdf_sha256')
        p = urdf_with_limits({'joint4': (-1.0, 1.0)}, os.path.join(REPO, 'yam', 'yam.urdf'))
        arm = arm_of(d, 'yam', urdf_path=p)
        self.assertEqual(arm.urdf.joints['joint4']['lower'], -1.0)
        self.assertTrue(arm.has_plan)


class Results(unittest.TestCase):

    def test_a_fail_needs_a_named_reason(self):
        with self.assertRaises(ValueError):
            R.RuleResult(1, 'Builds', R.FAIL)
        with self.assertRaises(ValueError):
            R.RuleResult(4, 'Covers', R.NOT_CHECKED)
        with self.assertRaises(ValueError):
            R.RuleResult(6, 'none', R.PASS)
        r = R.RuleResult(5, 'Printable', R.FAIL, [R.Reason('R5 web under 3.0', 'web 2.5 mm',
                                                           {'web_mm': 2.5})])
        self.assertEqual(r.codes, ['R5 web under 3.0'])
        self.assertEqual(r.to_dict()['reasons'][0]['numbers'], {'web_mm': 2.5})

    def test_arm_verdict(self):
        ok = [R.RuleResult(k, 't', R.PASS) for k in range(1, 6)]
        self.assertEqual(R.arm_verdict(ok), (R.REPRODUCED, []))
        nc = ok[:3] + [R.RuleResult(4, 't', R.NOT_CHECKED, [R.Reason('R4 x', 'y')])] + ok[4:]
        self.assertEqual(R.arm_verdict(nc), (R.NOT_JUDGED, [4]))
        bad = nc[:4] + [R.RuleResult(5, 't', R.FAIL, [R.Reason('R5 x', 'y')])]
        self.assertEqual(R.arm_verdict(bad)[0], R.FAILED)
        self.assertEqual(R.arm_verdict(ok[:2]), (R.NOT_JUDGED, [3, 4, 5]))
        self.assertEqual(R.VERDICTS, (R.PASS, R.FAIL, R.NOT_CHECKED))   # no stub verdict

    def test_arm_verdict_of_any_iterable(self):
        # Codex EXO-877 item 9 (runner.py): an iterator holding a FAIL gave REPRODUCED (read
        # twice, empty the second time)
        ok = [R.RuleResult(k, 't', R.PASS) for k in range(1, 6)]
        failed = [R.RuleResult(1, 't', R.FAIL, [R.Reason('R1 x', 'y')])] + ok[1:]
        unsure = [R.RuleResult(1, 't', R.NOT_CHECKED, [R.Reason('R1 x', 'y')])] + ok[1:]
        for rows, want in ((failed, (R.FAILED, [])), (unsure, (R.NOT_JUDGED, [1])),
                           (ok, (R.REPRODUCED, []))):
            self.assertEqual(R.arm_verdict(iter(rows)), want)
            self.assertEqual(R.arm_verdict(r for r in rows), want)
            self.assertEqual(R.arm_verdict(tuple(rows)), want)


class Patches(unittest.TestCase):

    def test_apply_patch_operations(self):
        d = {'a': [1, 2, 3], 'b': {'c': 1.0, 'd': [{'x': 1}]}, 'e': 'keep'}
        apply_patch(d, {'set': [[['b', 'c'], 2.0]], 'append': [[['a'], 4]],
                        'append_copy': [[['b', 'd'], ['b', 'd', 0], [[['x'], 9]]]],
                        'scale': [[['a'], 2.0]], 'delete': [['a', 0], ['a', 2]]})
        self.assertEqual(d, {'a': [4.0, 8.0], 'b': {'c': 2.0, 'd': [{'x': 1}, {'x': 9}]},
                             'e': 'keep'})


if __name__ == '__main__':
    unittest.main()
