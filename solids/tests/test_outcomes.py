"""Build outcomes and exit codes (EXO-713 item 2, EXO-816), through the command line in-process on
small dumps cut from the gen-v3 YAM fixture: COMPLETE only when every check ran and passed; a
check not asked for is exit 0 but never COMPLETE; a check that raises fails the run and keeps the
other links' failures; a planner refusal is exit 0 and partial; a lost link, a failed own check
(URDF hash, module order, link features) is exit 1 with a FAIL line and a partial STEP; input the
builder cannot read is exit 2 with one line and leaves no older STEP or report of that prefix; a
running dump is exit 3; the caption is in every report, headless too, and says what the pose is,
which joints are outside their range and what floats; a module STEP needs an explicit map."""
import contextlib
import copy
import io
import json
import math
import os
import tempfile
import unittest

from unittest import mock

import probe as T
from exosolid import __main__ as CLI, build as B, check as CK, parts as P


def small_dump(labels=('A2', 'A3')):
    """Modules `labels` of the gen-v3 YAM fixture and the links between them; no end link.
    (link_A23 and link_A34 show their ribbon section; link_A12 is fused with its pad and plate.)"""
    d = T.fixture('gen-v3_yam.plan.json')
    d['modules'] = [m for m in d['modules'] if m['label'] in labels]
    d['links'] = [L for L in d['links'] if L['a'] in labels and L['b'] in labels]
    d['end_link'] = None
    d['status'] = 'complete'
    for k in ('planner_range_gate', 'planner_coverage', 'planner_stop_windows_deg', 'planner_modules'):
        d.pop(k, None)
    d['planner_reference_pose_deg'] = dict((lab, 0.0) for lab in labels)
    return d


class Outcomes(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = self.tmp.name

    def tearDown(self):
        self.tmp.cleanup()

    def run_cli(self, d, *args, name='d.json', out='out', inter=False):
        path = os.path.join(self.dir, name)
        if d is not None:
            with open(path, 'w') as fh:
                json.dump(d, fh)
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc = CLI.main([path, '--out', os.path.join(self.dir, out), '--no-render']
                          + ([] if inter else ['--no-interference']) + list(args))
        text = buf.getvalue()
        self.assertNotIn('Traceback', text)
        return rc, text, os.path.join(self.dir, out)

    def report(self, out):
        reps = [f for f in os.listdir(out) if f.endswith('.report.json')]
        with open(os.path.join(out, reps[0])) as fh:
            return json.load(fh)

    def test_complete(self):
        rc, text, out = self.run_cli(small_dump(), inter=True)
        self.assertEqual(rc, 0, text)
        rep = self.report(out)
        self.assertTrue(rep['result'].startswith('COMPLETE'), rep['result'])
        self.assertEqual(set(v['state'] for v in rep['checks'].values()), {'PASS'})

    def test_a_check_not_asked_for_is_never_complete(self):
        rc, text, out = self.run_cli(small_dump())
        self.assertEqual(rc, 0, text)
        rep = self.report(out)
        self.assertTrue(rep['result'].startswith('BUILT, CHECKS SKIPPED ON REQUEST'), rep['result'])
        self.assertIn('interference', rep['result'])

    def test_a_check_that_raises_fails_and_keeps_other_failures(self):
        """EXO-788 PL11: a raise while measuring one link plus a fault on another exited 0,
        COMPLETE; the fault was dropped."""
        real = CK.link_measures

        def planted(d, part, L, M=None):
            if part.name == 'link_A23':
                raise RuntimeError('planted')
            m = real(d, part, L, M)
            m['pad_r_mm'] += 0.3
            return m
        with mock.patch.object(CK, 'link_measures', planted):
            rc, text, out = self.run_cli(small_dump(('A2', 'A3', 'A4')))
        self.assertEqual(rc, 1, text)
        self.assertIn('\nFAIL: ', text)
        rep = self.report(out)
        self.assertFalse(rep['result'].startswith('COMPLETE'))
        self.assertIn('measurement raised on link_A23', rep['result'])
        self.assertIn('link_A34: pad radius', rep['result'])

    def test_a_failed_link_check_fails_the_run(self):
        real = CK.link_measures

        def planted(d, part, L, M=None):
            m = real(d, part, L, M)
            m['journal_r_mm'] += 0.2
            return m
        with mock.patch.object(CK, 'link_measures', planted):
            rc, text, out = self.run_cli(small_dump())
        self.assertEqual(rc, 1, text)
        self.assertEqual(self.report(out)['checks']['link_features']['state'], 'FAIL')

    def test_input_error_leaves_no_older_output_of_its_prefix(self):
        """Codex: a truncated JSON or a wrong format on a re-used prefix returned 2 and left the
        earlier STEP and COMPLETE report in place."""
        for name, bad in (('trunc', '{"format": "exo-plan-dump/1", "status"'),
                          ('format', json.dumps(dict(small_dump(), format='typo')))):
            rc, text, out = self.run_cli(small_dump(), '--prefix', 'p', out='o_' + name)
            self.assertEqual(rc, 0, text)
            self.assertTrue(os.path.isfile(os.path.join(out, 'p.step')))
            self.assertTrue(os.path.isdir(os.path.join(out, 'p_urdf')))
            with open(os.path.join(self.dir, name + '.json'), 'w') as fh:
                fh.write(bad)
            rc, text, out = self.run_cli(None, '--prefix', 'p', name=name + '.json', out='o_' + name)
            self.assertEqual(rc, 2, text)
            self.assertEqual(sorted(os.listdir(out)), [], (name, os.listdir(out)))
        # no --prefix: the prefix a readable wrong-format file names; else the outputs whose report names
        # this same dump file, and nobody else's (EXO-876: a truncated file erased two other builds)
        rc, text, out = self.run_cli(small_dump(), out='o_default')
        self.assertTrue(os.path.isfile(os.path.join(out, 'gen-v3__yam.step')))
        rc, text, out = self.run_cli(None, name='trunc.json', out='o_default')
        self.assertEqual(rc, 2, text)
        self.assertTrue(os.path.isfile(os.path.join(out, 'gen-v3__yam.step')))
        with open(os.path.join(self.dir, 'd.json'), 'w') as fh:
            fh.write('{"format": "exo-pl')
        rc, text, out = self.run_cli(None, name='d.json', out='o_default')
        self.assertEqual(rc, 2, text)
        self.assertEqual(sorted(os.listdir(out)), [])

    def test_caption_in_a_headless_report(self):
        """Codex: zero of 37 headless reports had a caption."""
        rc, text, out = self.run_cli(small_dump())
        cap = [t for t, _c in self.report(out)['caption']]
        self.assertTrue(any(t.startswith('pose: the dump\'s reference pose') for t in cap), cap)
        self.assertIn('every joint inside its URDF range at this pose', cap)

    def test_caption_says_q0_when_no_reference(self):
        d = small_dump()
        del d['planner_reference_pose_deg']
        rc, text, out = self.run_cli(d)
        cap = [t for t, _c in self.report(out)['caption']]
        self.assertTrue(any(t.startswith('pose: q = 0: the dump records no reference pose') for t in cap), cap)

    def test_caption_names_joints_outside_their_range(self):
        rc, text, out = self.run_cli(small_dump(), '--pose', 'A3=-150')     # joint3's URDF range is 0 .. 180
        cap = dict(self.report(out)['caption'])
        line = [t for t in cap if t.startswith('joints outside their URDF range at this pose')]
        self.assertEqual(len(line), 1, cap)
        self.assertIn('A3 -150', line[0])
        self.assertEqual(cap[line[0]], 'red')

    def test_caption_says_what_floats(self):
        d = small_dump(('A2', 'A3', 'A4'))
        [L for L in d['links'] if L['name'] == 'link_A23'][0].update(status='refused', reason='test')
        rc, text, out = self.run_cli(d)
        cap = dict(self.report(out)['caption'])
        line = [t for t in cap if t.startswith('no link_A23 between A2 and A3')]
        self.assertEqual(len(line), 1, cap)
        self.assertIn('A3, A4', line[0])
        self.assertIn('float', line[0])

    def test_planner_refusal_is_partial_exit_0(self):
        d = small_dump()
        d['links'][0].update(status='refused', reason='test')
        rc, text, out = self.run_cli(d)
        self.assertEqual(rc, 0, text)
        rep = self.report(out)
        self.assertTrue(rep['result'].startswith('PARTIAL'))
        self.assertIn('link_A23', rep['summary']['states']['REFUSED_BY_PLANNER'])
        self.assertNotIn('FAIL', text)

    def test_lost_link_fails_and_its_heads_are_not_drawn(self):
        d = small_dump()
        del d['links'][0]['section']
        rc, text, out = self.run_cli(d)
        self.assertEqual(rc, 1, text)
        self.assertIn('\nFAIL: ', text)
        rep = self.report(out)
        self.assertTrue(rep['partial'])
        self.assertIn('link_A23', rep['summary']['states']['BUILDER_FAILURE'])
        self.assertFalse([p for p in rep['parts'] if 'head' in p['name']])
        self.assertTrue([r for r in rep['inventory'] if r['state'] == 'NOT_DRAWN'])
        self.assertTrue(os.path.isfile(os.path.join(out, rep['step'])))
        self.assertIn('FAIL', rep['result'])

    def test_urdf_hash_mismatch_fails(self):
        d = small_dump()
        d['urdf_sha256'] = 'f' * 64
        rc, text, out = self.run_cli(d)
        self.assertEqual(rc, 1, text)
        self.assertEqual(self.report(out)['checks']['urdf_sha256']['state'], 'FAIL')

    def test_modules_out_of_order_fail(self):
        d = small_dump()
        d['modules'] = d['modules'][::-1]
        rc, text, out = self.run_cli(d)
        self.assertEqual(rc, 1, text)
        self.assertEqual(self.report(out)['checks']['module_order']['state'], 'FAIL')

    def test_bad_input_one_line_exit_2(self):
        cases = []
        d = small_dump()
        d['planner_reference_pose_deg'] = {'A2': float('nan'), 'A3': 0.0}
        cases.append(('nan', d))
        d = small_dump()
        d['units'] = 'inches'
        cases.append(('units', d))
        d = small_dump()
        d['format'] = 'typo'
        cases.append(('format', d))
        d = small_dump()
        del d['module']['pad_t']
        cases.append(('module key', d))
        d = small_dump()
        d['urdf'] = 'nowhere/none.urdf'
        cases.append(('urdf', d))
        d = small_dump()
        d['modules'][1]['R'][0][0] = 1.05
        cases.append(('frame', d))
        for name, d in cases:
            rc, text, _out = self.run_cli(d, out='o_' + name.replace(' ', '_'))
            self.assertEqual(rc, 2, (name, text))
            self.assertTrue(text.startswith('ERROR: '), (name, text))
            self.assertEqual(len(text.strip().splitlines()), 1, (name, text))
        with open(os.path.join(self.dir, 'trunc.json'), 'w') as fh:
            fh.write('{"format": "exo-plan-dump/1", "status"')
        rc, text, _out = self.run_cli(None, name='trunc.json', out='o_trunc')
        self.assertEqual(rc, 2, text)

    def test_running_dump_leaves_no_older_step(self):
        rc, text, out = self.run_cli(small_dump(), '--prefix', 'p')
        self.assertEqual(rc, 0, text)
        self.assertTrue(os.path.isfile(os.path.join(out, 'p.step')))
        d = small_dump()
        d['status'] = 'running'
        rc, text, out = self.run_cli(d, '--prefix', 'p')
        self.assertEqual(rc, 3, text)
        self.assertFalse(os.path.isfile(os.path.join(out, 'p.step')))
        self.assertTrue(self.report(out)['result'].startswith('NOT BUILT'))

    def test_negative_first_pose_angle(self):
        rc, text, out = self.run_cli(small_dump(), '--pose', '-12.5,7.25')
        self.assertEqual(rc, 0, text)
        q = self.report(out)['pose']['drawn_deg']
        self.assertEqual((q['A2'], q['A3']), (-12.5, 7.25))
        rc, text, out = self.run_cli(small_dump(), '--pose', '-12.5,nan', out='o_nan')
        self.assertEqual(rc, 2, text)

    def test_summary_never_zero_for_what_did_not_run(self):
        s = B.summarize({'measured': {'module_axes_at_drawn_pose': [{'error': 'absent stator cylinder'}],
                                      'links': {'link_12': {'error': 'section threw'}}}})
        self.assertEqual(s['axis_vs_urdf_max_deg'], 'NOT MEASURED')
        self.assertEqual(s['link_holes_max_pos_err_mm'], 'NOT MEASURED')
        self.assertEqual(s['interference'], 'NOT PERFORMED')
        self.assertEqual(s['stops_pass'], 'NOT MEASURED')


class ModuleStep(unittest.TestCase):
    """--module-step: body sides from an explicit, validated map; never guessed from names."""

    def setUp(self):
        from build123d import Compound, Solid, export_step
        self.tmp = tempfile.TemporaryDirectory()
        d = self.tmp.name
        one = Solid.make_cylinder(10, 4)
        one.label = 'module shell'
        self.single = os.path.join(d, 'single.step')
        export_step(one, self.single)
        a = Solid.make_box(2, 2, 4)
        a.label = 'stator_screw'
        b = Solid.make_cylinder(2, 2)
        b.label = 'output_shaft'
        self.two = os.path.join(d, 'two.step')
        export_step(Compound(children=[a, b], label='mixed'), self.two)

    def tearDown(self):
        self.tmp.cleanup()

    def write_map(self, bodies, screws=False):
        p = os.path.join(self.tmp.name, 'm%d.json' % len(os.listdir(self.tmp.name)))
        with open(p, 'w') as fh:
            json.dump({'format': 'exo-module-map/1', 'bodies': bodies, 'rotor_screws_in_step': screws}, fh)
        return p

    def test_sides_come_from_the_map(self):
        m = P.StepModule(self.two, P.load_module_map(self.write_map({'stator_screw': 'stator', 'output_shaft': 'rotor'})))
        sides = dict((n, s) for n, _k, s, _b in m.bodies())
        self.assertEqual(sides, {'stator_screw': 'stator', 'output_shaft': 'rotor'})

    def test_no_map_or_unassigned_body_is_an_error(self):
        with self.assertRaises(P.ModuleMapError):
            P.StepModule(self.two, None).bodies()
        with self.assertRaises(P.ModuleMapError):
            P.StepModule(self.two, P.load_module_map(self.write_map({'stator_screw': 'stator'}))).bodies()
        with self.assertRaises(P.ModuleMapError):
            P.load_module_map(self.write_map({'stator_screw': 'housing'}))

    def test_single_solid_step_gives_one_body(self):
        root = P.StepModule(self.single, None)
        label = root.groups()[0][0]
        m = P.StepModule(self.single, P.load_module_map(self.write_map({label: 'stator'})))
        self.assertEqual(len(m.bodies()), 1)

    def test_cli_needs_the_map(self):
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc = CLI.main([T.fixture_path('gen-v3_yam.plan.json'), '--out', os.path.join(self.tmp.name, 'o'),
                           '--module-step', self.two, '--no-render', '--no-interference'])
        self.assertEqual(rc, 2)
        self.assertTrue(buf.getvalue().startswith('ERROR: --module-step needs --module-map'))


if __name__ == '__main__':
    unittest.main()
