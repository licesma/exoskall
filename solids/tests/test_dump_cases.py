"""A gen-v2 and a gen-v3 dump end to end (fixtures copied from scores/ on 2026-12-01): every
planned part built and accounted, every check that runs passes, the planner's refusal is a
partial build with exit 0 and a DISCONNECTED chain in the URDF package, the dump's own collision
witnesses are replayed (EXO-713 item 7, EXO-816)."""
import json
import os
import tempfile
import unittest

import probe as T
from exosolid import build as B


class GenV2So101(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.rep = B.build(T.fixture_path('gen-v2_so101.plan.json'), cls.tmp.name, render=False,
                          log=lambda *a: None)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_partial_by_refusal_exit_0(self):
        self.assertEqual(self.rep['exit_code'], 0, self.rep['failures'])
        self.assertTrue(self.rep['result'].startswith('PARTIAL'))
        self.assertEqual(self.rep['summary']['states']['REFUSED_BY_PLANNER'], ['link_A45'])
        self.assertEqual(self.rep['summary']['states']['BUILDER_FAILURE'], [])

    def test_checks_pass(self):
        for k, v in self.rep['checks'].items():
            if k == 'ribbon_section' and v['state'] == 'NOT_PERFORMED':
                self.assertIn('W x T NOT MEASURED', v['why'])
                self.assertIn('NOT MEASURED', self.rep['result'] + ' ')
                continue
            self.assertEqual(v['state'], 'PASS', (k, v))

    def test_witnesses_replayed(self):
        keys = [k for k in self.rep['interference'] if k.startswith('witness')]
        self.assertGreaterEqual(len(keys), 4)
        for k in keys:
            v = self.rep['interference'][k]
            self.assertIn('planner_range_gate', v['source'])
            self.assertTrue(v['pairs_checked'])
            self.assertEqual(v['not_checked'], [])

    def test_disconnected_chain_marked(self):
        """The refused link_A45 leaves A5 and the end link at their planned frames: the URDF
        package keeps them, and its manifest and URDF say the chain is disconnected there."""
        pk = self.rep['urdf_package']
        self.assertEqual([g['missing'] for g in pk['disconnected']], ['link_A45'])
        d = os.path.join(self.tmp.name, pk['dir'])
        with open(os.path.join(d, 'manifest.json')) as fh:
            man = json.load(fh)
        g = man['disconnected'][0]
        self.assertEqual(g['between'], ['A4', 'A5'])
        self.assertIn('end_A5', g['floating_parts'])
        self.assertIn('link_A45', [r['part'] for r in man['omitted']])
        with open(os.path.join(d, pk['urdf'])) as fh:
            self.assertIn('DISCONNECTED: link_A45', fh.read())


class GenV3Yam(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.rep = B.build(T.fixture_path('gen-v3_yam.plan.json'), cls.tmp.name, render=False,
                          interference=False, log=lambda *a: None)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_complete_and_checks(self):
        self.assertEqual(self.rep['exit_code'], 0, self.rep['failures'])
        for k in ('axes_vs_urdf', 'module_order', 'urdf_sha256', 'link_features', 'urdf_package', 'device_fk_vs_robot'):
            self.assertEqual(self.rep['checks'][k]['state'], 'PASS', k)
        self.assertEqual(self.rep['checks']['interference']['state'], 'NOT_PERFORMED')
        self.assertFalse(self.rep['result'].startswith('COMPLETE'))

    def test_every_link_and_the_end_link_measured(self):
        s = self.rep['summary']
        self.assertEqual(s['link_holes_missing'], 0)
        a, b = s['section_segments_measured'].split(' of ')
        self.assertEqual(a, b)
        self.assertEqual(s['section_size_NOT_MEASURED_on'], ['link_A12', 'link_A56'])
        self.assertLess(s['section_turn_from_carried_max_deg'], 1e-6)
        self.assertEqual(self.rep['measured']['end_link']['rotor_holes']['missing'], 0)
        self.assertEqual(self.rep['dump_normals_off_carried'], {})


if __name__ == '__main__':
    unittest.main()
