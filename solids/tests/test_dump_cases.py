"""A gen-v2 and a gen-v3 dump end to end (fixtures copied from scores/ on 2026-12-01): every
planned part built and accounted, every check that runs passes, the planner's refusal is a
partial build with exit 0, the dump's own collision witnesses are replayed (EXO-713 item 7)."""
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
                          auto_poses=False, log=lambda *a: None)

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
            self.assertEqual(v['state'], 'PASS', (k, v))

    def test_witnesses_replayed(self):
        keys = [k for k in self.rep['interference'] if k.startswith('witness')]
        self.assertGreaterEqual(len(keys), 4)
        for k in keys:
            v = self.rep['interference'][k]
            self.assertIn('planner_range_gate', v['source'])
            self.assertTrue(v['pairs_checked'])
            self.assertEqual(v['not_checked'], [])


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
        self.assertTrue(self.rep['result'].startswith('COMPLETE'))
        for k in ('axes_vs_urdf', 'module_order', 'urdf_sha256', 'link_features'):
            self.assertEqual(self.rep['checks'][k]['state'], 'PASS', k)
        self.assertEqual(self.rep['checks']['interference']['state'], 'NOT_PERFORMED')

    def test_every_link_and_the_end_link_measured(self):
        s = self.rep['summary']
        self.assertEqual(s['link_holes_missing'], 0)
        a, b = s['section_segments_measured'].split(' of ')
        self.assertEqual(a, b)
        self.assertLess(s['section_turn_from_carried_max_deg'], 1e-6)
        self.assertEqual(self.rep['measured']['end_link']['rotor_holes']['missing'], 0)
        self.assertEqual(self.rep['dump_normals_off_carried'], {})


if __name__ == '__main__':
    unittest.main()
