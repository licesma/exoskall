"""A malformed or optional field of a dump is a named state, never an exception from common
(EXO-653 fix 7). Codex EXO-648 (rule 2): a module whose joint is 'nonexistent' raised KeyError
in common/stops.py; Codex EXO-645 (rule 1): an arc whose middle point repeats its start raised
ValueError while the arm was loaded; Codex EXO-642 (rule 3): optional data erased the verdict.
"""
import unittest

from checker.common import model as M
from checker.common import stops
from checker.common.material import one_connected_body
from checker.common.module import module_differences
from checker.common.testing import arm_of, stored_dump
from checker.common.validate import plan_problems


def loaded(edit, key='yam', gen='gen-v2'):
    """The arm of a stored dump after `edit(dump)`; every shared measurement is taken once."""
    d = stored_dump(key, gen)
    edit(d)
    arm = arm_of(d)
    if arm.model is not None:
        arm.stops()
        for L in list(d.get('links') or []) + [d.get('end_link')]:
            if isinstance(L, dict) and L.get('status') == 'planned':
                one_connected_body(arm.model, L, 0.5)
    module_differences(d.get('module'))
    plan_problems(d)
    return d, arm


class NeverRaises(unittest.TestCase):

    def test_unreadable_module_frame_is_model_problem(self):
        d, arm = loaded(lambda d: d['modules'][0].update(R='abc'))
        self.assertIsNone(arm.model)
        self.assertIn('could not be read', arm.model_problem)
        self.assertEqual(plan_problems(d)[0][0], 'module 1 (A1)')

    def test_link_without_plate_is_malformed_and_the_rest_is_modelled(self):
        d, arm = loaded(lambda d: d['links'][1].pop('plate'))
        m = arm.model
        self.assertEqual(m.placement_of(d['links'][1]), M.MALFORMED)
        self.assertEqual([n for n, _w in m.problems], ['link_A23'])
        self.assertEqual(m.link_module(d['links'][2])[0], 2)
        self.assertNotIn(id(d['links'][1]), m.link_parts)
        self.assertFalse(any(p.name.startswith('link_A23') for p in m.parts))

    def test_degenerate_arc_is_malformed(self):
        def edit(d):
            arc = [s for s in d['links'][3]['centre_line'] if s['type'] == 'arc'][0]
            arc['pm'] = arc['p0']
        d, arm = loaded(edit, 'yam', 'gen-v0')
        self.assertEqual(arm.model.placement_of(d['links'][3]), M.MALFORMED)

    def test_stop_block_of_strings_is_not_solid(self):
        d, arm = loaded(lambda d: d['links'][0]['stop_block'].update(centre_deg='NaN'))
        row = arm.stops()[0]
        self.assertEqual(row['travel_state'], stops.NOT_SOLID)
        self.assertIn('not finite', row['stop_problem'])

    def test_end_mount_without_z_is_malformed(self):
        d, arm = loaded(lambda d: d['end_link']['mount'].pop('z'))
        self.assertIsNone(arm.model.end_link)
        self.assertEqual(arm.model.placement_of(d['end_link']), M.MALFORMED)
        self.assertEqual(arm.stops()[-1]['travel_state'], stops.FREE)

    def test_claims_and_hints_that_are_not_what_they_should_be(self):
        def edit(d):
            d['modules'][0]['joint'] = 'nonexistent'          # EXO-648: KeyError in stops
            d['planner_stop_windows_deg'] = 'garbage'
            d['end_mount']['t'] = [1, 2]                      # a claim common never reads
            d['links'][4].pop('status')
            d['modules'][-1]['axis_sign'] = 'x'
        d, arm = loaded(edit)
        rows = arm.stops()
        self.assertEqual(rows[0]['joint'], 'joint1')
        self.assertFalse(rows[0]['joint_matches_declared'])
        self.assertFalse(rows[-1]['sign_matches_declared'])

    def test_links_that_are_not_records(self):
        d, arm = loaded(lambda d: d.update(links=[None, 'x', 3]))
        self.assertEqual(list(arm.model.link_parts), [id(d['end_link'])])


if __name__ == '__main__':
    unittest.main()
