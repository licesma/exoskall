"""URDF limits read bound by bound, and joints that do not turn named (EXO-653 fix 3).

Codex EXO-642: deleting only joint6's `lower` on YAM made a revolute joint read as continuous
(rule 3 passed it with no stop), and Gen3's joint_2 made prismatic passed with its metre limits
reported as +-128.34 deg. Script: fixtures/audit_scripts/codex_exo642_rule3/probe_mechanical.py.
"""
import math
import os
import shutil
import tempfile
import unittest
import xml.etree.ElementTree as ET

from checker.common import stops
from checker.common import urdf as U
from checker.common.joint_ranges import CLASS_NAMES, sweep_interval, urdf_class
from checker.common.testing import arm_of, judged_against, stored_arm, stored_dump


class EditedUrdf(object):
    """A scratch copy of an arm's URDF with one joint edited; removed on exit."""

    def __init__(self, key, gen, joint, edit):
        self.key, self.gen, self.joint, self.edit = key, gen, joint, edit

    def __enter__(self):
        self.dir = tempfile.mkdtemp(prefix='checker_test_')
        tree = ET.parse(stored_arm(self.key, self.gen).urdf_path)
        self.edit(tree.getroot().find("joint[@name='%s']" % self.joint))
        self.path = os.path.join(self.dir, 'robot.urdf')
        tree.write(self.path)
        return self.path

    def __exit__(self, *exc):
        shutil.rmtree(self.dir)


def drop(attr):
    def edit(j):
        del j.find('limit').attrib[attr]
    return edit


def make_prismatic(j):
    j.set('type', 'prismatic')


def drop_limit(j):
    j.remove(j.find('limit'))


class Bounds(unittest.TestCase):

    def test_a_missing_lower_bound_is_the_urdf_default_not_continuous(self):
        with EditedUrdf('yam', 'gen-v2', 'joint6', drop('lower')) as path:
            u = U.Urdf(path)
            j = u.joints['joint6']
            self.assertEqual(j['lower'], 0.0)
            self.assertAlmostEqual(j['upper'], 2.0944, places=4)
            self.assertEqual(u.limit_notes['joint6'], {'defaults': ['lower'], 'problem': None})
            self.assertEqual(U.joint_motion(j), U.REVOLUTE)
            self.assertEqual(urdf_class(j)[0], 'stop')
            d = stored_dump('yam', 'gen-v2')
            d['end_link']['stop_block'] = None
            row = arm_of(judged_against(d, path), urdf_path=path).stops()[-1]
            self.assertEqual(row['urdf_lower_deg'], 0.0)
            self.assertEqual(row['travel_state'], stops.FREE)     # a limit, and no stop

    def test_stored_urdfs_take_no_default(self):
        for key in ('yam', 'kinova_gen3', 'sawyer', 'ur5e'):
            u = stored_arm(key).urdf
            for jn in stored_arm(key).entry['arm_joints']:
                self.assertEqual(u.limit_notes[jn]['defaults'], [], (key, jn))

    def test_a_revolute_joint_without_limit_is_limits_unknown(self):
        with EditedUrdf('yam', 'gen-v0', 'joint2', drop_limit) as path:
            u = U.Urdf(path)
            j = u.joints['joint2']
            self.assertIsNone(j['lower'])
            self.assertIn('without <limit>', u.limit_notes['joint2']['problem'])
            self.assertEqual(U.joint_motion(j), U.REVOLUTE_WITHOUT_LIMITS)
            self.assertEqual(urdf_class(j), ('limits_unknown', None))
            row = arm_of(judged_against(stored_dump('yam'), path), urdf_path=path).stops()[1]
            self.assertEqual(row['travel_state'], stops.LIMITS_UNKNOWN)


class Motion(unittest.TestCase):

    def test_prismatic_is_unsupported_and_never_in_degrees(self):
        with EditedUrdf('kinova_gen3', 'gen-v0', 'joint_2', make_prismatic) as path:
            j = U.Urdf(path).joints['joint_2']
            self.assertEqual(U.joint_motion(j), U.PRISMATIC)
            self.assertEqual(urdf_class(j), ('unsupported', None))
            self.assertIn('unsupported', CLASS_NAMES)
            self.assertEqual(sweep_interval(j), (0.0, 0.0, 0.0, False))
            row = arm_of(judged_against(stored_dump('kinova_gen3'), path),
                         urdf_path=path).stops()[1]
            self.assertIsNone(row['urdf_lower_deg'])             # was -128.34 "deg" (metres)
            self.assertEqual(row['motion'], U.PRISMATIC)
            self.assertEqual(row['travel_state'], stops.UNSUPPORTED_MOTION)

    def test_stored_joints_turn(self):
        for key in ('yam', 'kinova_gen3', 'ur5e'):
            for r in stored_arm(key).stops():
                self.assertIn(r['motion'], U.TURNING)
                if r['motion'] == U.REVOLUTE:
                    self.assertTrue(math.isfinite(r['urdf_lower_deg']))


if __name__ == '__main__':
    unittest.main()
