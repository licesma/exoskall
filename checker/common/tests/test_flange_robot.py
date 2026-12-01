"""The robot's flange normal comes from the robot's URDF, not from the device (EXO-653).

Codex EXO-648 and Fable EXO-649 (rule 2): with Panda's fixed panda_joint8 turned 30 deg about
x, the checker measured the mount face against the device's own last axis and read 0 deg.
Scripts: fixtures/audit_scripts/codex_exo648_rule2/rule2_repros.py, fable_exo649_rule2/.
"""
import math
import os
import shutil
import tempfile
import unittest
import xml.etree.ElementTree as ET

from checker.common import flange as FL
from checker.common.testing import arm_of, judged_against, stored_arm, stored_dump
from checker.common.transforms import dot, unit


def angle_deg(u, v):
    return math.degrees(math.acos(max(-1.0, min(1.0, abs(dot(unit(u), unit(v)))))))


class RobotFlange(unittest.TestCase):

    def test_stored_flanges_lie_along_the_device_axis(self):
        for key, axis in (('franka_panda', 'z'), ('ur5e', 'x'), ('kinova_gen3', 'z'),
                          ('yam', 'z')):
            a = stored_arm(key)
            normal, name, _s = FL.flange_normal(a.urdf, a.entry)
            self.assertEqual(name, axis, key)
            self.assertLess(angle_deg(normal, a.model.axis[-1]), 1e-3, key)
            rec = FL.flange_record_offsets(a.urdf, a.entry)
            self.assertLess(max(rec), 1e-6, key)

    def test_a_flange_turned_30_deg_reads_30_deg(self):
        d = stored_dump('franka_panda', 'gen-v2')
        folder = tempfile.mkdtemp(prefix='checker_test_')
        self.addCleanup(shutil.rmtree, folder)
        tree = ET.parse(arm_of(d).urdf_path)
        tree.getroot().find("joint[@name='panda_joint8']/origin").set('rpy', '%r 0 0'
                                                                       % (math.pi / 6))
        path = os.path.join(folder, 'panda.urdf')
        tree.write(path)
        a = arm_of(judged_against(d, path), urdf_path=path)
        normal, _name, _s = FL.flange_normal(a.urdf, a.entry)
        self.assertAlmostEqual(angle_deg(normal, a.model.axis[-1]), 30.0, places=6)
        rot, _t = FL.flange_record_offsets(a.urdf, a.entry)     # the corpus record is stale
        self.assertAlmostEqual(rot, 30.0, places=6)
        # scorer-3's tool direction is the device's own axis: it cannot see the turn
        self.assertLess(angle_deg(FL.tool_direction(a.urdf, a.entry, a.model)[0],
                                  a.model.axis[-1]), 1e-9)

    def test_an_unreadable_outward_sense_is_none_not_a_guess(self):
        a = stored_arm('open_manipulator_x')
        normal, name, offset = FL.flange_normal(a.urdf, a.entry)
        self.assertIsNone(normal)
        self.assertLess(abs(offset), FL.TOOL_DIRECTION_MIN_MM)


if __name__ == '__main__':
    unittest.main()
