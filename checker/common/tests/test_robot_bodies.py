"""The robot's own collision model: rigid bodies, URDF adjacency, partial and unreadable mesh
sets (EXO-653 fix 6). Each test is a case of Codex EXO-642 (rule 3), whose script is
fixtures/audit_scripts/codex_exo642_rule3/review_edges.py and reporting_repros.py.
"""
import os
import shutil
import tempfile
import unittest

from checker.common import robot_collision as RC
from checker.common.robot_models import mesh_dir
from checker.common.sampling import rng, uniform_vector
from checker.common.testing import stored_arm

YAM_ROBOT_ONLY_POSE_DEG = (-77.155, 136.863, 4.917, 13.400, -14.639, -6.728)  # base hits
                              # link4 (rule 3's test of the same name, the stored 3b witness)
SAWYER_FIXED = ('right_l1', 'right_l2', 'right_l4')   # each has a fixed child '<name>_2' that
                              # carries collision geometry at the identity


def poses(n, k, seed=536):
    s = rng(seed)
    return [uniform_vector(s, [(-170.0, 170.0)] * n) for _ in range(k)]


class FixedGeometryIsFolded(unittest.TestCase):

    def test_moving_sawyer_geometry_to_its_parent_changes_nothing(self):
        arm = stored_arm('sawyer')
        base = RC.RobotModel(arm.urdf, arm.entry)
        moved = stored_arm('sawyer')
        for parent in SAWYER_FIXED:
            child = moved.urdf.links[parent + '_2']
            collision = child.find('collision')
            child.remove(collision)
            moved.urdf.links[parent].append(collision)
        other = RC.RobotModel(moved.urdf, moved.entry)
        self.assertEqual([len(base.prims[l]) for l in base.links],
                         [len(other.prims[l]) for l in other.links])
        qs = poses(7, 60)
        self.assertEqual([base.collides(q) for q in qs], [other.collides(q) for q in qs])

    def test_sawyer_bodies_carry_their_fixed_children(self):
        arm = stored_arm('sawyer')
        rm = RC.RobotModel(arm.urdf, arm.entry)
        for parent in SAWYER_FIXED:
            self.assertEqual(len(rm.prims[parent]), 2)
        names = [ln for ln, _T in RC.rigid_group(arm.urdf, 'right_arm_base_link', True)]
        self.assertIn('pedestal', names)               # the base body: what is fixed to it
        self.assertNotIn('head', names)                # a movable joint is never crossed


class AdjacencyAndPartialSets(unittest.TestCase):

    def mesh_subset(self, names):
        folder = tempfile.mkdtemp(prefix='checker_test_')
        self.addCleanup(shutil.rmtree, folder)
        for fn in names:
            os.symlink(os.path.join(mesh_dir('yam'), fn), os.path.join(folder, fn))
        return folder

    def test_yam_base_and_link4_alone_are_not_neighbours(self):
        folder = self.mesh_subset(('base.stl', 'link4.stl'))
        robot, source = stored_arm('yam', 'gen-v2', robot_meshes=folder).robot_collision()
        self.assertEqual(robot.links, ['base', 'link4'])
        self.assertTrue(robot.partial)
        self.assertIn('PARTIAL', source)
        self.assertTrue(robot.collides(YAM_ROBOT_ONLY_POSE_DEG))

    def test_the_vendored_yam_set_is_partial_without_the_gripper(self):
        robot, source = stored_arm('yam', 'gen-v2', robot_meshes=mesh_dir('yam')) \
            .robot_collision()
        self.assertEqual(robot.missing, ['gripper'])
        self.assertTrue(robot.collides(YAM_ROBOT_ONLY_POSE_DEG))


class UnreadableMeshes(unittest.TestCase):

    def test_a_bad_vertex_is_robot_model_unavailable_not_an_exception(self):
        folder = tempfile.mkdtemp(prefix='checker_test_')
        self.addCleanup(shutil.rmtree, folder)
        with open(os.path.join(folder, 'base.stl'), 'w') as fh:
            fh.write('solid base\nvertex BAD 0 0\nendsolid\n')
        robot, why = stored_arm('yam', 'gen-v2', robot_meshes=folder).robot_collision()
        self.assertIsNone(robot)
        self.assertTrue(why.startswith(RC.UNAVAILABLE), why)

    def test_read_stl_names_what_is_wrong(self):
        folder = tempfile.mkdtemp(prefix='checker_test_')
        self.addCleanup(shutil.rmtree, folder)
        for name, text in (('empty.stl', 'solid x\nendsolid\n'),
                           ('short.stl', 'solid x\nvertex 1 2\nvertex 1 2 3\nvertex 1 2 3\n')):
            path = os.path.join(folder, name)
            with open(path, 'w') as fh:
                fh.write(text)
            with self.assertRaises(RC.MeshError):
                RC.read_stl(path)


if __name__ == '__main__':
    unittest.main()
