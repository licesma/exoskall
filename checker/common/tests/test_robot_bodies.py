"""The robot's own collision model: rigid bodies, URDF adjacency, partial and unreadable mesh
sets (EXO-653 fix 6). Each test is a case of Codex EXO-642 (rule 3), whose script is
fixtures/audit_scripts/codex_exo642_rule3/review_edges.py and reporting_repros.py.
"""
import json
import os
import shutil
import struct
import tempfile
import unittest

from checker.common import robot_collision as RC
from checker.common.robot_models import mesh_dir
from checker.common.sampling import rng, uniform_vector
from checker.common.testing import arm_of, judged_against, stored_arm, stored_dump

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


def tetrahedron(path, half_m):
    """A closed binary STL tetrahedron of vertices (+-half, +-half, +-half) m, even parity."""
    v = [(half_m, half_m, half_m), (half_m, -half_m, -half_m), (-half_m, half_m, -half_m),
         (-half_m, -half_m, half_m)]
    with open(path, 'wb') as fh:
        fh.write(bytes(80) + struct.pack('<I', 4))
        for a, b, c in ((0, 1, 2), (0, 3, 1), (0, 2, 3), (1, 3, 2)):
            fh.write(struct.pack('<12fH', 0.0, 0.0, 0.0, *(v[a] + v[b] + v[c] + (0,))))


class DegenerateScaledAndPairless(unittest.TestCase):
    """EXO-880 (Codex EXO-877 item 7: lib_tetra.py, lib_scale.py, partial.py): a model whose
    pieces vanish, a malformed mesh scale and a model with no pair to test are named states."""

    def folder(self):
        d = tempfile.mkdtemp(prefix='checker_test_')
        self.addCleanup(shutil.rmtree, d)
        return d

    def test_tetrahedra_that_lose_every_piece_are_no_model(self):
        # Codex: eight closed 4 m tetrahedra loaded COMPLETE on the round 4 iiwa, every one of
        # their 32 convex pieces (a triangle each) vanishing under erosion: 3b 1.0, R4 24 of 24
        d = self.folder()
        arm = stored_arm('kuka_iiwa14', 'round-4', robot_meshes=d)
        chain = RC.chain_links(arm.urdf, arm.entry)
        with open(os.path.join(d, RC.LINK_FILES), 'w') as fh:
            json.dump(dict((ln, ['tetra.stl']) for ln in chain), fh)
        tetrahedron(os.path.join(d, 'tetra.stl'), 2.0)
        model = RC.RobotMeshModel(arm.urdf, arm.entry, d)
        self.assertEqual((model.links, model.missing), ([], chain))
        self.assertEqual(sorted(model.lost_pieces), sorted(chain))
        robot, why = arm.robot_collision()
        self.assertIsNone(robot)
        self.assertTrue(why.startswith(RC.UNAVAILABLE) and 'no pair of links' in why, why)

    def test_one_degenerate_link_makes_the_model_partial(self):
        d = self.folder()
        for fn in os.listdir(mesh_dir('yam')):
            if fn.endswith('.stl') and fn != 'link3.stl':
                os.symlink(os.path.join(mesh_dir('yam'), fn), os.path.join(d, fn))
        tetrahedron(os.path.join(d, 'link3.stl'), 0.05)
        robot, source = stored_arm('yam', 'gen-v2', robot_meshes=d).robot_collision()
        self.assertTrue(robot.partial)
        self.assertIn('link3', robot.missing)
        self.assertEqual(robot.lost_pieces['link3'], '4 of 4')
        self.assertIn('degenerate pieces lost: link3 4 of 4', source)
        self.assertTrue(robot.collides(YAM_ROBOT_ONLY_POSE_DEG))

    def test_a_mesh_scale_of_two_numbers_is_unavailable(self):
        # Codex: scale="1 1" on YAM's base mesh raised IndexError inside rule 3 (ERROR)
        base = stored_arm('yam', 'gen-v2')
        with open(base.urdf_path) as fh:
            text = fh.read()
        old = 'filename="assets/base.stl" scale="1 1 1"'
        self.assertEqual(text.count(old), 1)
        d = self.folder()
        u = os.path.join(d, 'yam.urdf')
        for bad in ('1 1', '1 0 1', 'nan 1 1', 'a b c'):
            with open(u, 'w') as fh:
                fh.write(text.replace(old, 'filename="assets/base.stl" scale="%s"' % bad))
            arm = arm_of(judged_against(stored_dump('yam', 'gen-v2'), u), 'yam', urdf_path=u,
                         robot_meshes=mesh_dir('yam'))
            robot, why = arm.robot_collision()
            self.assertIsNone(robot, bad)
            self.assertTrue(why.startswith(RC.UNAVAILABLE) and 'mesh scale' in why, why)

    def test_two_neighbouring_links_test_nothing(self):
        # Codex partial.py: SO-101 meshes on two adjacent chain links, zero eligible pairs, were a
        # PARTIAL model and decided rule 4's FAIL; a model with nothing to test is no model
        d = self.folder()
        arm = stored_arm('so101', robot_meshes=d)
        chain = RC.chain_links(arm.urdf, arm.entry)
        stl = sorted(f for f in os.listdir(mesh_dir('so101')) if f.endswith('.stl'))[0]
        shutil.copy(os.path.join(mesh_dir('so101'), stl), os.path.join(d, 'p.stl'))
        with open(os.path.join(d, RC.LINK_FILES), 'w') as fh:
            json.dump(dict((ln, ['p.stl']) for ln in chain[:2]), fh)
        model = RC.RobotMeshModel(arm.urdf, arm.entry, d)
        self.assertEqual((len(model.links), model._pairs(), model.usable), (2, [], False))
        robot, why = arm.robot_collision()
        self.assertIsNone(robot)
        self.assertIn('no pair of links it can test', why)
        with open(os.path.join(d, RC.LINK_FILES), 'w') as fh:     # links two apart: a pair
            json.dump({chain[0]: ['p.stl'], chain[2]: ['p.stl']}, fh)
        robot, _s = stored_arm('so101', robot_meshes=d).robot_collision()
        self.assertEqual(len(robot._pairs()), 1)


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
