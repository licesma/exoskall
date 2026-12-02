"""The vendored robot models: every file is the one SOURCE.md lists (bytes and sha256); each
arm's chain finds its meshes there (arm links only: the gripper bodies are left out, as YAM's);
a folder's links.json (KUKA) and disabled_pairs.json (Panda) are read, and either malformed
makes the model unavailable, named (EXO-794)."""
import hashlib
import json
import os
import re
import shutil
import tempfile
import unittest

from checker.common.arm import DEFAULT_CORPUS, corpus_entry, urdf_path_of
from checker.common.robot_collision import (DISABLED_PAIRS, LINK_FILES, UNAVAILABLE,
                                            RobotMeshModel, chain_links, link_files,
                                            robot_model)
from checker.common.robot_models import HERE, VENDORED, mesh_dir
from checker.common.urdf import Urdf

ROW = re.compile(r'^\| (\S+) \| (\d+) \| ([0-9a-f]{64}) \|', re.M)

# Per arm: the chain links with no mesh file at all, and the files the URDF (or links.json)
# names that are not vendored: the gripper bodies, left out as YAM's (an open choice).
LEFT_OUT = {
    'yam': (['gripper'], ['gripper.stl']),
    'wx250s': (['wx250s/gripper_link'], ['wx250s_7_gripper.stl', 'wx250s_9_gripper_bar.stl']),
    'vx300s': (['vx300s/gripper_link'], ['vx300s_7_gripper.stl', 'vx300s_9_gripper_bar.stl']),
    'so101': ([], ['wrist_roll_follower_so101_v1.stl']),   # its gripper servo stays (shared name)
    'ur5e': ([], []),
    'franka_panda': ([], ['hand.stl']),
    'kuka_iiwa14': ([], []),
    'xarm7': ([], []),
    'kinova_gen3': ([], []),
    'franka_fr3': ([], []),
    'piper': ([], ['gripper_base.STL']),
    'kinova_jaco2': (['j2n6s300_link_6'], ['hand_3finger.STL']),
    'flexiv_rizon4': ([], []),
    'ur10e': ([], []),
    'ur3e': ([], []),
    'xarm6': ([], []),
    'kuka_iiwa7': ([], []),
    'unitree_z1': ([], []),
}
# Panda at a pose where only panda_link5 x panda_link7 meet (EXO-818 sample 3 of 2,000, seed 1)
PANDA_LINK5_X_LINK7_DEG = [-18.1318, 44.7515, -90.0526, -13.4128, 133.2764, 5.6049, -157.5549]


def arm(key):
    entry = corpus_entry(DEFAULT_CORPUS, key)
    return Urdf(urdf_path_of(DEFAULT_CORPUS, entry)), entry


def chain_files(key, folder=None):
    """[(chain link, files found, files absent)] as RobotMeshModel reads the folder."""
    urdf, entry = arm(key)
    folder = folder or mesh_dir(key)
    files = link_files(folder)
    out = []
    for k, ln in enumerate(chain_links(urdf, entry)):
        ms = RobotMeshModel._body_meshes(urdf, ln, folder, k == 0, files)
        out.append((ln, [os.path.basename(m[0]) for m in ms if os.path.isfile(m[0])],
                    [os.path.basename(m[0]) for m in ms if not os.path.isfile(m[0])]))
    return out


class VendoredFiles(unittest.TestCase):

    def test_every_file_is_the_one_source_md_lists(self):
        for key in sorted(os.listdir(HERE)):
            d = mesh_dir(key)
            if d is None:
                continue
            with open(os.path.join(d, 'SOURCE.md')) as fh:
                rows = ROW.findall(fh.read())
            self.assertGreater(len(rows), 1, key)
            listed = set(f for f, _n, _h in rows)
            self.assertEqual(listed, set(os.listdir(d)) - {'SOURCE.md'}, key)
            for f, n, h in rows:
                with open(os.path.join(d, f), 'rb') as fh:
                    data = fh.read()
                self.assertEqual((len(data), hashlib.sha256(data).hexdigest()), (int(n), h),
                                 (key, f))

    def test_mesh_dir(self):
        self.assertEqual(mesh_dir('yam'), os.path.join(HERE, 'yam'))
        self.assertEqual(sorted(k for k in os.listdir(HERE) if mesh_dir(k)), sorted(VENDORED))
        self.assertIsNone(mesh_dir('sawyer'))       # its model is its URDF's primitives
        self.assertIsNone(mesh_dir('tests'))


class Chains(unittest.TestCase):
    """Each arm's base-to-tip chain finds its meshes, all but its gripper bodies."""

    def test_every_vendored_arm(self):
        self.assertEqual(sorted(LEFT_OUT), sorted(VENDORED))
        for key, (no_mesh, absent) in sorted(LEFT_OUT.items()):
            rows = chain_files(key)
            self.assertEqual([ln for ln, found, _a in rows if not found], no_mesh, key)
            self.assertEqual([f for _l, _f, a in rows for f in a], absent, key)

    def test_kuka_needs_its_links_json(self):
        # the KUKA URDF names cylinders, glTF and OBJ: without links.json nothing is found
        d = tempfile.mkdtemp(prefix='checker_kuka_')
        self.addCleanup(shutil.rmtree, d)
        for f in os.listdir(mesh_dir('kuka_iiwa14')):
            if f != LINK_FILES:
                shutil.copy(os.path.join(mesh_dir('kuka_iiwa14'), f), d)
        self.assertEqual([ln for ln, found, _a in chain_files('kuka_iiwa14', d) if found], [])
        urdf, entry = arm('kuka_iiwa14')
        rm, why = robot_model(urdf, entry, d)           # meshes given, none found: named
        self.assertIsNone(rm)
        self.assertTrue(why.startswith(UNAVAILABLE) and 'no pair of links' in why, why)

    def test_kuka_model_from_links_json(self):
        urdf, entry = arm('kuka_iiwa14')
        rm, source = robot_model(urdf, entry, mesh_dir('kuka_iiwa14'))
        self.assertIsInstance(rm, RobotMeshModel)
        self.assertEqual((len(rm.links), rm.partial), (8, False))
        self.assertFalse(rm.collides([0.0] * 7))


class FolderRecords(unittest.TestCase):
    """links.json and disabled_pairs.json: read when sound, the model unavailable when not."""

    def folder(self, key, name, text):
        d = tempfile.mkdtemp(prefix='checker_model_')
        self.addCleanup(shutil.rmtree, d)
        for f in os.listdir(mesh_dir(key)):
            shutil.copy(os.path.join(mesh_dir(key), f), d)
        if text is None:
            os.remove(os.path.join(d, name))
        else:
            with open(os.path.join(d, name), 'w') as fh:
                fh.write(text)
        return d

    def test_a_broken_links_json(self):
        urdf, entry = arm('kuka_iiwa14')
        for text in ('{"iiwa_link_1": ', '["link_1.stl"]', '{"iiwa_link_1": "link_1.stl"}',
                     '{"iiwa_link_1": [1]}', '{"iiwa_link_1": ["../yam/base.stl"]}'):
            rm, why = robot_model(urdf, entry, self.folder('kuka_iiwa14', LINK_FILES, text))
            self.assertIsNone(rm, text)
            self.assertTrue(why.startswith('%s: %s' % (UNAVAILABLE, LINK_FILES)), why)

    def test_panda_link5_x_link7_is_never_tested(self):
        urdf, entry = arm('franka_panda')
        rm, source = robot_model(urdf, entry, mesh_dir('franka_panda'))
        self.assertEqual(rm.disabled, set([frozenset(('panda_link5', 'panda_link7'))]))
        self.assertIn('panda.srdf', rm.disabled_source)
        self.assertIn('never tested', source)
        self.assertFalse(rm.collides(PANDA_LINK5_X_LINK7_DEG))
        bare, _s = robot_model(urdf, entry, self.folder('franka_panda', DISABLED_PAIRS, None))
        self.assertEqual(bare.disabled, set())
        self.assertTrue(bare.collides(PANDA_LINK5_X_LINK7_DEG))
        self.assertFalse(bare.collides([0.0] * 7))

    def test_a_broken_disabled_pairs_file(self):
        urdf, entry = arm('franka_panda')
        with open(os.path.join(mesh_dir('franka_panda'), DISABLED_PAIRS)) as fh:
            good = json.load(fh)
        cases = ['{"pairs": [["panda_link5", "panda_link7"]]}',                 # no source
                 json.dumps(dict(good, pairs=[])),
                 json.dumps(dict(good, pairs=[['panda_link5']])),
                 json.dumps(dict(good, pairs=[['panda_link5', 'panda_link5']])),
                 json.dumps(dict(good, pairs=[['panda_link5', 'panda_hand']])),  # off the chain
                 'not json']
        for text in cases:
            rm, why = robot_model(urdf, entry, self.folder('franka_panda', DISABLED_PAIRS, text))
            self.assertIsNone(rm, text)
            self.assertTrue(why.startswith('%s: %s' % (UNAVAILABLE, DISABLED_PAIRS)), why)

    def test_a_null_record_is_no_record(self):
        # EXO-880 (Codex lib_loader.py): a disabled_pairs.json of JSON null was read as no file,
        # testing the pair the maker disables (20 eligible pairs became 21)
        for key, name in (('franka_panda', DISABLED_PAIRS), ('kuka_iiwa14', LINK_FILES)):
            urdf, entry = arm(key)
            rm, why = robot_model(urdf, entry, self.folder(key, name, 'null'))
            self.assertIsNone(rm, key)
            self.assertTrue(why.startswith('%s: %s: JSON null' % (UNAVAILABLE, name)), why)

    def test_a_file_map_key_that_is_no_link(self):
        urdf, entry = arm('kuka_iiwa14')
        with open(os.path.join(mesh_dir('kuka_iiwa14'), LINK_FILES)) as fh:
            files = json.load(fh)
        files['spelling_error'] = ['link_1.stl']
        rm, why = robot_model(urdf, entry, self.folder('kuka_iiwa14', LINK_FILES,
                                                        json.dumps(files)))
        self.assertIsNone(rm)
        self.assertIn('spelling_error not a link of the URDF', why)

    def test_a_file_map_cannot_make_a_left_out_body_complete(self):
        # EXO-880 (Codex lib_loader.py): Panda's eight arm meshes with a links.json naming them
        # loaded COMPLETE although the hand the URDF fixes to link8 is still absent
        urdf, entry = arm('franka_panda')
        plain, _s = robot_model(urdf, entry, mesh_dir('franka_panda'))
        self.assertTrue(plain.partial)
        files = dict(('panda_link%d' % k, ['link%d.stl' % k]) for k in range(8))
        rm, source = robot_model(urdf, entry, self.folder('franka_panda', LINK_FILES,
                                                          json.dumps(files)))
        self.assertTrue(rm.partial)
        self.assertIn('panda_hand', rm.unmapped)
        self.assertIn('gives no file: ', source)
        self.assertEqual(len(rm._pairs()), len(plain._pairs()))

    def test_no_other_arm_declares_one(self):
        self.assertEqual([k for k in VENDORED if os.path.isfile(
            os.path.join(mesh_dir(k), DISABLED_PAIRS))], ['franka_panda'])


if __name__ == '__main__':
    unittest.main()
