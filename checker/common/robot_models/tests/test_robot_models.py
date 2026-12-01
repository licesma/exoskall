"""The vendored robot models: every file is the one SOURCE.md lists (bytes and sha256), and the
YAM URDF's arm chain finds its meshes there (all but the gripper, as the scorer-3 run had)."""
import hashlib
import os
import re
import unittest

from checker.common.arm import DEFAULT_CORPUS, corpus_entry, urdf_path_of
from checker.common.robot_models import HERE, mesh_dir
from checker.common.urdf import Urdf

ROW = re.compile(r'^\| (\S+) \| (\d+) \| ([0-9a-f]{64}) \|', re.M)


class VendoredFiles(unittest.TestCase):

    def test_every_file_is_the_one_source_md_lists(self):
        for key in sorted(os.listdir(HERE)):
            d = mesh_dir(key)
            if d is None:
                continue
            rows = ROW.findall(open(os.path.join(d, 'SOURCE.md')).read())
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
        self.assertIsNone(mesh_dir('ur5e'))
        self.assertIsNone(mesh_dir('tests'))

    def test_yam_chain_finds_its_meshes_but_the_gripper(self):
        entry = corpus_entry(DEFAULT_CORPUS, 'yam')
        urdf = Urdf(urdf_path_of(DEFAULT_CORPUS, entry))
        chain = [entry['base_link']] + [urdf.joints[j]['child'] for j in entry['arm_joints']]
        found = []
        for ln in chain:
            for g in urdf.links[ln].findall('visual') + urdf.links[ln].findall('collision'):
                m = g.find('geometry').find('mesh')
                if m is not None and os.path.isfile(
                        os.path.join(mesh_dir('yam'), os.path.basename(m.get('filename')))):
                    found.append(ln)
                    break
        self.assertEqual([ln for ln in chain if ln not in found], ['gripper'])


if __name__ == '__main__':
    unittest.main()
