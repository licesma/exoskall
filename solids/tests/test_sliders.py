"""The slider app (EXO-816) without a browser: viser's server and URDF visualizer on a package the
builder wrote. One slider per joint inside the device's stop window, a button per recorded pose,
the robot beside the device for YAM with its vendored meshes, a pose outside a window drawn
exactly with a note, and the robot moved by the same joint names."""
import math
import os
import socket
import tempfile
import unittest

import numpy as np

import probe as T
from exosolid import build as B, dump as D, sliders as S


def free_port():
    s = socket.socket()
    s.bind(('127.0.0.1', 0))
    n = s.getsockname()[1]
    s.close()
    return n


class App(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import viser
        cls.tmp = tempfile.TemporaryDirectory()
        d = D.load(T.fixture_path('gen-v3_yam.plan.json'))
        parts, _m, _s, inv = B.build_parts(d)
        out = os.path.join(cls.tmp.name, 'gen-v3__yam')
        os.makedirs(out)
        cls.device, _ms, cls.pkg, _r = B.device_of(d, parts, inv, out, prefix='gen-v3__yam')
        cls.d = d
        cls.server = viser.ViserServer(host='127.0.0.1', port=free_port(), verbose=False)
        cls.app = S.App(cls.server, cls.tmp.name)
        cls.app.load('yam', 'gen-v3')

    @classmethod
    def tearDownClass(cls):
        cls.server.stop()
        cls.tmp.cleanup()

    def test_sliders_inside_the_stop_windows(self):
        win = self.d['planner_stop_windows_deg']
        self.assertEqual(len(self.app.sliders), len(self.d['modules']))
        for m in self.d['modules']:
            s, lo, hi = self.app.sliders[m['joint']]
            self.assertEqual((lo, hi), tuple(win[m['label']]))
            self.assertEqual((s.min, s.max), (lo, hi))

    def test_robot_beside_with_its_meshes(self):
        self.assertIsNotNone(self.app.rob)
        self.assertIn('checker/common/robot_models/yam', self.app.notes.content)
        self.assertIn('no collision check', self.app.notes.content)
        self.app.overlay.value = False
        np.testing.assert_allclose(self.app.rob_root.position, self.app.offset * self.app.offset_dir, atol=1e-9)
        self.assertAlmostEqual(self.app.offset_dir[2], 0.0)
        self.app.overlay.value = True
        self.assertEqual(tuple(self.app.rob_root.position), (0.0, 0.0, 0.0))

    def test_pose_buttons_and_exact_pose(self):
        """A recorded pose outside a stop window (A4 at 120 deg, window -97 .. 90) is drawn
        exactly and the page says the sliders clamp; both models get the same angles by name."""
        name = self.d['modules'][3]['joint']
        q = dict((m['joint'], 0.0) for m in self.d['modules'])
        q[name] = 120.0
        self.app.set_pose(q, 'planted')
        self.assertIn('the sliders clamp', self.app.notes.content)
        self.assertEqual(self.app.q_deg()[name], 120.0)
        s, lo, hi = self.app.sliders[name]
        self.assertEqual(s.value, hi)
        cfg_dev = dict(zip(self.app.dev.get_actuated_joint_names(), self.app.dev._urdf.cfg))
        cfg_rob = dict(zip(self.app.rob.get_actuated_joint_names(), self.app.rob._urdf.cfg))
        self.assertAlmostEqual(cfg_dev[name], math.radians(120.0))
        self.assertAlmostEqual(cfg_rob[name], math.radians(120.0))

    def test_device_drawn_where_pinocchio_puts_it(self):
        """yourdfpy (what viser draws) and pinocchio (what the builder poses with) on the same
        package agree."""
        q = dict((m['label'], 15.0 + 9.0 * i) for i, m in enumerate(self.d['modules']))
        self.app.set_pose(dict((self.device.names[k], v) for k, v in q.items()), 'test')
        P = self.device.placements(q)
        for k, lab in enumerate(self.device.labels, start=1):
            Tm = self.app.dev._urdf.get_transform('exo_%s' % lab)
            self.assertLess(np.abs(Tm[:3, 3] * 1000.0 - P[k][1]).max(), 1e-9)
            self.assertLess(np.abs(Tm[:3, :3] - P[k][0]).max(), 1e-12)


if __name__ == '__main__':
    unittest.main()
