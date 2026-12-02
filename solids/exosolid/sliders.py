"""Joint sliders for the built devices, in the browser: viser's URDF visualizer (ViserUrdf, on
yourdfpy) on the URDF packages the builder wrote (EXO-816).

    solids/.venv/bin/python -m exosolid.sliders [--views solids/views] [--port 8080]
        [--arm yam --version gen-v3 --pose "A2=30,A4=-40"]

Choose the arm and the generator version among the builds present (every
<views>/*/*_urdf/manifest.json). One slider per joint, in deg, labelled with what bounds it (the
device's stop, the robot's limit where the device has none, or nothing: one turn shown); a
button for the dump's reference pose and one per recorded witness pose. The start pose is drawn
exactly (a pose outside a slider's range is drawn as it is, and the page says the slider clamps).
The camera looks from the side the arm bends to, the robot beside it. The address printed is the
port viser bound (it moves to the next one when the port asked for is busy). The robot is drawn
beside the device (or overlaid, a checkbox), driven by the same joint names, where its meshes
are available: YAM (the six STLs of checker/common/robot_models/yam, read only) and the Panda
(robot_descriptions, pinned at the commit arms/franka_panda/SOURCE.md names, cached outside the
repository in ~/.cache/robot_descriptions or $ROBOT_DESCRIPTIONS_CACHE). Other arms: the
device only, and the page says so.

The overlay is for the eye. The device is drawn on the robot's own joint axes, so device and
robot overlap by construction: this is no collision check. The OCP CAD viewer
(`python -m exosolid.view`) stays for the B-rep, measuring and clipping.

Ours: finding the builds, the robot mesh sources, the pose buttons and the notes. The sliders,
the scene and the URDF drawing are viser's.
"""
import argparse
import functools
import glob
import json
import logging
import math
import os
import re
import sys
import threading

import numpy as np

from . import dump as D
from . import pose as K

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
YAM_MESHES = os.path.join(D.REPO, 'checker', 'common', 'robot_models', 'yam')
PANDA_SOURCE = os.path.join(D.REPO, 'arms', 'franka_panda', 'SOURCE.md')
ROBOT_RGBA = (0.55, 0.62, 0.72, 0.45)
BOUND_LABEL = {'device stop': 'device stop', 'robot limit': 'robot limit, no device stop',
               'none': 'nothing bounds it (one turn shown)'}


def find_builds(views):
    """[{'arm', 'tag', 'pkg', 'manifest', 'report'}] of the URDF packages under views."""
    out = []
    for man in sorted(glob.glob(os.path.join(views, '*', '*_urdf', 'manifest.json'))):
        with open(man) as fh:
            m = json.load(fh)
        pkg = os.path.dirname(man)
        prefix = os.path.basename(pkg)[:-len('_urdf')]
        rep = os.path.join(os.path.dirname(pkg), '%s.report.json' % prefix)
        out.append({'arm': m['dump']['arm'], 'tag': m['dump']['planner_tag'], 'pkg': pkg, 'manifest': m,
                    'report': rep if os.path.isfile(rep) else None})
    for b in out:          # two builds of one arm and version (a module STEP build, say): name the folder
        same = [x for x in out if x['arm'] == b['arm'] and x['tag'] == b['tag']]
        b['label'] = b['tag'] if len(same) == 1 else '%s (%s)' % (b['tag'], os.path.relpath(b['pkg'], views))
    return out


def panda_commit():
    with open(PANDA_SOURCE) as fh:
        m = re.search(r'Commit: `([0-9a-f]{40})`', fh.read())
    return m.group(1) if m else None


def robot_model(arm, manifest):
    """(yourdfpy URDF of the robot with its meshes, note) or (None, why not)."""
    import yourdfpy
    logging.getLogger('yourdfpy').setLevel(logging.ERROR)
    urdf = os.path.join(D.REPO, manifest['robot_urdf']['path'])
    if arm == 'yam':
        have = set(f for f in os.listdir(YAM_MESHES) if f.endswith('.stl')) if os.path.isdir(YAM_MESHES) else set()

        def handler(fname):
            return os.path.join(YAM_MESHES, os.path.basename(fname))
        u = yourdfpy.URDF.load(urdf, build_scene_graph=True, load_meshes=True, filename_handler=handler)
        return u, ('robot: %s with the YAM meshes of checker/common/robot_models/yam (%s; the gripper and '
                   'fingertips have none there)' % (manifest['robot_urdf']['path'], ', '.join(sorted(have))))
    if arm == 'franka_panda':
        commit = panda_commit()
        if not commit:
            return None, 'robot: no commit in %s' % os.path.relpath(PANDA_SOURCE, D.REPO)
        os.environ['ROBOT_DESCRIPTION_COMMIT'] = commit
        from robot_descriptions import panda_description as pd     # clones into the cache on first use
        sha = sha256_of(pd.URDF_PATH)
        u = yourdfpy.URDF.load(pd.URDF_PATH, build_scene_graph=True, load_meshes=True,
                               filename_handler=functools.partial(yourdfpy.filename_handler_magic,
                                                                  dir=os.path.dirname(pd.URDF_PATH)))
        same = sha == manifest['robot_urdf']['sha256']
        return u, ('robot: example-robot-data at %s through robot_descriptions (cache %s); its URDF is %s the '
                   'vendored %s' % (commit[:12], os.path.dirname(pd.REPOSITORY_PATH).replace(os.path.expanduser('~'), '~'),
                                    'byte for byte' if same else 'NOT', manifest['robot_urdf']['path']))
    return None, 'robot: no meshes for %s in this round (YAM and Panda only): the device alone' % arm


def sha256_of(path):
    import hashlib
    with open(path, 'rb') as fh:
        return hashlib.sha256(fh.read()).hexdigest()


class App(object):
    def __init__(self, server, views):
        self.server = server
        self.builds = find_builds(views)
        if not self.builds:
            raise SystemExit('no device URDF package under %s: build one first (python -m exosolid <dump> --out ...)'
                             % views)
        self.lock = threading.RLock()
        self.dev = self.rob = None
        self.handles = []
        self.sliders = {}
        self.quiet = False
        self.exact = None
        self.offset, self.offset_dir = 0.0, np.array([0.0, 1.0, 0.0])
        server.scene.set_up_direction('+z')
        self.dev_root = server.scene.add_frame('/device', show_axes=False)
        self.rob_root = server.scene.add_frame('/robot', show_axes=False)
        arms = sorted(set(b['arm'] for b in self.builds))
        self.arm = server.gui.add_dropdown('arm', arms, initial_value=arms[0])
        self.version = server.gui.add_dropdown('generator version', self.tags(arms[0]))
        self.show_robot = server.gui.add_checkbox('show the robot', True)
        self.overlay = server.gui.add_checkbox('robot overlaid (off: beside)', False)
        self.notes = server.gui.add_markdown('')
        self.arm.on_update(lambda _e: None if self.quiet else self.on_arm())
        self.version.on_update(lambda _e: None if self.quiet else self.load(self.arm.value, self.version.value))
        self.show_robot.on_update(lambda _e: self.place_robot())
        self.overlay.on_update(lambda _e: self.frame_camera() if self.dev is not None else None)

    def tags(self, arm):
        return sorted(b['label'] for b in self.builds if b['arm'] == arm)

    def on_arm(self):
        tags = self.tags(self.arm.value)
        self.select(self.arm.value, tags[-1])
        self.load(self.arm.value, tags[-1])

    def select(self, arm, tag):
        """Set the two dropdowns without loading."""
        self.quiet = True
        try:
            self.arm.value = arm
            self.version.options = self.tags(arm)
            self.version.value = tag
        finally:
            self.quiet = False

    def place_robot(self):
        if self.rob is None:
            return
        self.rob.show_visual = bool(self.show_robot.value)
        self.rob_root.position = (0.0, 0.0, 0.0) if self.overlay.value else tuple(self.offset * self.offset_dir)

    def load(self, arm, tag):
        import yourdfpy
        from viser.extras import ViserUrdf
        logging.getLogger('yourdfpy').setLevel(logging.ERROR)
        with self.lock:
            b = [x for x in self.builds if x['arm'] == arm and x['label'] == tag][0]
            m = b['manifest']
            for h in self.handles:
                h.remove()
            self.handles, self.sliders, self.exact = [], {}, None
            for v in (self.dev, self.rob):
                if v is not None:
                    v.remove()
            self.dev = self.rob = None
            self.build = b
            notes = ['**%s %s**: %s' % (tag, arm, m['urdf'])]
            if b['report']:
                with open(b['report']) as fh:
                    notes.append('build: %s' % json.load(fh).get('result'))
            notes.append('dump status: %s' % m['dump']['status'])
            for g in m.get('disconnected') or []:
                notes.append('**DISCONNECTED**: %s (%s) is not built: modules %s on are drawn at their planned '
                             'frames with no link holding them' % (g['missing'], g['state'], g['between'][1]))
            om = [r['part'] for r in m.get('omitted') or [] if r.get('state') != 'NOT_IN_PLAN']
            if om:
                notes.append('not drawn: %s' % ', '.join(om))
            urdf = yourdfpy.URDF.load(os.path.join(b['pkg'], m['urdf']), build_scene_graph=True, load_meshes=True)
            self.dev, self.dev_urdf = ViserUrdf(self.server, urdf, root_node_name='/device'), urdf
            self.bounds = urdf.scene.bounds
            lo, hi = self.bounds
            self.offset = float(np.max(hi - lo)) + 0.15
            try:
                robot, note = robot_model(arm, m)
            except Exception as e:
                robot, note = None, 'robot: could not be loaded (%s: %s): the device alone' % (type(e).__name__, e)
            notes.append(note)
            if robot is not None:
                self.rob = ViserUrdf(self.server, robot, root_node_name='/robot', mesh_color_override=ROBOT_RGBA)
                notes.append('robot and device share the joint names: one slider moves both. The overlay is for '
                             'the eye: the device sits on the robot\'s own axes, so they overlap by construction; '
                             'this is no collision check.')
                self.place_robot()
            ref = m['poses']['reference_deg']
            folder = self.server.gui.add_folder('joints (deg; each says what bounds it)')
            self.handles.append(folder)
            with folder:
                for j in m['joints']:
                    if 'limit_is' not in j:                  # a package written before EXO-876
                        j = dict(j, limit_deg=j.get('device_window_deg'), limit_from=j.get('window_from'),
                                 limit_is='a stop window (a package written before EXO-876: rebuild it)')
                    lo_d, hi_d = j['limit_deg'] if j['limit_deg'] else (-180.0, 180.0)
                    s = self.server.gui.add_slider(
                        '%s (%s), %s' % (j['name'], j['label'], BOUND_LABEL.get(j['limit_is'], j['limit_is'])),
                        min=float(lo_d), max=float(hi_d), step=0.1, initial_value=min(max(0.0, lo_d), hi_d),
                        marks=((float(lo_d), '%.4g' % (round(lo_d, 6) + 0.0)), (float(hi_d), '%.4g' % (round(hi_d, 6) + 0.0))),
                        hint='%s: %s' % (j['limit_is'], j['limit_from']))
                    s.on_update(self.on_slider)
                    self.sliders[j['name']] = (s, lo_d, hi_d)
            poses = self.server.gui.add_folder('poses')
            self.handles.append(poses)
            ref_what = ('the dump\'s reference pose' if m['poses']['reference_from'] == 'planner_reference_pose_deg'
                        else 'q = 0 (the dump records no reference pose)')
            with poses:
                btn = self.server.gui.add_button('reference pose (%s)' % m['poses']['reference_from'][:40])
                btn.on_click(lambda _e, q=ref: self.set_pose(q, ref_what))
                for w in m['poses'].get('witnesses') or []:
                    btn = self.server.gui.add_button(w['key'][:60])
                    btn.on_click(lambda _e, w=w: self.set_pose(w['pose_deg'], '%s (%s)' % (w['key'], w['source'])))
            self.base_notes = notes
            self.set_pose(ref, ref_what)                 # the start pose drawn exactly, never a clamped zero
            self.frame_camera()

    def frame_camera(self):
        """A three-quarter view from the side the arm bends to: the camera looks along the normal of
        the plane the device's joint origins span at the drawn pose (their least principal
        direction, numpy), raised 25 deg, the robot set beside along the other horizontal
        direction, so device and robot show the same pose (EXO-876: the old camera looked along
        the plane the arm bends in)."""
        lo, hi = self.bounds
        pts = self.joint_origins()
        n = np.array([1.0, 0.0, 0.0])
        if len(pts) >= 3:
            c0 = pts - pts.mean(axis=0)
            n = np.linalg.svd(c0, full_matrices=False)[2][-1]
        n[2] = 0.0
        n = n / np.linalg.norm(n) if np.linalg.norm(n) > 1e-9 else np.array([1.0, 0.0, 0.0])
        side = np.cross([0.0, 0.0, 1.0], n)
        self.offset_dir = side
        self.place_robot()
        lo, hi = np.array(lo, float), np.array(hi, float)
        size = float(np.max(hi - lo))
        c = 0.5 * (lo + hi)
        if self.rob is not None and not self.overlay.value:
            c = c + 0.5 * self.offset * side
            size += self.offset
        view = math.cos(math.radians(25.0)) * n + math.sin(math.radians(25.0)) * np.array([0.0, 0.0, 1.0])
        pos = tuple(c + 1.05 * size * view)
        self.server.initial_camera.position = pos
        self.server.initial_camera.look_at = tuple(c)
        self.server.initial_camera.up = (0.0, 0.0, 1.0)
        for client in self.server.get_clients().values():
            client.camera.position = pos
            client.camera.look_at = tuple(c)
            client.camera.up_direction = (0.0, 0.0, 1.0)

    def joint_origins(self):
        """The device's joint frame origins in world (m) at the pose drawn, from yourdfpy."""
        u = self.dev_urdf
        return np.array([u.get_transform(j.child)[:3, 3] for j in u.robot.joints])

    def on_slider(self, _e):
        if self.quiet:
            return
        self.exact = None
        self.pose_note = 'pose: from the sliders'
        self.apply()

    def set_pose(self, q_by_name, what):
        """Draw a recorded pose exactly; the sliders show it clamped to their ranges."""
        with self.lock:
            out = []
            self.quiet = True
            try:
                for n, (s, lo, hi) in self.sliders.items():
                    v = float(q_by_name.get(n, 0.0))
                    if not (lo - 1e-9 <= v <= hi + 1e-9):
                        out.append('%s %.4g outside %.4g .. %.4g' % (n, v, lo, hi))
                    s.value = min(max(v, lo), hi)
            finally:
                self.quiet = False
            self.exact = dict((n, float(q_by_name.get(n, 0.0))) for n in self.sliders)
            self.pose_note = 'pose: %s%s' % (what, ('; drawn exactly, the sliders clamp: %s' % ', '.join(out)) if out else '')
            self.apply()

    def q_deg(self):
        if self.exact is not None:
            return dict(self.exact)
        return dict((n, float(s.value)) for n, (s, _lo, _hi) in self.sliders.items())

    def apply(self):
        """Both models at the same joint angles, by name (the conversion to radians is here)."""
        with self.lock:
            q = self.q_deg()
            if self.dev is not None:
                self.dev.update_cfg(np.array([math.radians(q.get(n, 0.0)) for n in self.dev.get_actuated_joint_names()]))
            if self.rob is not None:
                self.rob.update_cfg(np.array([math.radians(q.get(n, 0.0)) for n in self.rob.get_actuated_joint_names()]))
            self.notes.content = '\n\n'.join(self.base_notes + [self.pose_note + ': ' + ', '.join(
                '%s %.4g' % kv for kv in q.items())])


def address_line(host, server, asked, tag, arm):
    """The address the server actually bound: viser moves to the next free port when the one
    asked for is busy (EXO-876: the requested port was printed while another arm showed there)."""
    port = server.get_port()
    return 'joint sliders on http://%s:%d (%s %s)%s; Ctrl-C to stop' % (
        host, port, tag, arm, '' if port == asked else ' (port %d was busy)' % asked)


def main(argv=None):
    ap = argparse.ArgumentParser(prog='python -m exosolid.sliders', description=__doc__.split('\n')[0])
    ap.add_argument('--views', default=os.path.join(HERE, 'views'), help='where the builds are (default solids/views)')
    ap.add_argument('--port', type=int, default=8080)
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--arm', default=None)
    ap.add_argument('--version', default=None, help='the generator tag, e.g. gen-v3')
    ap.add_argument('--pose', default=None, help='start pose: "A2=30,joint4=-40" (labels or joint names, deg)')
    ap.add_argument('--overlay', action='store_true', help='start with the robot overlaid on the device')
    a = ap.parse_args(argv)
    import viser
    server = viser.ViserServer(host=a.host, port=a.port, verbose=False)
    app = App(server, a.views)
    arm = a.arm or app.arm.value
    tags = app.tags(arm)
    if not tags:
        raise SystemExit('no build of %s under %s' % (arm, a.views))
    if a.version:
        match = [t for t in tags if t == a.version or t.split(' ')[0] == a.version]
        if not match:
            raise SystemExit('no %s build of %s under %s (have %s)' % (a.version, arm, a.views, tags))
        tag = match[0]
    else:
        tag = tags[-1]
    app.select(arm, tag)
    app.quiet = True
    app.overlay.value = bool(a.overlay)
    app.quiet = False
    app.load(arm, tag)
    if a.pose:
        m = app.build['manifest']
        labels = [j['label'] for j in m['joints']]
        names = dict((j['label'], j['name']) for j in m['joints'])
        q = dict(app.q_deg())
        q.update(dict((names[k], v) for k, v in K.parse_pose(a.pose, labels, names).items()))
        app.set_pose(q, 'given on the command line')
    print(address_line(a.host, server, a.port, tag, arm), flush=True)
    try:
        threading.Event().wait()
    except KeyboardInterrupt:
        pass
    server.stop()
    return 0


if __name__ == '__main__':
    sys.exit(main())
