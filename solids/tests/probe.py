"""Helpers shared by the tests: paths, point membership, an independent section reading, and
small synthetic dumps. Everything here is first principles (numpy, plane sections, point
classification), not the builder's own measuring code."""
import copy
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
FIX = os.path.join(HERE, 'fixtures')
sys.path.insert(0, os.path.join(HERE, '..'))

import numpy as np  # noqa: E402
from build123d import Vector  # noqa: E402

I3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]


def fixture(name):
    with open(os.path.join(FIX, name)) as fh:
        return json.load(fh)


def fixture_path(name):
    return os.path.join(FIX, name)


_TMP = []


def device(d, parts, inv):
    """The device URDF package of these parts in a temporary folder (removed at exit) and the
    device posed by pinocchio on it: (device, meshes, package, robot chain)."""
    import atexit
    import shutil
    import tempfile
    from exosolid import build as B
    if not _TMP:
        _TMP.append(tempfile.mkdtemp(prefix='exosolid_test_'))
        atexit.register(shutil.rmtree, _TMP[0], True)
    out = tempfile.mkdtemp(dir=_TMP[0])
    return B.device_of(d, parts, inv, out)


def inside(shape, p):
    """Is the world point p inside the solid (OpenCascade's point classifier)?"""
    return bool(shape.is_inside(Vector(*p)))


def local(F, p):
    """A point given in frame F = (R columns, t) in world."""
    R, t = F
    return [t[i] + R[i][0] * p[0] + R[i][1] * p[1] + R[i][2] * p[2] for i in range(3)]


def rodrigues(axis, ang, v):
    k = np.asarray(axis, float)
    k = k / np.linalg.norm(k)
    v = np.asarray(v, float)
    return v * math.cos(ang) + np.cross(k, v) * math.sin(ang) + k * (k @ v) * (1.0 - math.cos(ang))


def section_long_edge(shape, p, normal, reach=30.0):
    """The longest straight edge of the solid's plane section through p (normal `normal`)
    within `reach` of p: (length, unit direction). A W x T ribbon section's long edges are
    its width direction."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Section
    from OCP.gp import gp_Dir, gp_Pln, gp_Pnt
    from build123d import Shape
    sec = BRepAlgoAPI_Section(shape.wrapped, gp_Pln(gp_Pnt(*p), gp_Dir(*normal)))
    sec.Build()
    best = None
    for e in Shape.cast(sec.Shape()).edges():
        a, b = e.position_at(0), e.position_at(1)
        a, b = np.array([a.X, a.Y, a.Z]), np.array([b.X, b.Y, b.Z])
        if np.linalg.norm(0.5 * (a + b) - np.asarray(p)) > reach:
            continue
        L = np.linalg.norm(b - a)
        if best is None or L > best[0]:
            best = (L, (b - a) / L)
    return best


def line_angle_deg(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    c = abs(a @ b) / (np.linalg.norm(a) * np.linalg.norm(b))
    return math.degrees(math.acos(min(1.0, c)))


MODULE = {'pad_t': 8.0, 'rotor_pad_t': 8.0,
          'fused_top': {'disk_r': 18.0, 'disk_z': [-5.001, 0.0], 'journal_r': 15.05, 'journal_z': [-8.0, -5.001]},
          'rotor_holes': {'radius': 11.0, 'angles_deg': [0.0, 90.0, 180.0, 270.0], 'hole_r': 1.6, 'cbore_r': 3.1,
                          'seat_z': 6.0, 'bolt_l': 18.0},
          'inserts': {'radius': 19.25, 'angles_deg': [0.0, 180.0, 270.0], 'hole_r': 1.6},
          'actuator_box': {'x': [-10.0, 10.0], 'y': [-9.5, 24.5], 'z': [-36.5, -10.5]}, 'opening_margin': 0.1,
          'stator_z': [-24.5, -4.0], 'stator_r': 27.0, 'plate_z': [-32.5, -24.5],
          'joint_stop': {'lo_deg': 160.5, 'hi_deg': 175.5, 'r_in': 21.05, 'r_out': 27.0, 'z': [-4.0, -0.4]},
          'module_profile': [[-35.0, -24.501, 26.101], [-24.501, -0.4, 27.001], [-0.4, 0.0, 18.0]]}

URDF2 = """<robot name="t">
  <link name="base"/><link name="l1"/><link name="l2"/>
  <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/>
    <origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="1" velocity="1"/></joint>
  <joint name="j2" type="revolute"><parent link="l1"/><child link="l2"/>
    <origin xyz="0.2 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="1" velocity="1"/></joint>
</robot>"""


def end_link(R=None, t=None, a='A2', pad_z=(0.0, 8.0), mount_z=(8.0, 20.0), outline=None, holes=None,
             pin=None, index=None, tool=None):
    """A synthetic planned end link in module a's frame (R, t)."""
    R = R or I3
    t = t or [0.0, 0.0, 0.0]
    ring = outline or [(34.0 * math.cos(math.radians(k)), 34.0 * math.sin(math.radians(k))) for k in range(0, 360, 5)]
    E = {'name': 'end_%s' % a, 'a': a, 'status': 'planned', 'frame_a': {'R': R, 't': t},
         'pad': {'r': 34.0, 'z': list(pad_z)}, 'stop_block': None,
         'mount': {'outline_xy': ring, 'z': list(mount_z), 'holes': holes or [], 'pin': pin},
         'index': index}
    if tool:
        E['planner_tool'] = tool
    return E


def two_module_dump(tmpdir, end=None):
    """A synthetic two-joint arm: module A1 at the URDF's j1 (origin), A2 at j2 (200 mm along
    x), both z up; no links; an optional end link on A2. Writes the URDF into tmpdir."""
    import hashlib
    up = os.path.join(tmpdir, 't.urdf')
    with open(up, 'w') as fh:
        fh.write(URDF2)
    sha = hashlib.sha256(URDF2.encode()).hexdigest()
    d = {'format': 'exo-plan-dump/1', 'status': 'complete', 'units': 'mm and deg unless a key says _rad, _m or _s',
         'arm': 'synthetic', 'urdf': up, 'urdf_sha256': sha, 'planner': {'tag': 'gen-v3'},
         'module': copy.deepcopy(MODULE),
         'modules': [{'label': 'A1', 'joint': 'j1', 'R': I3, 't': [0.0, 0.0, 0.0], 'axis_sign': 1, 'slide': 0.0},
                     {'label': 'A2', 'joint': 'j2', 'R': I3, 't': [200.0, 0.0, 0.0], 'axis_sign': 1, 'slide': 0.0}],
         'links': [], 'end_link': end}
    return d
