"""The robot's URDF, parsed by the checker's own reader (metres to millimetres).

`Urdf(path)` reads every <joint> and <link>:
  joints[name] = {'name', 'type', 'xyz' (mm), 'rpy' (rad), 'axis' (unit; (0, 0, 0) for a zero
  axis, (1, 0, 0) when absent, as the URDF default), 'lower', 'upper' (rad or m; None unless a
  revolute or prismatic joint has both), 'parent', 'child', 'origin' (the <origin> as a rigid
  transform)};
  parent_joint[child link] = joint name; links[name] = the <link> XML element (for collision
  geometry, read by checker.common.robot_collision).
The file is data: nothing in it is executed, no package path is resolved.

Forward kinematics (`joint_frame`, `link_frame`, `motion`) is in checker.common.kinematics; the
methods here call it, so rule code written against scorer-3's `Urdf` runs unchanged.

Ported unchanged from scorer-3 (tools/score_arm.py at df7949b, class `Urdf`).
"""
import hashlib
import xml.etree.ElementTree as ET

from . import kinematics
from .transforms import norm, rpy, unit


class Urdf(object):
    """A parsed URDF (see the module docstring). Source: score_arm.Urdf."""

    def __init__(self, path):
        self.path = path
        root = ET.parse(path).getroot()
        self.joints, self.parent_joint = {}, {}
        for j in root.findall('joint'):
            o = j.find('origin')
            xyz, rr = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
            if o is not None:
                if o.get('xyz'):
                    xyz = tuple(float(v) * 1000.0 for v in o.get('xyz').split())
                if o.get('rpy'):
                    rr = tuple(float(v) for v in o.get('rpy').split())
            ax = j.find('axis')
            axis = (1.0, 0.0, 0.0)
            if ax is not None and ax.get('xyz'):
                v = tuple(float(x) for x in ax.get('xyz').split())
                axis = unit(v) if norm(v) > 1e-12 else (0.0, 0.0, 0.0)   # fixed joints
            lim = j.find('limit')
            lo = hi = None
            jtype = j.get('type')
            if jtype in ('revolute', 'prismatic') and lim is not None \
                    and lim.get('lower') is not None and lim.get('upper') is not None:
                lo, hi = float(lim.get('lower')), float(lim.get('upper'))
            name = j.get('name')
            child = j.find('child').get('link')
            self.joints[name] = {'name': name, 'type': jtype, 'xyz': xyz, 'rpy': rr,
                                 'axis': axis, 'lower': lo, 'upper': hi,
                                 'parent': j.find('parent').get('link'), 'child': child,
                                 'origin': (rpy(*rr), xyz)}
            self.parent_joint[child] = name
        self.links = dict((l.get('name'), l) for l in root.findall('link'))

    def chain(self, link):
        """Joint names from the root down to `link`. Source: score_arm.Urdf.chain."""
        out = []
        while link in self.parent_joint:
            jn = self.parent_joint[link]
            out.append(jn)
            link = self.joints[jn]['parent']
        out.reverse()
        return out

    def joint_frame(self, name, q):
        """See checker.common.kinematics.joint_frame."""
        return kinematics.joint_frame(self, name, q)

    def motion(self, jn, v):
        """See checker.common.kinematics.motion (by joint name)."""
        return kinematics.motion(self.joints[jn], v)

    def link_frame(self, link, q):
        """See checker.common.kinematics.link_frame."""
        return kinematics.link_frame(self, link, q)


def file_sha256(path):
    """sha256 hex digest of a file's bytes (the dump records the URDF's; scorer-3 compares them
    in `score` and `rederive_rule1`)."""
    with open(path, 'rb') as fh:
        return hashlib.sha256(fh.read()).hexdigest()
