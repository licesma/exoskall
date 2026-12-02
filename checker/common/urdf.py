"""The robot's URDF as a table of its joints and links (metres to millimetres), read with the
standard library's XML parser; posed by pinocchio (checker.common.kinematics).

`Urdf(path)` reads every <joint> and <link>:
  joints[name] = {'name', 'type', 'xyz' (mm), 'rpy' (rad), 'axis' (unit; (0, 0, 0) for a zero
  axis, (1, 0, 0) when absent, as the URDF default), 'lower', 'upper' (rad, or m for a
  prismatic joint; see below), 'parent', 'child', 'origin' (the <origin> as a rigid
  transform)}; limit_notes[name] = {'defaults' (the bounds the URDF left out, filled with the
  URDF default 0), 'problem' (None, or why the joint has no limits it should have)};
  parent_joint[child link] = joint name; links[name] = the <link> XML element (for collision
  geometry, read by checker.common.robot_collision).
The file is data: nothing in it is executed, no package path is resolved.

Limits (EXO-653). A revolute or prismatic joint's <limit> is required by the URDF format and its
`lower` and `upper` default to 0 when left out (the URDF specification; urdfdom does the
same), so each bound is read on its own: a revolute joint with only `upper` has the range
[0, upper], never "no limits" (Codex EXO-642: it read as continuous). A revolute or prismatic
joint without a <limit> element has `lower` and `upper` None and a `limit_problem`; a
continuous joint has None and None (no limits to pass). `joint_motion` names what the joint
does, so a rule can tell a turning joint from one it cannot judge (prismatic: metres, never
degrees).

Why the table is read here and not taken from pinocchio's model (EXO-885): urdfdom, the parser
inside pinocchio, refuses URDFs the checker must still read and judge (a revolute joint without
<limit>, a <limit> without effort), and its model keeps neither which bounds the file left out
nor the joints' URDF types; the table is what the rules and the corpus flags read. Forward
kinematics (`joint_frame`, `link_frame`) is pinocchio's, in checker.common.kinematics; the
methods here call it, so rule code written against scorer-3's `Urdf` runs unchanged.

Ported from scorer-3 (tools/score_arm.py at df7949b, class `Urdf`); EXO-653: bounds read one by
one with the URDF default, `limit_notes`, `joint_motion`.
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
        self.joints, self.parent_joint, self.limit_notes = {}, {}, {}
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
            jtype = j.get('type')
            lo, hi, defaults, problem = read_limits(jtype, j.find('limit'))
            name = j.get('name')
            child = j.find('child').get('link')
            self.joints[name] = {'name': name, 'type': jtype, 'xyz': xyz, 'rpy': rr,
                                 'axis': axis, 'lower': lo, 'upper': hi,
                                 'parent': j.find('parent').get('link'), 'child': child,
                                 'origin': (rpy(*rr), xyz)}
            self.limit_notes[name] = {'defaults': defaults, 'problem': problem}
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

    def link_frame(self, link, q):
        """See checker.common.kinematics.link_frame."""
        return kinematics.link_frame(self, link, q)


LIMIT_DEFAULT = 0.0           # a bound the URDF leaves out of <limit> (URDF specification)
LIMITED_TYPES = ('revolute', 'prismatic')   # the joint types whose <limit> bounds the motion

# What a joint does (`joint_motion`): the rules judge turning joints only.
REVOLUTE = 'revolute'                       # turns between two limits
CONTINUOUS = 'continuous'                   # turns without limits
REVOLUTE_WITHOUT_LIMITS = 'revolute without limits'   # a revolute joint with no <limit>
PRISMATIC = 'prismatic'                     # slides (metres): no rule judges it
TURNING = (REVOLUTE, CONTINUOUS)


def read_limits(jtype, lim):
    """(lower, upper, bounds defaulted, problem) of one joint's <limit> element: each bound on
    its own, LIMIT_DEFAULT when left out; (None, None, [], why) for a revolute or prismatic
    joint without <limit>; (None, None, [], None) for every other type."""
    if jtype not in LIMITED_TYPES:
        return None, None, [], None
    if lim is None:
        return None, None, [], 'a %s joint without <limit> (the URDF requires one)' % jtype
    defaults = [k for k in ('lower', 'upper') if lim.get(k) is None]
    lo = float(lim.get('lower')) if lim.get('lower') is not None else LIMIT_DEFAULT
    hi = float(lim.get('upper')) if lim.get('upper') is not None else LIMIT_DEFAULT
    return lo, hi, defaults, None


def joint_motion(j):
    """What a parsed joint does: REVOLUTE, CONTINUOUS, REVOLUTE_WITHOUT_LIMITS, PRISMATIC, or
    its URDF type ('fixed', 'floating', 'planar', or None)."""
    t = j.get('type')
    if t == 'revolute':
        return REVOLUTE if j.get('lower') is not None else REVOLUTE_WITHOUT_LIMITS
    if t in (CONTINUOUS, PRISMATIC):
        return t
    return t


def file_sha256(path):
    """sha256 hex digest of a file's bytes (the dump records the URDF's; scorer-3 compares them
    in `score` and `rederive_rule1`)."""
    with open(path, 'rb') as fh:
        return hashlib.sha256(fh.read()).hexdigest()
