"""What the plan dump states, checked for what it must be before anything is measured from it.

The checker measures the plan's geometry; it can only do so when the numbers are numbers and
the frames are frames. This module says, for each value a measurement trusts, whether it is:
  * a finite number (`finite`: not a string, a bool, NaN or an infinity);
  * a proper rotation (`rotation_problem`: 3 x 3 finite, R R^T = I within ROTATION_TOL and
    det R = +1 within ROTATION_TOL: a matrix scaled by two, sheared or reflected is none);
  * a rigid frame (`frame_problem`: a proper rotation and a finite 3-vector origin);
  * an exact axis sign (`axis_sign_problem`: +1 or -1, nothing between).
`plan_problems(dump)` lists every such problem of the plan's geometry (module frames and signs,
each module's own joint stop, planned links' frame_a and plate frames, the planned end link's
frame_a), one `Problem` each, so a rule can fail or report them by name. Nothing here raises
on a malformed dump.

A `Problem` is the pair (where, what) it always was (a sentence for a reader; it still unpacks
as two values), with its parts as fields a rule can select on without reading the sentence
(EXO-761: rule 1 matched the sentences with a regex): `record` (DUMP, MODULE, LINK, END_LINK),
`name` (the module's 1-based number and label, a link's name; None for the dump), `field`
(the field of that record, dotted for a nested one: 'frame_a', 'plate', 'section.width',
'centre_line.3.n1', 'joint_stop'; None when the whole record is unreadable) and `kind`
(MISSING, INVALID, UNREADABLE).

New in the checker (EXO-653; Codex EXO-645 and EXO-648 passed a determinant-eight frame, a
sheared rotation, axis_sign 1.5 and "NaN" dimensions).
"""
import math

from .module import module_joint_stops

ROTATION_TOL = 1e-6          # largest entry of R R^T - I, and |det R - 1|, for a rotation (rule 1
                              # used the same 1e-6 for the plate frame, EXO-636)
# "Same direction", in radians, two values only (EXO-845: there were four, in rad and deg):
SAME_DIRECTION_TOL_RAD = 1e-6   # one direction is another (rule 2a's module axis against the
                              # URDF joint axis, 2c's mount face against the robot's flange, a
                              # link's frame_a on one of its rotor's positions): the planner
                              # places them in double precision (stored: 2.1e-8 rad at most);
                              # 1e-6 rad moves a point 1 m out by 1 micrometre
PLACED_ON_TOL_RAD = math.radians(1.0)   # a plate READ as under a module (its normal along the
                              # module axis), so it is measured there; how well it sits is judged
                              # by rule 1's plate seat (0.1 mm at the inserts, about 0.3 deg):
                              # stored plates lie up to 2.04e-4 rad off, and a tighter value would
                              # call a seated plate tilted 0.1 deg "under no module"

# What a Problem is about (`record`) and what is wrong (`kind`):
DUMP, MODULE, LINK, END_LINK = 'dump', 'module', 'link', 'end_link'
MISSING = 'missing'           # the dump lacks the field
INVALID = 'invalid'           # the field is there and is not what it must be
UNREADABLE = 'unreadable'     # the model could not read the record at all


class Problem(tuple):
    """One named problem of a plan: the pair (where, what), with `record`, `name`, `field` and
    `kind` (module docstring). Equal to the plain pair (where, what)."""

    def __new__(cls, where, what, record, name=None, field=None, kind=INVALID):
        self = tuple.__new__(cls, (where, what))
        self.record, self.name, self.field, self.kind = record, name, field, kind
        return self

    def __getnewargs__(self):                    # copy and pickle rebuild it whole
        return (self[0], self[1], self.record, self.name, self.field, self.kind)

    @property
    def where(self):
        return self[0]

    @property
    def what(self):
        return self[1]

    def __repr__(self):
        return 'Problem(%r, %r, record=%r, name=%r, field=%r, kind=%r)' % (
            self[0], self[1], self.record, self.name, self.field, self.kind)


def finite(v):
    """v as a float when it is a finite number (not a bool or a string), else None."""
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return None
    v = float(v)
    return v if math.isfinite(v) else None


def vector_problem(v, n=3):
    """None when v is a list of n finite numbers, else what is wrong."""
    if not isinstance(v, (list, tuple)) or len(v) != n:
        return 'not %d numbers' % n
    if any(finite(x) is None for x in v):
        return 'not finite numbers'
    return None


def rotation_errors(R):
    """(orthonormality error, determinant) of a 3 x 3 matrix given by rows of finite numbers:
    the largest entry of R R^T - I, and det R."""
    R = [[float(v) for v in row] for row in R]
    err = max(abs(sum(R[i][k] * R[j][k] for k in range(3)) - (1.0 if i == j else 0.0))
              for i in range(3) for j in range(3))
    det = (R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1])
           - R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0])
           + R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]))
    return err, det


def rotation_problem(R):
    """None when R (rows) is a proper rotation within ROTATION_TOL, else what is wrong."""
    if not isinstance(R, (list, tuple)) or len(R) != 3 or any(vector_problem(r) for r in R):
        return 'not a 3 x 3 matrix of finite numbers'
    err, det = rotation_errors(R)
    if err > ROTATION_TOL:
        return 'not orthonormal (R R^T - I up to %.3g)' % err
    if abs(det - 1.0) > ROTATION_TOL:
        return 'determinant %.6g, not +1' % det
    return None


def frame_problem(rec, origin='t'):
    """None when the record {'R': rows, origin: 3} is a rigid frame, else what is wrong."""
    if not isinstance(rec, dict):
        return 'no frame record'
    bad = rotation_problem(rec.get('R'))
    if bad:
        return 'R ' + bad
    bad = vector_problem(rec.get(origin))
    return None if bad is None else '%s %s' % (origin, bad)


def axis_sign_problem(v):
    """None when the declared axis sign is exactly +1 or -1, else what it is."""
    f = finite(v)
    if f is None or f not in (1.0, -1.0):
        return 'axis_sign %r is not +1 or -1' % (v,)
    return None


def plan_problems(dump):
    """Every problem of the plan's frames, signs and module joint stops, [Problem]: each
    module's frame, axis_sign and own joint stop (checker.common.module.module_joint_stop: a
    module without one has the documented block; its buttress, EXO-965), each planned link's
    frame_a and plate frame, the planned end link's frame_a, and every stop block's support on
    its pad (checker.common.stops.pad_ear, field 'stop_block.pad_ear'), and an end link's second
    body against what it draws (checker.common.mount.cup_problems, field
    'mount.second_body')."""
    from . import mount                     # mount and stops import this module
    from .stops import pad_ear
    out = []
    mods = dump.get('modules') or []
    stops = module_joint_stops(mods)
    for i, m in enumerate(mods):
        name = '%d (%s)' % (i + 1, m.get('label') if isinstance(m, dict) else None)
        where = 'module ' + name
        p = frame_problem(m)
        if p:
            out.append(Problem(where, p, MODULE, name, 'R' if p.startswith('R ') or p ==
                               'no frame record' else 't'))
        p = axis_sign_problem(m.get('axis_sign') if isinstance(m, dict) else None)
        if p:
            out.append(Problem(where, p, MODULE, name, 'axis_sign'))
        if isinstance(m, dict):
            _js, _source, p = stops[i]
            if p:
                out.append(Problem(where + ' joint_stop', p, MODULE, name, 'joint_stop'))
    for L in dump.get('links') or []:
        if not isinstance(L, dict) or L.get('status') != 'planned':
            continue
        where = 'link %s' % L.get('name')
        if L.get('frame_a') is not None:
            p = frame_problem(L['frame_a'])
            if p:
                out.append(Problem(where + ' frame_a', p, LINK, L.get('name'), 'frame_a'))
        p = frame_problem(L.get('plate'), origin='origin')
        if p:
            out.append(Problem(where + ' plate', p, LINK, L.get('name'), 'plate'))
        p = pad_ear(L)[1]
        if p:
            out.append(Problem(where + ' stop_block', p, LINK, L.get('name'),
                               'stop_block.pad_ear'))
    E = dump.get('end_link')
    if isinstance(E, dict) and E.get('status') == 'planned':
        p = frame_problem(E.get('frame_a'))
        if p:
            out.append(Problem('end link %s frame_a' % E.get('name'), p, END_LINK,
                               E.get('name'), 'frame_a'))
        p = pad_ear(E)[1]
        if p:
            out.append(Problem('end link %s stop_block' % E.get('name'), p, END_LINK,
                               E.get('name'), 'stop_block.pad_ear'))
        cp, problems = mount.cup(E)
        problems = problems + (mount.cup_problems(E, cp) if cp else [])
        for p in problems:
            out.append(Problem('end link %s second body' % E.get('name'), p, END_LINK,
                               E.get('name'), 'mount.second_body'))
    return out
