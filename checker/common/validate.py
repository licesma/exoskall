"""What the plan dump states, checked for what it must be before anything is measured from it.

The checker measures the plan's geometry; it can only do so when the numbers are numbers and
the frames are frames. This module says, for each value a measurement trusts, whether it is:
  * a finite number (`finite`: not a string, a bool, NaN or an infinity);
  * a proper rotation (`rotation_problem`: 3 x 3 finite, R R^T = I within ROTATION_TOL and
    det R = +1 within ROTATION_TOL: a matrix scaled by two, sheared or reflected is none);
  * a rigid frame (`frame_problem`: a proper rotation and a finite 3-vector origin);
  * an exact axis sign (`axis_sign_problem`: +1 or -1, nothing between).
`plan_problems(dump)` lists every such problem of the plan's geometry (module frames and signs,
planned links' frame_a and plate frames, the planned end link's frame_a), one (where, what)
each, so a rule can fail or report them by name. Nothing here raises on a malformed dump.

New in the checker (EXO-653; Codex EXO-645 and EXO-648 passed a determinant-eight frame, a
sheared rotation, axis_sign 1.5 and "NaN" dimensions).
"""
import math

ROTATION_TOL = 1e-6           # largest entry of R R^T - I, and |det R - 1|, for a rotation (rule 1
                              # used the same 1e-6 for the plate frame, EXO-636)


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
    """Every problem of the plan's frames and signs, [(where, what)]: each module's frame and
    axis_sign, each planned link's frame_a and plate frame, the planned end link's frame_a."""
    out = []
    for i, m in enumerate(dump.get('modules') or []):
        where = 'module %d (%s)' % (i + 1, m.get('label') if isinstance(m, dict) else None)
        out += [(where, p) for p in (frame_problem(m), axis_sign_problem(
            m.get('axis_sign') if isinstance(m, dict) else None)) if p]
    for L in dump.get('links') or []:
        if not isinstance(L, dict) or L.get('status') != 'planned':
            continue
        where = 'link %s' % L.get('name')
        if L.get('frame_a') is not None:
            p = frame_problem(L['frame_a'])
            if p:
                out.append((where + ' frame_a', p))
        p = frame_problem(L.get('plate'), origin='origin')
        if p:
            out.append((where + ' plate', p))
    E = dump.get('end_link')
    if isinstance(E, dict) and E.get('status') == 'planned':
        p = frame_problem(E.get('frame_a'))
        if p:
            out.append(('end link %s frame_a' % E.get('name'), p))
    return out
