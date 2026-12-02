"""Reading an `exo-plan-dump/1` (tools/plan_dump.py is the authority on the format), and the
preflight that runs before any solid is built (EXO-713): a dump the builder cannot read ends
in one line that says why, never in a traceback or a crash of the kernel."""
import hashlib
import json
import math
import os

FORMAT = 'exo-plan-dump/1'
UNITS = 'mm and deg unless a key says _rad, _m or _s'
STATUSES = ('complete', 'partial', 'running', 'crash', 'no_plan')
NOTHING_TO_BUILD = ('running', 'crash', 'no_plan')
REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
FRAME_TOL = 1e-6              # a frame is a proper rotation within this (the dumps: ~1e-11)
JOIN_TOL_MM = 1e-6            # consecutive centre line segments meet within this


class DumpError(ValueError):
    pass


def load(path):
    """The dump as a dict, or DumpError with one line."""
    try:
        with open(path) as fh:
            d = json.load(fh)
    except OSError as e:
        raise DumpError('%s: cannot read: %s' % (path, e.strerror or e))
    except ValueError as e:
        raise DumpError('%s: not JSON (%s)' % (path, str(e).split('\n')[0]))
    if not isinstance(d, dict):
        raise DumpError('%s: not a JSON object' % path)
    if d.get('format') != FORMAT:
        raise DumpError('%s: format %r, expected %r' % (path, d.get('format'), FORMAT))
    d['_path'] = os.path.abspath(path)
    return d


def dump_ref(path):
    """How reports name a dump: its path in the repository, else its file name."""
    full = os.path.abspath(path)
    return os.path.relpath(full, REPO) if full.startswith(REPO + os.sep) else os.path.basename(full)


def tag(d):
    return (d.get('planner') or {}).get('tag') or '?'


def prefix_guess(path):
    """'<tag>__<arm>' of a file `load` refused, when it is still a JSON object that names both
    (a wrong format, say); else None."""
    try:
        with open(path) as fh:
            d = json.load(fh)
        if isinstance(d, dict) and isinstance(d.get('arm'), str) and isinstance((d.get('planner') or {}).get('tag'), str):
            return '%s__%s' % (d['planner']['tag'], d['arm'])
    except Exception:
        pass
    return None


def urdf_path(d):
    """The URDF the dump names (repo-relative), and whether its sha256 matches the dump's."""
    p = d.get('urdf')
    if not p:
        return None, None
    full = p if os.path.isabs(p) else os.path.join(REPO, p)
    if not os.path.isfile(full):
        return full, None
    with open(full, 'rb') as fh:
        sha = hashlib.sha256(fh.read()).hexdigest()
    return full, sha == d.get('urdf_sha256')


def modules(d):
    return d.get('modules') or []


def module_by_label(d):
    return dict((m['label'], m) for m in modules(d))


def frame_of(m):
    """(R, t) of a dump module."""
    return m['R'], m['t']


def reference_pose_deg(d):
    """The plan's reference pose {label: deg} and where it came from. gen-v2 and later record
    the planner's own (`planner_reference_pose_deg`); gen-v0 and gen-v1 dumps carry none, so
    their plan is drawn at q = 0, the pose its frames are given in."""
    ref = d.get('planner_reference_pose_deg')
    labels = [m['label'] for m in modules(d)]
    if ref:
        return dict((lab, float(ref.get(lab, 0.0))) for lab in labels), 'planner_reference_pose_deg'
    return dict((lab, 0.0) for lab in labels), 'none in the dump: q = 0 (the frames the plan is drawn at)'


def end_link(d):
    return d.get('end_link')


def tool_of(E):
    """The end link's tool box (gen-v3 records it as planner_tool), or None."""
    if not E:
        return None
    return E.get('planner_tool') or E.get('tool')


# ---------------- preflight ----------------

def _num(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool)


def non_finite(x, path=''):
    """Paths of every number in x that is not finite (NaN, inf), and of every bool or string
    where a number is wanted is NOT looked at here."""
    out = []
    if isinstance(x, float) and not math.isfinite(x):
        out.append(path or '.')
    elif isinstance(x, dict):
        for k, v in x.items():
            out += non_finite(v, '%s.%s' % (path, k) if path else str(k))
    elif isinstance(x, (list, tuple)):
        for i, v in enumerate(x):
            out += non_finite(v, '%s[%d]' % (path, i))
    return out


def vec3_problem(v, what):
    if not isinstance(v, (list, tuple)) or len(v) != 3 or not all(_num(a) and math.isfinite(a) for a in v):
        return '%s is not three finite numbers' % what
    return None


def rotation_problem(R, what):
    """None when R is a 3 x 3 proper rotation within FRAME_TOL, else why not."""
    if (not isinstance(R, (list, tuple)) or len(R) != 3
            or not all(isinstance(r, (list, tuple)) and len(r) == 3 for r in R)
            or not all(_num(a) and math.isfinite(a) for r in R for a in r)):
        return '%s is not a 3 x 3 matrix of finite numbers' % what
    for i in range(3):
        for j in range(3):
            dot = sum(R[k][i] * R[k][j] for k in range(3))
            if abs(dot - (1.0 if i == j else 0.0)) > FRAME_TOL:
                return '%s is not orthonormal (columns %d.%d = %.3g)' % (what, i, j, dot)
    det = (R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1]) - R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0])
           + R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]))
    if det < 0:
        return '%s is a reflection (det %.3g)' % (what, det)
    return None


MODULE_KEYS = ('pad_t', 'rotor_pad_t', 'fused_top', 'rotor_holes', 'inserts', 'actuator_box',
               'opening_margin', 'stator_z', 'stator_r', 'joint_stop', 'plate_z', 'module_profile')


def preflight(d, robot=None):
    """Problems of the whole dump that stop the build (DumpError, one line, every problem
    named). Run after `load`. A dump whose status says the planner did not finish
    (NOTHING_TO_BUILD) passes here; the caller reports it. `robot`: the robot URDF read by
    pinocchio (pose.Chain) to check the joint references against."""
    st = d.get('status')
    if st is None:
        raise DumpError('the dump has no status')
    if st not in STATUSES:
        raise DumpError('dump status %r is none of %s' % (st, list(STATUSES)))
    if d.get('units') != UNITS:
        raise DumpError('units %r: the builder reads %r' % (d.get('units'), UNITS))
    if st in NOTHING_TO_BUILD:
        return
    probs = []
    for k in ('arm', 'urdf', 'urdf_sha256'):
        if not isinstance(d.get(k), str) or not d.get(k):
            probs.append('no %r' % k)
    mods = d.get('modules')
    if not isinstance(mods, list) or not mods:
        probs.append('no modules')
        mods = []
    labels = []
    for i, m in enumerate(mods):
        if not isinstance(m, dict):
            probs.append('modules[%d] is not an object' % i)
            continue
        lab = m.get('label')
        if not isinstance(lab, str):
            probs.append('modules[%d] has no label' % i)
            continue
        if lab in labels:
            probs.append('module label %s twice' % lab)
        labels.append(lab)
        if not isinstance(m.get('joint'), str):
            probs.append('module %s has no joint name' % lab)
        elif robot is not None:
            if not robot.has(m['joint']):
                probs.append('module %s: joint %r is not a moving joint of the URDF' % (lab, m['joint']))
            elif not robot.is_revolute(m['joint']):
                probs.append('module %s: joint %r is %s, not revolute' % (lab, m['joint'],
                                                                         robot.joint(m['joint']).shortname()))
        for p in (rotation_problem(m.get('R'), 'module %s R' % lab), vec3_problem(m.get('t'), 'module %s t' % lab)):
            if p:
                probs.append(p)
        if m.get('axis_sign') not in (1, -1, 1.0, -1.0):
            probs.append('module %s: axis_sign %r is not +1 or -1' % (lab, m.get('axis_sign')))
        if not (_num(m.get('slide', 0.0)) and math.isfinite(m.get('slide', 0.0))):
            probs.append('module %s: slide is not a finite number' % lab)
    mod = d.get('module')
    if not isinstance(mod, dict):
        probs.append('no module block')
    else:
        miss = [k for k in MODULE_KEYS if k not in mod]
        if miss:
            probs.append('the module block has no %s' % ', '.join(miss))
        bad = non_finite(mod, 'module')
        if bad:
            probs.append('non-finite numbers at %s' % ', '.join(bad[:5]))
    for key in ('planner_reference_pose_deg', 'planner_stop_windows_deg'):
        v = d.get(key)
        if v is None:
            continue
        if not isinstance(v, dict):
            probs.append('%s is not an object' % key)
            continue
        for lab, a in v.items():
            if lab not in labels:
                probs.append('%s names %r, not a module' % (key, lab))
            vals = a if isinstance(a, (list, tuple)) else [a]
            if not vals or not all(_num(x) and math.isfinite(x) for x in vals):
                probs.append('%s[%s] = %r is not finite' % (key, lab, a))
    links = d.get('links')
    if links is not None and not isinstance(links, list):
        probs.append('links is not a list')
        links = []
    names = []
    for i, L in enumerate(links or []):
        if not isinstance(L, dict) or not isinstance(L.get('name'), str):
            probs.append('links[%d] has no name' % i)
            continue
        if L['name'] in names:
            probs.append('link %s twice' % L['name'])
        names.append(L['name'])
        if L.get('status') not in ('planned', 'refused'):
            probs.append('link %s: status %r is neither planned nor refused' % (L['name'], L.get('status')))
        for k in ('a', 'b'):
            if L.get(k) not in labels:
                probs.append('link %s: %s = %r is not a module' % (L['name'], k, L.get(k)))
    # the link records (planned or refused) chain every module once: a serial arm (Codex: an
    # empty link list built eight module parts and passed)
    nxt = dict((L.get('a'), L.get('b')) for L in links or [] if isinstance(L, dict))
    if len(labels) > 1:
        starts = [lab for lab in labels if lab not in nxt.values()]
        seen, cur = [], starts[0] if len(starts) == 1 else None
        while cur is not None and cur not in seen:
            seen.append(cur)
            cur = nxt.get(cur)
        if sorted(seen) != sorted(labels):
            probs.append('the link records (planned or refused) do not chain the modules %s' % labels)
    E = d.get('end_link')
    if E is not None:
        if not isinstance(E, dict) or E.get('a') not in labels:
            probs.append('end link: a = %r is not a module' % (E or {}).get('a'))
        elif E.get('status') not in ('planned', 'refused'):
            probs.append('end link: status %r is neither planned nor refused' % E.get('status'))
    if probs:
        raise DumpError('; '.join(probs))


def link_problems(d, L):
    """Why a PLANNED link cannot be built as the dump gives it (one line), or None. The build
    goes on without it and fails (a builder failure, not the planner's refusal)."""
    probs = []
    bad = non_finite(L)
    if bad:
        probs.append('non-finite numbers at %s' % ', '.join(bad[:4]))
    sec = L.get('section')
    if not isinstance(sec, dict) or not all(_num(sec.get(k)) and sec.get(k) > 0 for k in ('width', 'thickness')):
        probs.append('no section width and thickness')
    cl = L.get('centre_line')
    if not isinstance(cl, list) or not cl:
        probs.append('no centre line')
        cl = []
    for i, s in enumerate(cl):
        if not isinstance(s, dict) or s.get('type') not in ('line', 'arc'):
            probs.append('centre_line[%d] is neither a line nor an arc' % i)
            continue
        for k in ('p0', 'p1', 'n0', 'n1') + (('pm',) if s['type'] == 'arc' else ()):
            p = vec3_problem(s.get(k), 'centre_line[%d].%s' % (i, k))
            if p:
                probs.append(p)
    for i in range(len(cl) - 1):
        try:
            gap = math.sqrt(sum((cl[i]['p1'][k] - cl[i + 1]['p0'][k]) ** 2 for k in range(3)))
        except Exception:
            continue
        if gap > JOIN_TOL_MM:
            probs.append('the centre line has a %.3g mm gap after segment %d' % (gap, i))
    fa = L.get('frame_a') or {}
    for p in (rotation_problem(fa.get('R'), 'frame_a R'), vec3_problem(fa.get('t'), 'frame_a t')):
        if p:
            probs.append(p)
    pl = L.get('plate') or {}
    for p in (rotation_problem(pl.get('R'), 'plate R'), vec3_problem(pl.get('origin'), 'plate origin')):
        if p:
            probs.append(p)
    if not pl.get('outline') or not pl.get('z'):
        probs.append('no plate outline or z')
    pad = L.get('pad') or {}
    if not (_num(pad.get('r')) and pad.get('r') > 0):
        probs.append('no pad radius')
    return '; '.join(probs) if probs else None


def end_link_problems(d, E):
    probs = []
    bad = non_finite(E)
    if bad:
        probs.append('non-finite numbers at %s' % ', '.join(bad[:4]))
    fa = E.get('frame_a') or {}
    for p in (rotation_problem(fa.get('R'), 'frame_a R'), vec3_problem(fa.get('t'), 'frame_a t')):
        if p:
            probs.append(p)
    if not (_num((E.get('pad') or {}).get('r')) and E['pad']['r'] > 0):
        probs.append('no pad radius')
    mo = E.get('mount') or {}
    if not mo.get('outline_xy') or not mo.get('z'):
        probs.append('no mount outline or z')
    return '; '.join(probs) if probs else None


def module_order_problem(d, robot):
    """The modules must follow the URDF chain from the root (the pose model turns body k with
    joints 1..k in module order). None, or why not. The chain is pinocchio's: the moving
    joints that support the last module's joint."""
    labels = [m['label'] for m in modules(d)]
    names = [m['joint'] for m in modules(d)]
    if not names:
        return None
    mdl = robot.model
    chain = [mdl.names[j] for j in mdl.supports[mdl.getJointId(names[-1])]][1:]
    pos = []
    for lab, n in zip(labels, names):
        if n not in chain:
            return 'module %s (joint %s) is not on the URDF chain to %s' % (lab, n, names[-1])
        pos.append(chain.index(n))
    if pos != sorted(pos):
        return 'modules %s are not in URDF chain order (%s)' % (labels, ', '.join(n for n in chain if n in names))
    return None
