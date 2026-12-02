"""EXO-527: joint and axis-pair statistics for the static arm corpus in arms/.

    python3 tools/corpus_stats.py                    # one table per arm + the corpus summary
    python3 tools/corpus_stats.py --summary          # the summary only
    python3 tools/corpus_stats.py --write-md         # also (re)write arms/corpus_stats.md
    python3 tools/corpus_stats.py --check            # sanity check every URDF and the index,
                                                     # the flange fields and tool_interface
    python3 tools/corpus_stats.py --arm ur5e         # one arm
    python3 tools/corpus_stats.py --probe F.urdf     # list every joint of any URDF

Standard library only, its own URDF parser and its own forward kinematics; nothing is
imported from fusion_scripts/ (this is an independent view of the corpus, not the generator).

What it computes, for each arm in arms/corpus.json:
  - forward kinematics at the zero pose (every joint at 0) from the index's base link to its
    tip link: each arm joint's origin p and unit axis u in the base frame (URDF rpy is
    R = Rz(yaw) Ry(pitch) Rx(roll); a joint frame at q = 0 is its child link frame);
  - for every consecutive pair of arm joints (i, j):
      angle   the angle between u_i and u_j, 0..180 deg (signed axes, as the URDF has them);
      dist    the distance between the two axis LINES (the common normal length, DH 'a');
      along_i, along_j   where the common normal meets each axis, measured from that joint's
              origin along its own axis (DH 'd' like); for parallel axes the common normal is
              not unique, so along_i = 0 and along_j = the offset of joint j's origin from it,
              and gap = |(p_j - p_i) . u_i| is the offset between the two origins along the
              common direction;
      class   'square'    the axes are within 0.01 rad of 90 deg (any distance),
              'parallel'  within 0.01 rad of 0 or 180 deg and dist >= 1 mm,
              'coaxial'   within 0.01 rad of 0 or 180 deg and dist < 1 mm,
              'int-obl'   intersecting oblique: neither of the above and dist < 1 mm,
              'skew-obl'  skew oblique: neither of the above and dist >= 1 mm,
              'prismatic' either joint is prismatic (a prismatic axis is a direction, not a
                          line, so only the angle is meaningful).
  - spacing indicators against the CURRENT joint module (.knuth/docs/exo-joint.md: stator
    outer radius 27 mm; along its axis the module spans the stator underside z -24.5 to the
    rotor pad outer face z +8.0 = 32.5 mm, and the XL330's back sticks out a further 12 mm to
    z -36.5, 44.5 mm overall). These are GEOMETRIC INDICATORS AT THE ZERO POSE, NOT A VERDICT:
    the planner can slide a module along its axis, so only the planner can say whether a pair
    is really unbuildable.
      (a) PAR<56   parallel pairs whose axis lines are closer than 2 x 27 + 2 = 56 mm;
      (b) D<27     any revolute pair whose axis lines pass within 27 mm of each other
                   (includes the coaxial and intersecting ones);
      (c) INT      intersecting pairs (square or oblique, dist < 1 mm): the two modules
                   must be slid apart along their axes; along_i / along_j say where the
                   common point sits from each joint origin;
      (d) COAX     coaxial or near coaxial pairs (parallel, dist < 27 mm, so the two module
                   footprints overlap seen along the axis): the gap along the axis between
                   the two joint origins, and GAP<32.5 when it is shorter than one module.
                   URDF joint origins along an axis are a modelling choice, so this gap is
                   only as good as where the URDF author put them.
  - per joint flags: '>330' a limited revolute joint whose range exceeds 330 deg (one module
    stop caps a joint at 330 deg), 'cont' continuous (no limits at all), 'prism' prismatic,
    'mimic', 'no0' the limit range excludes q = 0.
"""
import argparse
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
INDEX = os.path.join(REPO, 'arms', 'corpus.json')
STATS_MD = os.path.join(REPO, 'arms', 'corpus_stats.md')

ANG_TOL = 0.01          # rad: square / parallel tolerance
LINE_TOL = 1.0e-3       # m: intersecting / coaxial tolerance (1 mm)
MAX_RANGE_DEG = 330.0   # one module stop caps a joint's range here

# current module (.knuth/docs/exo-joint.md); indicators only
MODULE_R_MM = 27.0
PAR_CLEAR_MM = 2 * MODULE_R_MM + 2.0     # 56
MODULE_H_MM = 24.5 + 8.0                 # 32.5: stator underside -24.5 .. rotor pad face +8.0
MODULE_H_ACT_MM = 36.5 + 8.0             # 44.5: with the XL330 back at -36.5

CLASSES = ('square', 'parallel', 'coaxial', 'int-obl', 'skew-obl', 'prismatic')
# tool_interface (EXO-917): the arm side of the interface the robot's real gripper or tool bolts on
TOOL_KINDS = ('iso9409_flange', 'maker_flange', 'servo_horn', 'bracket', 'integral_gripper')
HOLE_KINDS = ('tapped_blind', 'tapped_through', 'clearance_through', 'counterbored',
              'heat_set_insert', 'pin_hole', 'other')
REGISTER_KINDS = ('recess', 'boss', 'none')
REGISTER_SHAPES = ('round', 'hex')      # hex: diameter_mm is across flats
HOLE_AXES = ('normal', 'radial')        # radial: into a hub's side, x, y on it, at z_mm
PIN_KINDS = ('hole', 'pin', 'none')
CONFIDENCE = ('high', 'medium', 'low')
TOOL_PARTS = ('holes', 'register', 'pin', 'face', 'frame')
# EXO-917 lands in batches, the seven focus arms first: these arms must carry a record (in the
# end every headline arm and YAM)
TOOL_INTERFACE_REQUIRED = ('franka_panda', 'wx250s', 'ur5e', 'so101', 'vx300s', 'kuka_iiwa14',
                           'yam', 'sawyer', 'xarm7', 'kinova_gen3', 'franka_fr3', 'piper',
                           'kinova_jaco2', 'koch_v11')
UNIT_TOL = 1e-6          # unit and square axes
PATTERN_TOL_MM = 0.05    # tool_interface holes against the flange_bolt_* pattern
PIN_DIR_TOL = 1e-6       # tool_interface pin against flange_pin_direction
# limits_basis prefix of limits taken from a third-party model's estimates (not placeholders, not
# maker data): the Koch v1.1, EXO-849
APPROXIMATE_BASIS = 'MuJoCo Menagerie, approximate'


# ---------------------------------------------------------------- small linear algebra
def vsub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def vadd(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def vscale(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def norm(a):
    return math.sqrt(dot(a, a))


def mat_mul(A, B):
    return tuple(tuple(sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3))
                 for i in range(3))


def mat_vec(A, v):
    return tuple(A[i][0] * v[0] + A[i][1] * v[1] + A[i][2] * v[2] for i in range(3))


def rpy_matrix(r, p, y):
    """URDF fixed-axis roll, pitch, yaw: R = Rz(y) Ry(p) Rx(r)."""
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr))


IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


# ---------------------------------------------------------------- URDF parsing
class UrdfError(Exception):
    pass


def _floats(text, n, default):
    if text is None:
        return default
    parts = text.split()
    if len(parts) != n:
        raise UrdfError('expected %d numbers, got %r' % (n, text))
    return tuple(float(x) for x in parts)


def parse_urdf(path):
    """Return {'name', 'links': set, 'joints': {name: dict}} from a URDF file.

    Only <joint> and <link> elements that are direct children of <robot> count (xacro
    output also carries <joint name=...> inside <transmission> and <ros2_control>)."""
    with open(path, 'rb') as f:
        raw = f.read()
    head = raw[:4096].upper()
    if b'<!DOCTYPE' in head or b'<!ENTITY' in raw.upper():
        raise UrdfError('DOCTYPE / ENTITY declarations are refused')
    root = ET.fromstring(raw)
    if root.tag != 'robot':
        raise UrdfError('root element is <%s>, not <robot>' % root.tag)
    links = set()
    for el in root.findall('link'):
        links.add(el.get('name'))
    joints = {}
    for el in root.findall('joint'):
        name = el.get('name')
        if name in joints:
            raise UrdfError('duplicate joint %s' % name)
        jtype = el.get('type')
        parent = el.find('parent')
        child = el.find('child')
        if parent is None or child is None:
            raise UrdfError('joint %s lacks parent or child' % name)
        origin = el.find('origin')
        xyz = _floats(origin.get('xyz') if origin is not None else None, 3, (0.0, 0.0, 0.0))
        rpy = _floats(origin.get('rpy') if origin is not None else None, 3, (0.0, 0.0, 0.0))
        axis_el = el.find('axis')
        axis_given = axis_el is not None and axis_el.get('xyz') is not None
        axis = _floats(axis_el.get('xyz') if axis_given else None, 3, (1.0, 0.0, 0.0))
        lim = el.find('limit')
        lower = upper = None
        if lim is not None:
            lower = float(lim.get('lower')) if lim.get('lower') is not None else None
            upper = float(lim.get('upper')) if lim.get('upper') is not None else None
        mimic = el.find('mimic')
        joints[name] = {
            'name': name, 'type': jtype, 'parent': parent.get('link'),
            'child': child.get('link'), 'xyz': xyz, 'rpy': rpy, 'axis': axis,
            'axis_given': axis_given, 'has_limit': lim is not None,
            'lower': lower, 'upper': upper,
            'mimic': mimic.get('joint') if mimic is not None else None,
        }
    return {'name': root.get('name'), 'links': links, 'joints': joints}


def chain(model, base, tip):
    """Joints from base link to tip link, in order (fixed ones included)."""
    by_child = {}
    for j in model['joints'].values():
        if j['child'] in by_child:
            raise UrdfError('link %s has two parent joints' % j['child'])
        by_child[j['child']] = j
    out = []
    link = tip
    seen = set()
    while link != base:
        if link in seen or link not in by_child:
            raise UrdfError('no joint chain from %s up to %s (stopped at %s)'
                            % (tip, base, link))
        seen.add(link)
        j = by_child[link]
        out.append(j)
        link = j['parent']
    out.reverse()
    return out


def movable(j):
    return j['type'] in ('revolute', 'continuous', 'prismatic')


def zero_pose_frames(joint_chain):
    """Base-frame origin and unit axis of every joint in the chain at q = 0."""
    R, p = IDENTITY, (0.0, 0.0, 0.0)
    out = {}
    for j in joint_chain:
        p = vadd(p, mat_vec(R, j['xyz']))
        R = mat_mul(R, rpy_matrix(*j['rpy']))
        a = j['axis']
        n = norm(a)
        u = mat_vec(R, vscale(a, 1.0 / n)) if n > 0 else (0.0, 0.0, 0.0)
        out[j['name']] = {'p': p, 'u': u, 'R': R}
    return out


def matrix_rpy(R):
    """URDF roll, pitch, yaw of a rotation matrix (R = Rz(y) Ry(p) Rx(r))."""
    sp = max(-1.0, min(1.0, -R[2][0]))
    p = math.asin(sp)
    if abs(sp) < 1.0 - 1e-12:
        r = math.atan2(R[2][1], R[2][2])
        y = math.atan2(R[1][0], R[0][0])
    else:                                   # gimbal lock: put it all in yaw
        r = 0.0
        y = math.atan2(-R[0][1], R[1][1])
    return (r, p, y)


def fixed_transform(model, from_link, to_link):
    """Transform from_link -> to_link through FIXED joints only (it holds at every pose).

    Returns {'translation_mm', 'rotation', 'rpy'}; raises UrdfError if the path down from
    from_link to to_link crosses a movable joint or does not exist."""
    ch = chain(model, from_link, to_link)
    moving = [j['name'] for j in ch if j['type'] != 'fixed']
    if moving:
        raise UrdfError('%s -> %s crosses movable joint(s) %s' % (from_link, to_link, moving))
    R, p = IDENTITY, (0.0, 0.0, 0.0)
    for j in ch:
        p = vadd(p, mat_vec(R, j['xyz']))
        R = mat_mul(R, rpy_matrix(*j['rpy']))
    clean = lambda v, nd: 0.0 if abs(round(v, nd)) == 0 else round(v, nd)   # noqa: E731
    return {'translation_mm': [clean(c * 1000.0, 6) for c in p],
            'rotation': [[clean(v, 9) for v in row] for row in R],
            'rpy': [clean(v, 9) for v in matrix_rpy(R)]}


# ---------------------------------------------------------------- joints and pairs
def joint_row(j):
    """Type, limits in degrees and flags for one joint."""
    t = j['type']
    lo = math.degrees(j['lower']) if j['lower'] is not None else None
    hi = math.degrees(j['upper']) if j['upper'] is not None else None
    flags = []
    rng = None
    if t == 'continuous':
        flags.append('cont')
    elif t == 'revolute' and lo is not None and hi is not None:
        rng = hi - lo
        if rng > MAX_RANGE_DEG:
            flags.append('>330')
    if t == 'prismatic':
        flags.append('prism')
        lo = j['lower'] * 1000.0 if j['lower'] is not None else None   # mm, not deg
        hi = j['upper'] * 1000.0 if j['upper'] is not None else None
        rng = hi - lo if lo is not None and hi is not None else None
    if j['mimic']:
        flags.append('mimic')
    if j['lower'] is not None and j['upper'] is not None and t != 'continuous':
        if j['lower'] > 1e-9 or j['upper'] < -1e-9:
            flags.append('no0')
    return {'name': j['name'], 'type': t, 'lower': lo, 'upper': hi, 'range': rng,
            'unit': 'mm' if t == 'prismatic' else 'deg', 'flags': flags}


def pair_metrics(ji, jj, fi, fj):
    """Geometry of the consecutive axis pair (joint i, joint j) at the zero pose."""
    pi_, ui = fi['p'], fi['u']
    pj, uj = fj['p'], fj['u']
    c = max(-1.0, min(1.0, dot(ui, uj)))
    angle = math.degrees(math.acos(c))
    folded = math.acos(min(1.0, abs(c)))            # 0..pi/2
    w = vsub(pj, pi_)
    n = cross(ui, uj)
    sn = norm(n)
    out = {'i': ji['name'], 'j': jj['name'], 'angle': angle}
    prism = ji['type'] == 'prismatic' or jj['type'] == 'prismatic'
    parallel = folded < ANG_TOL
    if parallel:
        across = vsub(w, vscale(ui, dot(w, ui)))
        dist = norm(across)
        along_i = 0.0
        along_j = -dot(w, uj)
        gap = abs(dot(w, ui))
    else:
        dist = abs(dot(w, n)) / sn
        # closest points p_i + t_i u_i and p_j + t_j u_j
        b = dot(ui, uj)
        d = dot(ui, w)
        e = dot(uj, w)
        den = 1.0 - b * b
        along_i = (d - b * e) / den
        along_j = (b * d - e) / den
        gap = None
    if prism:
        cls = 'prismatic'
    elif parallel:
        cls = 'coaxial' if dist < LINE_TOL else 'parallel'
    elif abs(folded - math.pi / 2) < ANG_TOL:
        cls = 'square'
    else:
        cls = 'int-obl' if dist < LINE_TOL else 'skew-obl'
    out.update({'class': cls, 'dist': dist * 1000.0, 'along_i': along_i * 1000.0,
                'along_j': along_j * 1000.0,
                'gap': gap * 1000.0 if gap is not None else None})
    ind = []
    if not prism:
        dmm = dist * 1000.0
        if cls == 'parallel' and dmm < PAR_CLEAR_MM:
            ind.append('PAR<56')
        if dmm < MODULE_R_MM:
            ind.append('D<27')
        if cls in ('square', 'int-obl') and dist < LINE_TOL:
            ind.append('INT')
        if parallel and dmm < MODULE_R_MM:
            ind.append('COAX')
            if gap * 1000.0 < MODULE_H_MM:
                ind.append('GAP<32.5')
    out['ind'] = ind
    return out


def analyse(entry):
    """Everything corpus_stats reports for one index entry."""
    path = os.path.join(REPO, entry['urdf'])
    model = parse_urdf(path)
    ch = chain(model, entry['base_link'], entry['tip_link'])
    frames = zero_pose_frames(ch)
    arm = [model['joints'][n] for n in entry['arm_joints']]
    rows = [joint_row(j) for j in arm]
    pairs = [pair_metrics(arm[k], arm[k + 1], frames[arm[k]['name']],
                          frames[arm[k + 1]['name']]) for k in range(len(arm) - 1)]
    return {'model': model, 'chain': ch, 'frames': frames, 'arm': arm, 'rows': rows,
            'pairs': pairs}


# ---------------------------------------------------------------- sanity check
def check_entry(entry):
    """Problems found for one arm (empty list = clean)."""
    probs = []
    path = os.path.join(REPO, entry['urdf'])
    if not os.path.exists(path):
        return ['URDF missing: %s' % entry['urdf']]
    try:
        model = parse_urdf(path)
    except (UrdfError, ET.ParseError, ValueError) as e:
        return ['parse: %s' % e]
    for j in model['joints'].values():
        for end in ('parent', 'child'):
            if j[end] not in model['links']:
                probs.append('joint %s %s link %s not declared' % (j['name'], end, j[end]))
    for ln in (entry['base_link'], entry['tip_link']):
        if ln not in model['links']:
            probs.append('link %s not in URDF' % ln)
    try:
        ch = chain(model, entry['base_link'], entry['tip_link'])
    except UrdfError as e:
        return probs + ['chain: %s' % e]
    on_chain = [j['name'] for j in ch if movable(j)]
    if on_chain != list(entry['arm_joints']):
        probs.append('movable joints on the chain %s != index arm_joints %s'
                     % (on_chain, entry['arm_joints']))
    if len(entry['arm_joints']) != entry['dof']:
        probs.append('dof %s != %d arm joints' % (entry['dof'], len(entry['arm_joints'])))
    for n in entry['arm_joints']:
        j = model['joints'][n]
        if j['type'] in ('revolute', 'prismatic'):
            if not j['has_limit'] or j['lower'] is None or j['upper'] is None:
                probs.append('%s: %s without lower/upper limit' % (n, j['type']))
            elif j['lower'] >= j['upper']:
                probs.append('%s: lower %g >= upper %g' % (n, j['lower'], j['upper']))
        if not j['axis_given']:
            probs.append('%s: no <axis>, URDF default (1 0 0) used' % n)
        if abs(norm(j['axis']) - 1.0) > 1e-6:
            probs.append('%s: axis %s is not unit length (|a| = %.9f)'
                         % (n, j['axis'], norm(j['axis'])))
    for n in entry.get('gripper_joints', []) + entry.get('other_joints', []):
        if n not in model['joints'] or not movable(model['joints'][n]):
            probs.append('listed non-arm joint %s is not a movable joint' % n)
    listed = set(entry['arm_joints']) | set(entry.get('gripper_joints', [])) | \
        set(entry.get('other_joints', []))
    unlisted = sorted(n for n, j in model['joints'].items() if movable(j) and n not in listed)
    if unlisted:
        probs.append('movable joints in no list: %s' % unlisted)
    # the tool flange: a link reached from the tip through fixed joints only
    for k in ('flange_link', 'flange_from_tip', 'flange_basis', 'flange_pattern'):
        if k not in entry:
            probs.append('index field %s missing' % k)
    fl = entry.get('flange_link')
    T = entry.get('flange_from_tip')
    if fl is not None:
        if fl not in model['links']:
            probs.append('flange_link %s not in URDF' % fl)
        else:
            try:
                want = fixed_transform(model, entry['tip_link'], fl)
            except UrdfError as e:
                probs.append('flange: %s' % e)
                want = None
            if want is not None and T is not None:
                dt = max(abs(a - b) for a, b in zip(want['translation_mm'], T['translation_mm']))
                dr = max(abs(a - b) for ra, rb in zip(want['rotation'], T['rotation'])
                         for a, b in zip(ra, rb))
                if dt > 1e-4 or dr > 1e-6:
                    probs.append('flange_from_tip differs from the URDF (%.2g mm, %.2g)'
                                 % (dt, dr))
                R2 = rpy_matrix(*T['rpy'])
                if max(abs(a - b) for ra, rb in zip(R2, T['rotation'])
                       for a, b in zip(ra, rb)) > 1e-6:
                    probs.append('flange_from_tip rpy and rotation disagree')
    elif T is not None and (any(abs(v) > 1e-9 for v in T['translation_mm']) or any(
            abs(T['rotation'][i][j] - (1.0 if i == j else 0.0)) > 1e-9
            for i in range(3) for j in range(3))):
        probs.append('flange_link is null but flange_from_tip is not the identity')
    # placeholder limits: a flag plus how it is known; and a heuristic that must agree
    ph = entry.get('limits_placeholder')
    if not isinstance(ph, bool):
        probs.append('limits_placeholder must be true or false')
    lb = entry.get('limits_basis') or ''
    if not lb.startswith(('placeholder', 'maker page checked', 'maker README checked',
                          'URDF only', APPROXIMATE_BASIS)):
        probs.append('limits_basis must start with placeholder / maker page checked / maker '
                     'README checked / URDF only / %s' % APPROXIMATE_BASIS)
    elif ph is True and not lb.startswith('placeholder'):
        probs.append('limits_placeholder is true but limits_basis does not say placeholder')
    elif ph is False and lb.startswith('placeholder'):
        probs.append('limits_basis says placeholder but limits_placeholder is false')
    rev = [model['joints'][n] for n in entry['arm_joints']
           if model['joints'][n]['type'] == 'revolute']
    spans = {(round(j['lower'], 6), round(j['upper'], 6)) for j in rev
             if j['lower'] is not None and j['upper'] is not None}
    if len(rev) == len(entry['arm_joints']) and len(spans) == 1:
        lo, hi = spans.pop()
        if abs(lo + hi) < 1e-6 and hi - lo >= 2 * math.pi - 1e-3 and ph is not True:
            probs.append('every arm joint has the same symmetric range %.4g..%.4g rad: looks '
                         'like placeholder limits, but limits_placeholder is not true' % (lo, hi))
    # flange locating pin and bolt pattern: only on arms with a flange_pattern
    pin = entry.get('flange_pin_direction')
    pb = entry.get('flange_pin_basis')
    bolts = ('flange_bolt_circle_mm', 'flange_bolt_count', 'flange_thread',
             'flange_bolt_basis')
    for k in ('flange_pin_direction', 'flange_pin_basis') + bolts:
        if k not in entry:
            probs.append('index field %s missing' % k)
    if entry.get('flange_pattern') is None:
        if pin is not None or pb is not None or any(entry.get(k) is not None for k in bolts):
            probs.append('pin / bolt fields set on an arm without flange_pattern')
    else:
        if not pb:
            probs.append('flange_pin_basis missing on a patterned flange')
        if pin is None:
            if pb and not pb.startswith('not verified'):
                probs.append('flange_pin_direction is null but its basis does not say '
                             '"not verified"')
        else:
            if len(pin) != 3 or abs(norm(pin) - 1.0) > 1e-6:
                probs.append('flange_pin_direction is not a unit 3-vector')
            if not pb or pb.startswith('not verified'):
                probs.append('flange_pin_direction given without a document and page')
        if entry.get('flange_bolt_circle_mm') is not None and not entry.get('flange_bolt_basis'):
            probs.append('bolt pattern given without flange_bolt_basis')
    probs += check_tool_interface(entry, model)
    # the index's joint table must agree with the URDF
    for rec in entry.get('joints', []):
        j = model['joints'].get(rec['name'])
        if j is None:
            probs.append('index joint %s not in URDF' % rec['name'])
            continue
        row = joint_row(j)
        if row['type'] != rec['type']:
            probs.append('%s: index type %s, URDF %s' % (rec['name'], rec['type'], row['type']))
        for k in ('lower', 'upper'):
            a, b = row[k], rec.get(k)
            if (a is None) != (b is None) or (a is not None and abs(a - b) > 1e-3):
                probs.append('%s: index %s %s, URDF %s' % (rec['name'], k, b, a))
        if sorted(row['flags']) != sorted(rec.get('flags', [])):
            probs.append('%s: index flags %s, URDF %s' % (rec['name'], rec.get('flags'),
                                                          row['flags']))
    return probs


def _num(v):
    """A finite real number (not a bool)."""
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _pos(v):
    return _num(v) and v > 0


def _vec3(v):
    return isinstance(v, list) and len(v) == 3 and all(_num(c) for c in v)


def _text(v):
    return isinstance(v, str) and v.strip() != ''


def tool_face_axes(ti):
    """(normal, x axis, y axis) of a tool_interface face frame, in its link's frame:
    y = normal x x_axis."""
    n, xa = tuple(ti['frame']['normal']), tuple(ti['frame']['x_axis'])
    return n, xa, cross(n, xa)


def tool_point(ti, x, y):
    """A face point (x, y mm) in the tool_interface link's frame (mm)."""
    _n, xa, ya = tool_face_axes(ti)
    o = ti['frame']['origin_mm']
    return tuple(o[i] + x * xa[i] + y * ya[i] for i in range(3))


def check_tool_interface(entry, model):
    """Problems of the tool_interface record (EXO-917), and its agreement with the flange_*
    pattern fields rule 2c reads (empty list = clean)."""
    if 'tool_interface' not in entry:
        return ['index field tool_interface missing']
    ti = entry['tool_interface']
    if ti is None:
        return (['tool_interface is null on an arm that must carry one']
                if entry['key'] in TOOL_INTERFACE_REQUIRED else [])
    if not isinstance(ti, dict):
        return ['tool_interface is not a record']
    probs = []
    keys = ('kind', 'summary', 'frame', 'holes', 'register', 'pin', 'face_diameter_mm',
            'protrusions', 'basis', 'confidence', 'unknown')
    missing = [k for k in keys if k not in ti]
    if missing:
        return ['tool_interface lacks %s' % ', '.join(missing)]
    extra = sorted(set(ti) - set(keys) - {'face_note'})
    if extra:
        probs.append('tool_interface has unknown field(s) %s' % ', '.join(extra))
    if ti['kind'] not in TOOL_KINDS:
        probs.append('tool_interface kind %r is not one of %s' % (ti['kind'], ', '.join(TOOL_KINDS)))
    for k in ('summary', 'basis'):
        if not _text(ti[k]):
            probs.append('tool_interface %s is empty' % k)
    if 'face_note' in ti and not _text(ti['face_note']):
        probs.append('tool_interface face_note is empty')
    # the face frame, in the flange link (the tip link where there is none)
    fr = ti['frame']
    want_link = entry.get('flange_link') or entry['tip_link']
    frame_ok = False
    if not isinstance(fr, dict) or sorted(fr) != ['basis', 'link', 'normal', 'origin_mm',
                                                  'x_axis']:
        probs.append('tool_interface frame must hold link, normal, x_axis, origin_mm, basis')
    else:
        if fr['link'] != want_link:
            probs.append('tool_interface frame link %r is not the flange link %r'
                         % (fr['link'], want_link))
        elif fr['link'] not in model['links']:
            probs.append('tool_interface frame link %s not in URDF' % fr['link'])
        if not (_vec3(fr['normal']) and _vec3(fr['x_axis']) and _vec3(fr['origin_mm'])):
            probs.append('tool_interface frame normal, x_axis, origin_mm must be 3 numbers each')
        elif abs(norm(fr['normal']) - 1.0) > UNIT_TOL or abs(norm(fr['x_axis']) - 1.0) > UNIT_TOL:
            probs.append('tool_interface frame normal and x_axis must be unit vectors')
        elif abs(dot(fr['normal'], fr['x_axis'])) > UNIT_TOL:
            probs.append('tool_interface frame x_axis is not square to the normal')
        else:
            frame_ok = True
        if not _text(fr['basis']):
            probs.append('tool_interface frame basis is empty')
    # holes, register, pin, face
    holes = ti['holes']
    if holes is not None and not isinstance(holes, list):
        probs.append('tool_interface holes must be a list or null')
        holes = None
    for i, h in enumerate(holes or []):
        hk = sorted(h) if isinstance(h, dict) else None
        if hk is None or not set(hk) >= {'x', 'y', 'thread', 'diameter_mm', 'depth_mm', 'kind'} \
                or not set(hk) <= {'x', 'y', 'thread', 'diameter_mm', 'depth_mm', 'kind', 'note',
                                   'axis', 'z_mm'}:
            probs.append('tool_interface hole %d must hold x, y, thread, diameter_mm, depth_mm, '
                         'kind (and optional note, axis, z_mm)' % i)
            continue
        if not (_num(h['x']) and _num(h['y'])):
            probs.append('tool_interface hole %d: x, y must be numbers' % i)
        if h.get('axis', 'normal') not in HOLE_AXES:
            probs.append('tool_interface hole %d: axis must be one of %s'
                         % (i, ', '.join(HOLE_AXES)))
        if 'z_mm' in h and not _num(h['z_mm']):
            probs.append('tool_interface hole %d: z_mm must be a number' % i)
        if h.get('axis') == 'radial' and ('z_mm' not in h or (_num(h['x']) and _num(h['y']) and
                                                              math.hypot(h['x'], h['y']) < 1.0)):
            probs.append('tool_interface hole %d: a radial hole needs z_mm and a place off the '
                         'axis' % i)
        if h['kind'] not in HOLE_KINDS:
            probs.append('tool_interface hole %d: kind %r is not one of %s'
                         % (i, h['kind'], ', '.join(HOLE_KINDS)))
        t = h['thread']
        if t is not None and not (isinstance(t, str) and t[:1] == 'M' and
                                  t[1:].replace('.', '', 1).isdigit()):
            probs.append('tool_interface hole %d: thread %r is not a metric size like M6' % (i, t))
        if h['kind'] in ('tapped_blind', 'tapped_through', 'heat_set_insert') and t is None:
            probs.append('tool_interface hole %d: a %s hole needs its thread' % (i, h['kind']))
        if h['kind'] == 'pin_hole' and t is not None:
            probs.append('tool_interface hole %d: a pin_hole has no thread' % i)
        if h['kind'] in ('clearance_through', 'counterbored', 'pin_hole') and \
                not _pos(h['diameter_mm']):
            probs.append('tool_interface hole %d: a %s hole needs its diameter_mm'
                         % (i, h['kind']))
        for k in ('diameter_mm', 'depth_mm'):
            if h[k] is not None and not _pos(h[k]):
                probs.append('tool_interface hole %d: %s must be a positive number or null'
                             % (i, k))
        if 'note' in h and not _text(h['note']):
            probs.append('tool_interface hole %d: note is empty' % i)
    places = [(h['x'], h['y'], h.get('z_mm', 0.0) if _num(h.get('z_mm', 0.0)) else 0.0)
              for h in holes or [] if isinstance(h, dict) and _num(h.get('x'))
              and _num(h.get('y'))]
    for i in range(len(places)):
        for j in range(i):
            if norm(vsub(places[i], places[j])) < 0.5:
                probs.append('tool_interface holes %d and %d are at the same place' % (j, i))
    # the face check reads the holes drilled along the normal (radial ones are in a hub's side)
    xy = [(h['x'], h['y']) for h in holes or [] if isinstance(h, dict) and _num(h.get('x'))
          and _num(h.get('y')) and h.get('axis', 'normal') == 'normal']
    reg = ti['register']
    if reg is not None:
        if not isinstance(reg, dict) or reg.get('kind') not in REGISTER_KINDS:
            probs.append('tool_interface register must be null or a record whose kind is one of '
                         '%s' % ', '.join(REGISTER_KINDS))
        elif reg['kind'] == 'none':
            if sorted(reg) != ['kind']:
                probs.append('tool_interface register of kind none carries no numbers')
        elif sorted(set(reg) - {'shape'}) != ['depth_mm', 'diameter_mm', 'fit', 'kind'] or \
                reg.get('shape', 'round') not in REGISTER_SHAPES or \
                not _pos(reg['diameter_mm']) or \
                (reg['depth_mm'] is not None and not _pos(reg['depth_mm'])) or \
                (reg['fit'] is not None and not _text(reg['fit'])):
            probs.append('tool_interface register must hold kind, diameter_mm (> 0), fit (text '
                         'or null), depth_mm (> 0 or null) and an optional shape (%s)'
                         % ', '.join(REGISTER_SHAPES))
    pin = ti['pin']
    pin_xy = None
    if pin is not None:
        if not isinstance(pin, dict) or pin.get('kind') not in PIN_KINDS:
            probs.append('tool_interface pin must be null or a record whose kind is one of %s'
                         % ', '.join(PIN_KINDS))
        elif pin['kind'] == 'none':
            if sorted(pin) != ['kind']:
                probs.append('tool_interface pin of kind none carries no numbers')
        elif sorted(pin) != ['depth_mm', 'diameter_mm', 'fit', 'kind', 'x', 'y'] or \
                not (_num(pin['x']) and _num(pin['y']) and _pos(pin['diameter_mm'])) or \
                (pin['depth_mm'] is not None and not _pos(pin['depth_mm'])) or \
                (pin['fit'] is not None and not _text(pin['fit'])):
            probs.append('tool_interface pin must hold kind, x, y, diameter_mm (> 0), fit (text '
                         'or null), depth_mm (> 0 or null)')
        else:
            pin_xy = (pin['x'], pin['y'])
    face = ti['face_diameter_mm']
    if face is not None and not _pos(face):
        probs.append('tool_interface face_diameter_mm must be a positive number or null')
    elif face is not None:
        out = [p for p in xy + ([pin_xy] if pin_xy else []) if math.hypot(*p) > face / 2.0]
        if out:
            probs.append('tool_interface: %d hole or pin centre(s) outside the %.1f mm face'
                         % (len(out), face))
    if not isinstance(ti['protrusions'], list) or not all(_text(p) for p in ti['protrusions']):
        probs.append('tool_interface protrusions must be a list of texts')
    # confidence per part: null exactly where the part is unknown
    conf = ti['confidence']
    if not isinstance(conf, dict) or sorted(conf) != sorted(TOOL_PARTS):
        probs.append('tool_interface confidence must hold %s' % ', '.join(TOOL_PARTS))
    else:
        known = {'holes': holes is not None, 'register': reg is not None,
                 'pin': pin is not None, 'face': face is not None, 'frame': True}
        for k in TOOL_PARTS:
            if known[k] and conf[k] not in CONFIDENCE:
                probs.append('tool_interface confidence %s must be one of %s'
                             % (k, ', '.join(CONFIDENCE)))
            elif not known[k] and conf[k] is not None:
                probs.append('tool_interface confidence %s is given for an unknown part' % k)
        if not all(known.values()) and not _text(ti['unknown']):
            probs.append('tool_interface leaves a part null but unknown does not say why')
    if ti['unknown'] is not None and not _text(ti['unknown']):
        probs.append('tool_interface unknown must be a text or null')
    # agreement with the ISO 9409-1 pattern fields rule 2c reads
    if entry.get('flange_pattern') is not None:
        if ti['kind'] != 'iso9409_flange':
            probs.append('flange_pattern is set but tool_interface kind is not iso9409_flange')
        if frame_ok and norm(fr['origin_mm']) > PATTERN_TOL_MM:
            probs.append('tool_interface origin is not the flange origin the flange_* pattern is '
                         'centred on')
        tapped = [h for h in holes or [] if isinstance(h, dict) and h.get('thread')]
        n = entry.get('flange_bolt_count')
        if n is not None and len(tapped) != n:
            probs.append('tool_interface has %d threaded holes, flange_bolt_count %s'
                         % (len(tapped), n))
        pcd = entry.get('flange_bolt_circle_mm')
        if pcd is not None and any(abs(2.0 * math.hypot(h['x'], h['y']) - pcd) > PATTERN_TOL_MM
                                   for h in tapped if _num(h['x']) and _num(h['y'])):
            probs.append('tool_interface threaded holes are not on flange_bolt_circle_mm %s' % pcd)
        th = entry.get('flange_thread')
        if th is not None and any(h['thread'] != th for h in tapped):
            probs.append('tool_interface hole threads differ from flange_thread %s' % th)
        want = entry.get('flange_pin_direction')
        if want is not None:
            if pin_xy is None or not frame_ok:
                probs.append('flange_pin_direction is set but tool_interface gives no pin')
            else:
                o = fr['origin_mm']
                d = vsub(tool_point(ti, *pin_xy), o)
                d = vscale(d, 1.0 / norm(d)) if norm(d) > 0 else d
                if max(abs(a - b) for a, b in zip(d, want)) > PIN_DIR_TOL:
                    probs.append('tool_interface pin is not along flange_pin_direction')
    elif ti['kind'] == 'iso9409_flange':
        probs.append('tool_interface is an ISO 9409-1 flange but flange_pattern is null')
    return probs


# ---------------------------------------------------------------- output
def fmt(v, nd=1):
    if v is None:
        return '-'
    s = '%.*f' % (nd, v)
    return '0.0' if s in ('-0.0', '-0') else s


def arm_tables(entry, res):
    lines = []
    lines.append('## %s (%s %s), %d DOF, %s, set %s'
                 % (entry['key'], entry['maker'], entry['name'], entry['dof'],
                    entry['family'], entry['set']))
    lines.append('base %s, tip %s, URDF %s' % (entry['base_link'], entry['tip_link'],
                                              entry['urdf']))
    if 'flange_link' in entry:
        t = entry['flange_from_tip']['translation_mm']
        lines.append('flange %s, %s mm from the tip' % (
            entry['flange_link'] or '(the tip link)', ' '.join(fmt(c) for c in t)))
    lines.append('')
    lines.append('| joint | type | lower | upper | range | p at q=0 (mm) | u at q=0 | flags |')
    lines.append('|---|---|---:|---:|---:|---|---|---|')
    for j, r in zip(res['arm'], res['rows']):
        f = res['frames'][j['name']]
        lines.append('| %s | %s | %s | %s | %s | %s | %s | %s |' % (
            j['name'], r['type'] + ('' if r['unit'] == 'deg' else ' (mm)'),
            fmt(r['lower']), fmt(r['upper']), fmt(r['range']),
            ' '.join(fmt(c * 1000.0) for c in f['p']),
            ' '.join(fmt(c, 3) for c in f['u']), ' '.join(r['flags']) or ''))
    lines.append('')
    lines.append('| pair | class | angle deg | dist mm | along_i mm | along_j mm | gap mm '
                 '| indicators |')
    lines.append('|---|---|---:|---:|---:|---:|---:|---|')
    for p in res['pairs']:
        lines.append('| %s / %s | %s | %s | %s | %s | %s | %s | %s |' % (
            p['i'], p['j'], p['class'], fmt(p['angle'], 2),
            '-' if p['class'] == 'prismatic' else fmt(p['dist']),
            '-' if p['class'] == 'prismatic' else fmt(p['along_i']),
            '-' if p['class'] == 'prismatic' else fmt(p['along_j']),
            fmt(p['gap']), ' '.join(p['ind'])))
    lines.append('')
    return lines


def summary_row(entry, res):
    cls = {c: 0 for c in CLASSES}
    for p in res['pairs']:
        cls[p['class']] += 1
    ind = {k: 0 for k in ('PAR<56', 'D<27', 'INT', 'COAX', 'GAP<32.5')}
    for p in res['pairs']:
        for k in p['ind']:
            ind[k] += 1
    fl = {k: sum(1 for r in res['rows'] if k in r['flags'])
          for k in ('>330', 'cont', 'prism', 'mimic', 'no0')}
    rank = entry.get('popularity_rank')
    label = entry['key'] if rank is None else '%d %s%s' % (
        rank, entry['key'], '' if entry.get('in_scope', True) else ' (out of scope)')
    return {'key': label, 'dof': entry['dof'], 'family': entry['family'],
            'set': entry['set'], 'cls': cls, 'ind': ind, 'flags': fl}


SUM_HEAD = ('| arm | DOF | family | square | parallel | coaxial | int-obl | skew-obl | prism '
            '| >330 | cont | prism j | mimic | no0 | PAR<56 | D<27 | INT | COAX | GAP<32.5 |')
SUM_RULE = '|---|---:|---|' + '---:|' * 16


def summary_lines(rows, title):
    lines = [title, '', SUM_HEAD, SUM_RULE]
    tot = None
    for s in rows:
        vals = [s['cls'][c] for c in CLASSES] + \
            [s['flags'][k] for k in ('>330', 'cont', 'prism', 'mimic', 'no0')] + \
            [s['ind'][k] for k in ('PAR<56', 'D<27', 'INT', 'COAX', 'GAP<32.5')]
        tot = vals if tot is None else [a + b for a, b in zip(tot, vals)]
        lines.append('| %s | %d | %s | %s |' % (s['key'], s['dof'], s['family'],
                                               ' | '.join(str(v) for v in vals)))
    if tot is not None:
        lines.append('| **total (%d arms)** | %d | | %s |'
                     % (len(rows), sum(s['dof'] for s in rows),
                        ' | '.join('**%d**' % v for v in tot)))
    lines.append('')
    return lines


def legend_lines():
    return [
        'Pair classes (consecutive arm joints, zero pose): square = axes within 0.01 rad of '
        '90 deg; parallel = within 0.01 rad of 0 or 180 deg and lines >= 1 mm apart; coaxial '
        '= parallel and < 1 mm apart; int-obl / skew-obl = any other angle, lines < 1 mm / '
        '>= 1 mm apart; prism = a pair with a prismatic joint (angle only). Joint flags: '
        '>330 = limited revolute range over 330 deg; cont = continuous; prism j = prismatic '
        'joints; mimic = mimic arm joints; no0 = limit range excludes q = 0.',
        '',
        'Spacing indicators against the CURRENT module (radius 27 mm; 32.5 mm along the axis '
        'from the stator underside z -24.5 to the rotor pad face z +8.0, 44.5 mm with the '
        'XL330 back; .knuth/docs/exo-joint.md). GEOMETRIC INDICATORS AT THE ZERO POSE, NOT A '
        'VERDICT: the planner can slide modules along their axes, so only the planner can say '
        'whether a pair is unbuildable. PAR<56 = parallel pairs whose axis lines are closer '
        'than 2 x 27 + 2 = 56 mm; D<27 = pairs whose axis lines pass within 27 mm (includes '
        'coaxial and intersecting); INT = intersecting pairs (square or oblique, < 1 mm), the '
        'modules must be slid apart along their axes; COAX = coaxial or near coaxial pairs '
        '(parallel, < 27 mm apart); GAP<32.5 = of those, the gap along the axis between the '
        'two URDF joint origins is under one module height (origins along an axis are the URDF '
        'author\'s choice).',
        '',
    ]


def headline_lines(arms):
    """The baseline's headline set (20 best ranked in-scope arms) and the rest."""
    test = sorted((e for e in arms if e['set'] == 'test'), key=lambda e: e['popularity_rank'])
    head = [e for e in test if e.get('headline')]
    rest = [e for e in test if not e.get('headline')]
    dev = [e for e in arms if e['set'] == 'development']

    def flag_text(e):
        f = e['flags']
        parts = ['PLACEHOLDER limits'] if e.get('limits_placeholder') else []
        for k, lab in (('range_over_330', '>330'), ('continuous', 'cont'),
                       ('prismatic', 'prism'), ('mimic', 'mimic'), ('excludes_zero', 'no0')):
            if f[k]:
                parts.append('%s x%d' % (lab, len(f[k])))
        return ', '.join(parts) or '-'

    out = ['## Headline set: the %d best ranked in-scope arms' % len(head), '',
           'popularity_rank is a judgment (use in robot learning and manipulation research and '
           'data collection, Open X-Embodiment and LeRobot presence, benchmarks, installed '
           'base), not a measurement; see popularity_basis in arms/corpus.json.', '',
           '| rank | key | arm | DOF | family | joint flags |', '|---:|---|---|---:|---|---|']
    for e in head:
        out.append('| %d | %s | %s %s | %d | %s | %s |' % (
            e['popularity_rank'], e['key'], e['maker'], e['name'], e['dof'], e['family'],
            flag_text(e)))
    out += ['', 'Extended set: ' + ', '.join(
        '%d %s%s' % (e['popularity_rank'], e['key'],
                     '' if e['in_scope'] else ' (out of scope: %s)' % e['in_scope_reason'])
        for e in rest) + '.', '',
        'Development arm (not scored with the corpus): ' +
        ', '.join('%s (%s)' % (e['key'], e['urdf']) for e in dev) + '.', '']
    return out


def indicator_notes(entries):
    """A few corpus wide extremes behind the spacing indicators (test set)."""
    par, near = [], []
    for e in entries:
        if e['set'] != 'test' or not os.path.exists(os.path.join(REPO, e['urdf'])):
            continue
        for p in analyse(e)['pairs']:
            if p['class'] == 'parallel':
                par.append((p['dist'], e['key'], p['i'], p['j']))
            if p['class'] != 'prismatic' and LINE_TOL * 1000.0 <= p['dist'] < MODULE_R_MM:
                near.append((p['dist'], e['key'], p['i'], p['j'], p['class']))
    out = ['## Indicator notes (test set, zero pose)', '']
    if par:
        par.sort()
        out.append('- Closest parallel pairs: ' + '; '.join(
            '%s %s / %s %.1f mm' % (k, i, j, d) for d, k, i, j in par[:3]) + '.')
    out.append('- Pairs whose axis lines pass within 27 mm without intersecting: ' + (
        '; '.join('%s %s / %s (%s) %.1f mm' % (k, i, j, c, d) for d, k, i, j, c in
                  sorted(near)) if near else 'none') + '.')
    out.append('')
    return out


def flange_lines(arms):
    """Tool flange per arm: link, offset from the tip, verified or URDF only."""
    out = ['## Tool flange (flange_link, offset from tip_link)', '',
           'tip_link stays at the last moving link; the flange is where a gripper bolts on. '
           '"verified" = checked against maker data, else read from the URDF only.', '',
           '| arm | flange_link | from tip (mm) | |t| mm | verified | pattern | locating pin |',
           '|---|---|---|---:|---|---|---|']
    for e in arms:
        if 'flange_link' not in e:
            continue
        t = e['flange_from_tip']['translation_mm']
        pin = e.get('flange_pin_direction')
        out.append('| %s | %s | %s | %s | %s | %s | %s |' % (
            e['key'], e['flange_link'] or '(tip)', ' '.join(fmt(c) for c in t),
            fmt(math.sqrt(sum(c * c for c in t))),
            'no' if 'URDF only' in e['flange_basis'] else 'yes',
            e['flange_pattern'] or '-',
            ' '.join(fmt(c, 3) for c in pin) if pin else
            ('null (not verified)' if e['flange_pattern'] else '-')))
    out.append('')
    ph = [e['key'] for e in arms if e.get('limits_placeholder')]
    approx = [e['key'] for e in arms
              if (e.get('limits_basis') or '').startswith(APPROXIMATE_BASIS)]
    out += ['Placeholder joint limits (limits_placeholder true): ' + (', '.join(ph) or 'none') +
            '. Limits checked against maker data: ' + ', '.join(
                e['key'] for e in arms if (e.get('limits_basis') or '').startswith('maker')) +
            ('; approximate limits from a third-party model (%s, not maker data): %s'
             % (APPROXIMATE_BASIS.split(',')[0], ', '.join(approx)) if approx else '') +
            '; all other arms: URDF only.', '']
    return out


def holes_text(holes):
    """'4 x M6 8 deep on dia 50' style summary of tool_interface holes, by thread and circle."""
    if holes is None:
        return 'unknown'
    if not holes:
        return 'none'
    groups = {}
    for h in holes:
        what = h['thread'] or ('dia %g' % h['diameter_mm'] if h['diameter_mm'] else
                               'thread unknown')
        d = 2.0 * math.hypot(h['x'], h['y'])
        key = (what, h['depth_mm'], h['kind'], h.get('axis', 'normal'), round(d, 1))
        groups.setdefault(key, []).append(d)
    out = []
    for (what, depth, kind, axis, _d), ds in sorted(groups.items(), key=lambda kv: str(kv[0])):
        circ = (' on dia %g' % round(ds[0], 2) if max(ds) - min(ds) < 0.1 else
                ' at dia %g..%g' % (round(min(ds), 2), round(max(ds), 2)))
        out.append('%d x %s%s %s%s%s' % (len(ds), what, '' if depth is None else
                                         ' %g deep' % depth, kind.replace('_', ' '),
                                         ' radial' if axis == 'radial' else '', circ))
    return '; '.join(out)


def tool_lines(arms):
    """The arm side of the tool interface per arm (tool_interface, EXO-917)."""
    out = ['## Tool interface (tool_interface: where the real gripper or tool bolts on)', '',
           'In the flange link (the tip link where flange_link is null), on a face frame: x, y in '
           'the face, z its outward normal; mm. Face origin: the face centre in the flange link '
           '(not 0: the mount face is not the flange link origin plane). Confidence: holes / '
           'register / pin / face / frame (h, m, l; - unknown).', '',
           '| arm | kind | holes | register | pin | face mm | face origin mm | confidence |',
           '|---|---|---|---|---|---:|---|---|']
    for e in arms:
        ti = e.get('tool_interface')
        if ti is None:
            continue
        reg = ti['register']
        reg_t = 'unknown' if reg is None else 'none' if reg['kind'] == 'none' else ' '.join(
            t for t in (reg['kind'], 'hex, across flats' if reg.get('shape') == 'hex' else 'dia',
                        '%g' % reg['diameter_mm'], reg['fit'],
                        None if reg['depth_mm'] is None else '%g %s' % (
                            reg['depth_mm'], 'high' if reg['kind'] == 'boss' else 'deep'))
            if t)
        pin = ti['pin']
        pin_t = 'unknown' if pin is None else 'none' if pin['kind'] == 'none' else \
            '%s dia %g%s at (%g, %g)' % (pin['kind'], pin['diameter_mm'],
                                        ' ' + pin['fit'] if pin['fit'] else '', pin['x'], pin['y'])
        conf = '/'.join((ti['confidence'][k] or '-')[0] for k in TOOL_PARTS)
        o = ti['frame']['origin_mm']
        out.append('| %s | %s | %s | %s | %s | %s | %s | %s |' % (
            e['key'], ti['kind'], holes_text(ti['holes']), reg_t, pin_t,
            '-' if ti['face_diameter_mm'] is None else '%g' % ti['face_diameter_mm'],
            '0' if not any(o) else ' '.join('%g' % c for c in o), conf))
    out.append('')
    return out


def load_index():
    with open(INDEX) as f:
        return json.load(f)


def run(args):
    idx = load_index()
    entries = idx['arms']
    if args.arm:
        entries = [e for e in entries if e['key'] == args.arm]
        if not entries:
            sys.exit('no arm %s in %s' % (args.arm, INDEX))
    out = []
    rows = {'test': [], 'development': []}
    skipped = []
    for e in entries:
        if not os.path.exists(os.path.join(REPO, e['urdf'])):
            skipped.append(e)
            continue
        res = analyse(e)
        if not args.summary:
            out += arm_tables(e, res)
        rows[e['set']].append(summary_row(e, res))
    out += legend_lines()
    out += summary_lines(rows['test'], '## Summary, test set')
    if rows['development']:
        out += summary_lines(rows['development'], '## Development set (not in the test totals)')
    if skipped:
        out.append('Not vendored (no URDF in the repo, see its SOURCE.md): ' +
                   ', '.join(e['key'] for e in skipped))
        out.append('')
    print('\n'.join(out))
    if args.write_md:
        md = ['<!-- Generated by tools/corpus_stats.py --write-md from arms/corpus.json; do not '
              'edit by hand. -->', '', '# Static arm corpus: axis pair statistics (EXO-527)', '']
        md += headline_lines(idx['arms'])
        md += legend_lines()
        md += summary_lines(rows['test'], '## Summary, test set (rank, key)')
        if rows['development']:
            md += summary_lines(rows['development'],
                                '## Development set (not in the test totals)')
        if skipped:
            md.append('Not vendored (no URDF in the repo, see its SOURCE.md): ' +
                      ', '.join(e['key'] for e in skipped))
            md.append('')
        md += indicator_notes(entries)
        md += flange_lines(idx['arms'])
        md += tool_lines(idx['arms'])
        md.append('Per arm tables: `python3 tools/corpus_stats.py`.')
        with open(STATS_MD, 'w') as f:
            f.write('\n'.join(md) + '\n')


def run_check():
    idx = load_index()
    bad = 0
    for e in idx['arms']:
        path = os.path.join(REPO, e['urdf'])
        if not os.path.exists(path) and not e.get('vendored', True):
            print('%-14s not vendored (licence), skipped' % e['key'])
            continue
        probs = check_entry(e)
        print('%-14s %s' % (e['key'], 'ok' if not probs else 'PROBLEMS'))
        for p in probs:
            print('    ' + p)
        bad += bool(probs)
    print('%d arm(s) with problems' % bad)
    return bad


def run_probe(path):
    model = parse_urdf(path)
    print('robot %s: %d links, %d joints' % (model['name'], len(model['links']),
                                             len(model['joints'])))
    children = {j['child'] for j in model['joints'].values()}
    roots = sorted(model['links'] - children)
    print('root link(s): %s' % roots)
    for j in model['joints'].values():
        r = joint_row(j)
        print('  %-34s %-10s %-28s -> %-28s axis %-18s %s %s %s' % (
            j['name'], j['type'], j['parent'], j['child'],
            ' '.join('%g' % a for a in j['axis']), fmt(r['lower']), fmt(r['upper']),
            ' '.join(r['flags'])))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--arm')
    ap.add_argument('--summary', action='store_true')
    ap.add_argument('--write-md', action='store_true')
    ap.add_argument('--check', action='store_true')
    ap.add_argument('--probe')
    args = ap.parse_args()
    if args.probe:
        run_probe(args.probe)
    elif args.check:
        sys.exit(1 if run_check() else 0)
    else:
        run(args)


if __name__ == '__main__':
    main()
