"""Rule 2a, axes: every module turns about its URDF joint's axis.

    axes(arm)
        modules_match_joints   one module per corpus joint, named for it; the URDF joint turns
        axis_at_home           per module: its frame is a rotation, its axis line is the URDF
                               joint's (a slide along it is free), its declared sign is measured
        posed_axes             at random poses the device's own kinematics keep its axes on the
                               robot's

Angles are measured as atan2(|a x b|, a . b) of unit vectors (exact near zero; no cosine is
clipped) and only on frames that are proper rotations (checker.common.validate: a stretched
column or a reflection is failed by name, never measured). The sign is the MEASURED one
(checker.common.model: module z against the URDF axis); the dump's `axis_sign` is the
declared encoder direction and must equal it exactly. Source: score_arm.rule2 (df7949b).
"""
import math

from ..common.joint_ranges import sweep_interval
from ..common.sampling import rng, uniform_vector
from ..common.transforms import col, dot, mv, sub, xf
from ..common.urdf import CONTINUOUS, REVOLUTE, REVOLUTE_WITHOUT_LIMITS, joint_motion
from ..common.validate import SAME_DIRECTION_TOL_RAD, finite, frame_problem
from .finding import Finding
from .geometry import line_angle, off_line

AXIS_ANG_TOL_RAD = SAME_DIRECTION_TOL_RAD   # a module's axis direction against its URDF joint
                               # axis, at home (checker.common.validate's one judged direction)
AXIS_POS_TOL_MM = 1e-3         # a module's origin off its URDF joint's axis line, at home
FK_CHECK_POSES = 25            # random poses at which the posed axes are compared again ...
FK_CHECK_SEED = 536            # ... drawn with this seed (scorer-3's, so its poses reproduce)
FK_TOL_FACTOR = 10.0           # ... within this many times the home tolerances
TURNS = (REVOLUTE, CONTINUOUS, REVOLUTE_WITHOUT_LIMITS)   # URDF motions a module can match


def axes(arm, fk_poses=FK_CHECK_POSES):
    """2a: every corpus joint has its module, whose signed axis line is the URDF joint's axis
    at home and at `fk_poses` random poses."""
    found = Finding()
    names = list(arm.entry['arm_joints'])
    modules_match_joints(arm, names, found)
    rows = [axis_at_home(arm, i, jn, found) for i, jn in enumerate(names)
            if i < arm.model.n]
    measured = [r for r in rows if r['angle_rad'] is not None]
    if measured:
        found.numbers['axes_worst_angle_rad'] = max(r['angle_rad'] for r in measured)
        found.numbers['axes_worst_off_line_mm'] = max(r['off_line_mm'] for r in measured)
    found.information['modules'] = rows
    if arm.model.n == len(names) and len(measured) == len(names):
        posed_axes(arm, names, fk_poses, found)
    else:
        found.not_covered.append('the posed axes: %d of %d joints have a module with a '
                                 'measurable frame' % (len(measured), len(names)))
    return found


def modules_match_joints(arm, names, found):
    """Module i stands for corpus joint i: as many modules as joints, each naming its joint,
    each URDF joint one a module can turn like."""
    mods = arm.model.mods
    for jn in names[len(mods):]:
        found.fail('R2a joint without a module', 'joint %s has no module' % jn)
    for m in mods[len(names):]:
        found.fail('R2a module without a corpus joint', 'module %s stands for no corpus joint'
                   % m.get('label'))
    for m, jn in zip(mods, names):
        if m.get('joint') != jn:
            found.fail('R2a module names another joint', 'module %s names %r, it stands for '
                       'corpus joint %s' % (m.get('label'), m.get('joint'), jn))
        j = arm.urdf.joints.get(jn)
        motion = None if j is None else joint_motion(j)
        if motion not in TURNS:
            found.fail('R2a URDF joint does not turn', 'module %s turns; the URDF joint %s %s'
                       % (m.get('label'), jn, 'does not exist' if j is None else
                          'is %s' % motion))


def axis_at_home(arm, i, jn, found):
    """Module i against URDF joint jn at home: the angle between the axis lines (rad), the
    origin's distance off the joint's axis line and its slide along it (mm), the measured and
    the declared sign. A frame that is no rotation is failed and not measured."""
    m = arm.model.mods[i]
    row = {'module': m.get('label'), 'joint': jn, 'angle_rad': None, 'off_line_mm': None,
           'slide_mm': None, 'axis_sign': arm.model.axis_sign[i],
           'declared_sign': m.get('axis_sign')}
    bad = frame_problem(m)
    if bad:
        found.fail('R2a module frame is not a rotation', 'module %s: %s' % (m.get('label'), bad))
        return row
    if jn not in arm.urdf.joints:
        return row                                     # modules_match_joints failed it
    T, ua = arm.urdf.joint_frame(jn, {})
    R, origin = arm.model.frames[i]
    d = sub(origin, T[1])
    row.update(angle_rad=line_angle(col(R, 2), ua), off_line_mm=off_line(d, ua),
               slide_mm=dot(d, ua))
    if row['angle_rad'] > AXIS_ANG_TOL_RAD:
        found.fail('R2a axis not parallel to the URDF axis', 'module %s axis is %.2e rad '
                   '(%.3f deg) off the axis of %s' % (m.get('label'), row['angle_rad'],
                                                      math.degrees(row['angle_rad']), jn),
                   angle_rad=row['angle_rad'], tol_rad=AXIS_ANG_TOL_RAD)
    if row['off_line_mm'] > AXIS_POS_TOL_MM:
        found.fail('R2a axis off the URDF axis line', 'module %s origin is %.4f mm off the '
                   'axis line of %s' % (m.get('label'), row['off_line_mm'], jn),
                   off_line_mm=row['off_line_mm'], tol_mm=AXIS_POS_TOL_MM)
    if finite(m.get('axis_sign')) != float(row['axis_sign']):
        found.fail('R2a axis sign against the frame', 'module %s declares axis sign %r, its '
                   'frame turns it %+d about %s' % (m.get('label'), m.get('axis_sign'),
                                                   row['axis_sign'], jn))
    return row


def posed_axes(arm, names, poses, found):
    """The device's axes posed by its own product of exponentials (arm.model.body_T) against
    the robot's posed by the URDF, at `poses` random poses (each joint uniform in its swept
    URDF interval, checker.common.joint_ranges): the worst angle and off-line distance, with
    the joint and pose of each, failed beyond FK_TOL_FACTOR times the home tolerances."""
    rnd = rng(FK_CHECK_SEED)
    box = [sweep_interval(arm.urdf.joints[jn])[:2] for jn in names]
    worst = {'angle': (0.0, None, None), 'off_line': (0.0, None, None)}
    for _ in range(poses):
        qdeg = uniform_vector(rnd, box)
        q = [math.radians(v) for v in qdeg]
        Ts, qd = arm.model.body_T(q), dict(zip(names, q))
        for i, jn in enumerate(names):
            T, ua = arm.urdf.joint_frame(jn, qd)
            a = line_angle(mv(Ts[i][0], arm.model.axis[i]), ua, signed=True)
            p = off_line(sub(xf(Ts[i], arm.model.points[i]), T[1]), ua)
            if a > worst['angle'][0]:
                worst['angle'] = (a, jn, qdeg)
            if p > worst['off_line'][0]:
                worst['off_line'] = (p, jn, qdeg)
    worst_a, worst_p = worst['angle'][0], worst['off_line'][0]
    found.numbers.update(fk_poses=poses, fk_worst_angle_rad=worst_a, fk_worst_off_line_mm=worst_p)
    found.information['fk_worst'] = dict((k, {'value': v[0], 'joint': v[1], 'pose_deg': v[2]})
                                         for k, v in worst.items())
    if worst_a > AXIS_ANG_TOL_RAD * FK_TOL_FACTOR or worst_p > AXIS_POS_TOL_MM * FK_TOL_FACTOR:
        found.fail('R2a posed axes leave the robot\'s', 'posed, the device\'s axes leave the '
                   'robot\'s by %.2e rad (at %s) / %.4f mm (at %s) over %d random poses'
                   % (worst_a, worst['angle'][1], worst_p, worst['off_line'][1], poses),
                   angle_rad=worst_a, off_line_mm=worst_p,
                   tol_rad=AXIS_ANG_TOL_RAD * FK_TOL_FACTOR,
                   tol_mm=AXIS_POS_TOL_MM * FK_TOL_FACTOR)

