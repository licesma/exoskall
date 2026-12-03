"""Rule 2b, encoder zero: every joint has one physical zero reference in the plan.

    encoder_zero(arm)              per corpus joint, the first that holds of:
        stop_reference             a stop on its rotor that HOLDS the joint (the shared stop
                                   row: a solid block attached to its part's pad, engaging the
                                   joint stop, with a free arc): the zero is its contact
        notch_reference            an index notch on the planned part on its rotor: a supported
                                   feature drawn as geometry that cuts its pad's rim, and the
                                   stator mark it reads against, where the dump draws one, at
                                   its angle on the stator's rim (generator v5, EXO-965)
    otherwise the joint fails, named by what its stop lacks.

The stop rows are the shared ones (arm.stops(), checker.common.stops.joint_stops, which rule 3
reads too): the carrier found by module INDEX, the block measured as a solid attached to its
pad, the contacts in closed form from the blocks alone (no planner window decides them; the
joint stop the module's own, any size), the sign MEASURED from the module frame. 2b reads the
row's `stop_state`, what the stop does whatever the URDF limits: a revolute joint without
<limit> is judged by its stop like any other (EXO-733; `travel_state` classed it LIMITS_UNKNOWN
before its stop was measured, so 2b could only say NOT CHECKED). One valid reference is
enough: a valid notch beside a stop that does not hold still fixes the zero. That the link goes on the rotor in four positions 90
deg apart is information: the offset itself is read on the built arm. Source: score_arm.rule2
(df7949b), its encoder part.
"""
import math

from shapely.geometry import Point, Polygon

from ..common.boundary import outline_polygon
from ..common.module import DOC_MODULE
from ..common.stops import (BLOCKED, DETACHED, FREE, HELD, NOT_ENGAGED, NOT_SOLID,
                            STOP_ENGAGE_MIN_MM, stop_carrier)
from ..common.validate import finite
from .finding import Finding

INDEX_FEATURE = 'a notch on the pad rim'   # the one index feature a plan may carry: its
                                           # `index` kind begins with these words (gen-v3's
                                           # end link; read against the stator). Words that
                                           # merely hold them ('no notch on the pad rim is
                                           # cut') are no notch (EXO-880)
NOTCH_FIELDS = ('angle_deg', 'r_in', 'r_out', 'width', 'z')   # the notch as drawn, in the part's
                                           # pad frame: its angle, radial extent, width across
                                           # (mm) and z range; a record without them is a label,
                                           # no zero reference (EXO-845 W4)
NOTCH_ON_RIM_TOL_MM = 0.05    # a notch's rim points lie on the pad's chord outline within this
                              # (the proxies' OUTLINE_TOL_MM)
MARK_AGREE_DEG = 1e-6          # a notch and its stator mark stand at one angle at the zero this
                              # closely (the planner writes both from one number)
FOUR_POSITIONS = ('the link goes on the rotor in any of its four M3 positions, 90 deg apart '
                  '(exo-joint.md, EXO-370): the zero must also be confirmed on the built arm')


def encoder_zero(arm):
    """2b: every corpus joint has a stop that holds it or a valid index notch."""
    found = Finding()
    names, rows = list(arm.entry['arm_joints']), arm.stops()
    joints = []
    for i, jn in enumerate(names):
        row = rows[i] if i < len(rows) else None
        ref, problem = zero_reference(arm, i, row)
        joints.append(joint_record(jn, row, ref, problem))
        if problem:
            code, text, numbers = problem
            found.fail(code, '%s (%s): %s' % (row['module'] if row else '-', jn, text),
                       **numbers)
    found.numbers['joints_with_zero_reference'] = sum(1 for j in joints if j['zero_reference'])
    found.numbers['joints'] = len(names)
    found.information.update(joints=joints, four_rotor_positions=FOUR_POSITIONS)
    if any((j['zero_reference'] or '').startswith('the index notch') for j in joints):
        found.not_covered.append('an index notch is judged as drawn (on its pad\'s rim, and its '
                                 'stator mark where the dump draws one), not as cut: the mark is '
                                 'not in exo-joint.md and the zero is read on the built arm')
    return found


def zero_reference(arm, i, row):
    """(what fixes joint i's zero, None), or (None, (code, why, numbers)) when nothing does."""
    if row is None:
        return None, ('R2b no zero reference', 'the joint has no module', {})
    ref, stop_problem = stop_reference(row)
    if ref:
        return ref, None
    ref, notch_problem = notch_reference(arm, i)
    if ref:
        return ref, None
    code, text, numbers = stop_problem
    return None, (code, '%s; %s' % (text, notch_problem), numbers)


def stop_reference(row):
    """(the stop contact, None) when the stop holds the joint, else (None, (code, why,
    numbers)) named by its stop state (checker.common.stops.STOP_STATES: the URDF limits are
    not needed to find a zero)."""
    state, carrier = row['stop_state'], row['carrier']
    if state == HELD:
        return 'the stop contact of %s at %+.3f deg' % (carrier, row['contacts_deg'][0]), None
    if state == FREE:
        return None, ('R2b no zero reference', 'no stop on its rotor', {})
    if state == NOT_SOLID:
        return None, ('R2b stop is not a solid', 'its stop on %s is no solid: %s'
                      % (carrier, row['stop_problem']), {})
    if state == DETACHED:
        a = row['attachment_mm'] or {}
        return None, ('R2b stop not attached', 'its stop on %s is not on its pad (gap %s mm, '
                      'shared face %.1f mm2)' % (carrier, _mm(a.get('gap')),
                                                 a.get('contact_mm2') or 0.0),
                      {'gap_mm': a.get('gap'), 'contact_mm2': a.get('contact_mm2')})
    if state == NOT_ENGAGED:
        e = row['engagement_mm']
        return None, ('R2b stop does not engage', 'its stop on %s engages the joint stop %.2f '
                      'mm radially and %.2f mm axially (need %.1f each)'
                      % (carrier, e['radial'], e['axial'], STOP_ENGAGE_MIN_MM),
                      {'radial_mm': e['radial'], 'axial_mm': e['axial'],
                       'need_mm': STOP_ENGAGE_MIN_MM})
    if state == BLOCKED:
        return None, ('R2b stop has no contact angle', 'its stop blocks on %s overlap all the '
                      'way round: no angle where they meet' % carrier, {})
    return None, ('R2b no zero reference', 'its URDF joint is %s: no turning zero' % state, {})


def notch_reference(arm, i):
    """(the notch, None) when the planned part on module i's rotor (by module index) carries a
    valid index notch, else (None, why not)."""
    part, _stop, placement = stop_carrier(arm.model, i)
    if part is None:
        return None, 'no planned part on its rotor carries an index notch'
    if part.get('status') != 'planned' or placement != 'frame_a':
        return None, '%s, the part for its rotor, is not planned there' % part.get('name')
    if 'index' not in part or part['index'] is None:
        return None, 'no index notch on %s' % part.get('name')
    bad = notch_problem(part['index'])
    if bad:
        return None, 'the index record of %s is no notch: %s' % (part.get('name'), bad)
    bad = notch_geometry_problem(part['index'], part.get('pad'))
    if bad:
        return None, 'the index notch of %s is not drawn on its pad: %s' % (part.get('name'),
                                                                            bad)
    bad = stator_mark_problem(part['index'], arm.model.rotor_turn_deg(part) or 0.0)
    if bad:
        return None, 'the index notch of %s reads against no mark: %s' % (part.get('name'), bad)
    return 'the index notch of %s at %+.1f deg (%s)' % (
        part['name'], finite(part['index']['angle_deg']), part['index']['kind']), None


def stator_mark_problem(index, turn_deg):
    """None when the notch's partner mark on the stator (`stator_mark`, generator v5,
    EXO-916 3) is drawn where the notch reads it: at the notch's angle in the module frame (its
    record's angle turned by the rotor position its part sits in) within MARK_AGREE_DEG, cutting
    the stator's rim (r_in < the stator's radius <= r_out, a width over 0) within the stator's
    z range. A notch without a mark is no reference (EXO-1001): the notch turns with its link,
    and the documented module's stator carries no fixed mark of its own to read it against."""
    mark = index.get('stator_mark')
    if mark is None:
        return ('the record draws no stator mark: the notch turns with its link and nothing '
                'fixed on the stator reads it')
    if not isinstance(mark, dict):
        return 'its stator mark is not a record (%r)' % (mark,)
    v = dict((k, finite(mark.get(k))) for k in ('angle_deg', 'r_in', 'r_out', 'width'))
    z = mark.get('z')
    z = [finite(x) for x in z] if isinstance(z, (list, tuple)) and len(z) == 2 else None
    if None in v.values() or not z or None in z:
        return 'its stator mark is not drawn (not finite numbers)'
    off = abs((v['angle_deg'] - finite(index['angle_deg']) - turn_deg + 180.0) % 360.0 - 180.0)
    if off > MARK_AGREE_DEG:
        return ('its stator mark is %.6g deg from where the notch stands at the zero (the notch '
                'at %.6g deg, its part turned %.0f deg on the rotor)'
                % (off, finite(index['angle_deg']), turn_deg))
    r_st, z_st = DOC_MODULE['stator_r'], DOC_MODULE['stator_z']
    if not v['r_in'] < r_st <= v['r_out'] or not v['width'] > 0.0:
        return ('its stator mark r %.3g to %.3g mm, %.3g mm wide, does not cut the stator rim at '
                'r %.3g' % (v['r_in'], v['r_out'], v['width'], r_st))
    if not min(max(z), z_st[1]) - max(min(z), z_st[0]) > 0.0:
        return ('its stator mark z %.3g to %.3g mm misses the stator (z %.3g to %.3g)'
                % (min(z), max(z), z_st[0], z_st[1]))
    return None


def notch_problem(index):
    """None when an index record is a supported physical feature (its kind begins with
    INDEX_FEATURE) at a finite angle, else what it lacks."""
    if not isinstance(index, dict):
        return 'not a record (%r)' % (index,)
    kind = index.get('kind')
    if not isinstance(kind, str) or not kind.startswith(INDEX_FEATURE):
        return 'its kind %r is not %s' % (kind, INDEX_FEATURE)
    if finite(index.get('angle_deg')) is None:
        return 'its angle %r is not a finite number' % (index.get('angle_deg'),)
    return None


def notch_geometry_problem(index, pad):
    """None when the notch is drawn (NOTCH_FIELDS, finite numbers) and cuts its part's pad rim:
    r_in < the pad's radius <= r_out, a width over 0, a z range sharing depth with the pad's;
    else what it lacks. The dump's notch is measured, never its label (EXO-845 W4: a record
    of kind and angle alone gave Kinova Gen3's continuous A1 its zero)."""
    v = dict((k, finite(index.get(k))) for k in NOTCH_FIELDS if k != 'z')
    z = index.get('z')
    z0, z1 = (finite(z[0]), finite(z[1])) if isinstance(z, (list, tuple)) and len(z) == 2 \
        else (None, None)
    missing = [k for k, x in v.items() if x is None] + ([] if None not in (z0, z1) else ['z'])
    if missing:
        return 'no drawn notch (%s not given as finite numbers)' % ', '.join(missing)
    pr = finite(pad.get('r')) if isinstance(pad, dict) else None
    pz = pad.get('z') if isinstance(pad, dict) else None
    pz = (finite(pz[0]), finite(pz[1])) if isinstance(pz, (list, tuple)) and len(pz) == 2 \
        else (None, None)
    if pr is None or None in pz:
        return 'its pad has no radius and z range to cut'
    if not v['r_in'] < pr <= v['r_out'] or not v['width'] > 0.0:
        return ('r %.3g to %.3g mm, %.3g mm wide, does not cut the pad rim at r %.3g'
                % (v['r_in'], v['r_out'], v['width'], pr))
    if not min(z1, max(pz)) - max(z0, min(pz)) > 0.0:
        return 'z %.3g to %.3g mm misses the pad (z %.3g to %.3g)' % (z0, z1, min(pz), max(pz))
    poly, _source = outline_polygon(pad)
    if poly:                                  # a pad cut by its chord: the notch on its rim
        a = math.radians(finite(index.get('angle_deg')) or 0.0)
        half = v['width'] / 2.0 / pr
        rim = Polygon(poly).buffer(NOTCH_ON_RIM_TOL_MM)
        if not all(rim.contains(Point(pr * math.cos(a + d), pr * math.sin(a + d)))
                   for d in (-half, 0.0, half)):
            return ('at %.3g deg its pad\'s rim is cut away by the pad\'s chord: it cuts nothing'
                    % math.degrees(a))
    return None


def joint_record(jn, row, ref, problem):
    """What 2b reports for one joint (information)."""
    out = {'joint': jn, 'zero_reference': ref, 'why': problem[1] if problem else None}
    if row is not None:
        for k in ('module', 'stop_state', 'travel_state', 'sign', 'declared_sign',
                  'engagement_mm', 'attachment_mm', 'carrier', 'rotor_turn_deg',
                  'joint_stop_source'):
            out[k] = row.get(k)
    return out


def _mm(v):
    return 'none' if v is None else '%.2f' % v
