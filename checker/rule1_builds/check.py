"""Rule 1, Builds: every link gets built.

The plan the unmodified generator returned within the budget is complete and valid. `check(arm)`
asks, in the order of README.md ("Exact definition"):

  1. plan_for_this_urdf           the dump holds a plan, made for the URDF judged
  2. generator_ran_unmodified     no crash, no plan rescued by the adapter's seed, no timeout
  3. documented_module            the module planned for is the documented module
  4. one_module_per_arm_joint     one module per corpus arm joint
  5. links_on_consecutive_modules every planned link sits on a rotor and under the next stator
  6. one_link_per_joint_pair      every pair of consecutive arm joints joined by exactly one link
  7. each_link_one_body           each of those links is one connected body reaching both its
                                  interfaces (the link sub-checks a to h below)
  8. planned_end_link_valid       an end link the version plans: not refused, on the last rotor,
                                  one body with its mount

Steps 4 to 8 measure the plan's geometry (checker.common.model, the checker's own module
dimensions); without a plan for this URDF, step 1 has already failed. What the planner says of
its own plan (failure list, refusal list, plan status, coverage, labels a and b) never decides.
The search status and the provenance are information. Measurements: link_body.py; run records:
provenance.py. Ported from scorer-3 (tools/score_arm.py at df7949b, `rule1`, `connectivity`,
`own_module_hits`, `end_link_problem`); what differs is listed in README.md ("Parity").
"""
import collections

from ..common.dump import end_link, planned_links, refused_links
from ..common.module import module_differences
from ..common.results import FAIL, PASS, Reason, RuleResult
from . import link_body
from .provenance import PLAN_STATUSES, crash_messages, provenance, rescued_by_seed

RULE = 1
TITLE = 'Builds'

# ---- tolerances (README "Tolerances") ----
CONNECT_TOL_MM = 1e-3         # consecutive centre line segments meet; arc points on their radius;
                              # the rotor pad on the rotor face; the end link's mount on its pad
TANGENT_TOL_DEG = 0.5         # the centre line turns at most this where segments meet (a bend
                              # must be an arc)
SECTION_TOL_DEG = 0.1         # the planned section vs the swept one at every segment end
CONNECT_OVERLAP_MM = 0.5      # two pieces of one link share material if they overlap by this
FRAME_TOL = 1e-6              # a plate frame is a rotation: R R^T = I and det R = +1 within this
PLATE_SEAT_TOL_MM = 0.1       # the plate's mating face vs the stator underside at the inserts

# ---- failure reasons (README "Failure reasons"); the code is what the card counts ----
REASONS = {
    'R1 no plan': 'the dump holds no plan (status crash / no_plan / running, no modules or no '
        'link list)',
    'R1 plan made for another URDF': 'the dump\'s urdf_sha256 is not the URDF judged',
    'R1 crash': 'the unmodified generator raised (status crash, a crashed sign combination or '
        'a crash record)',
    'R1 crash: first-joint seed (first_hint, EXO-524)': 'the plan exists only because the '
        'adapter seeded the first module; the unmodified generator crashes on this arm',
    'R1 timeout': 'the planner was killed at the hard wall-clock limit',
    'R1 module dimensions differ from the doc': 'the module the plan was made for is not the '
        'documented module (checker.common.module.module_differences)',
    'R1 modules do not match the arm joints': 'not one module per corpus arm joint',
    'R1 link refused': 'a pair of consecutive modules has no planned link and a link was refused',
    'R1 link missing': 'a pair of consecutive modules has no link at all',
    'R1 extra link': 'more than one link joins the same two modules',
    'R1 link not between consecutive modules': 'a link (or the end link) sits on no rotor, on '
        'no stator, or joins modules that are not consecutive arm joints (measured, labels not '
        'read)',
    'R1 link not one connected body': 'a link is not one body reaching both interfaces: broken '
        'centre line, sharp corner, section off the swept one, no material join, plate frame '
        'not a rotation, plate off the stator, pad off the rotor face, runs into the module it '
        'lands on; or the end link\'s pad is off the rotor face or its mount does not stand on '
        'its pad',
    'R1 end link refused': 'the version plans an end link and refused it',
}

# ---- numbers this rule reports (README "Numbers") ----
NUMBERS = ('links_planned', 'links_needed', 'end_link')

END_LINK_NONE = 'none planned (rule 2c)'
END_LINK_INVALID = 'invalid'
END_LINK_VALID = 'planned and valid'

NOT_COVERED = (
    'plan level: a link "builds" when its planned geometry is one connected body on its two '
    'modules; no CAD is made and nothing is printed (the Fusion path does not draw the end link '
    'yet, Codex EXO-596)',
    'proxies, not solids: fillets, labels and counterbores are not modelled; overlaps under '
    '0.1 mm are not counted',
    'the end link\'s pose against the robot\'s flange is rule 2 (2c), not rule 1',
)

# A problem that keeps one link from being one body: sentences ('; ' joined) and their numbers.
Problem = collections.namedtuple('Problem', 'text numbers')

# One planned link as rule 1 found it: its record, the measured (pad module, plate module),
# whether those are two consecutive arm joints, and (only then) its problems as a body.
Surveyed = collections.namedtuple('Surveyed', 'link pad_module plate_module between problems')


def check(arm):
    """Rule 1 on one loaded arm (checker.common.arm.LoadedArm): the eight steps above."""
    reasons = (plan_for_this_urdf(arm)
               + generator_ran_unmodified(arm)
               + documented_module(arm))
    links, end = [], []
    if arm.model is not None:                   # a plan for this URDF: measure its geometry
        links = survey_links(arm)
        end = planned_end_link_valid(arm)
        reasons += (one_module_per_arm_joint(arm)
                    + links_on_consecutive_modules(links)
                    + one_link_per_joint_pair(arm, links)
                    + each_link_one_body(links)
                    + end)
    return RuleResult(RULE, TITLE, FAIL if reasons else PASS, reasons,
                      numbers=rule_numbers(arm, links, end), not_checked=NOT_COVERED,
                      information=rule_information(arm, links))


# ---- 1. a plan for this URDF ----

def plan_for_this_urdf(arm):
    """The dump holds a plan (status complete or partial, modules and a link list), made for
    the URDF judged (its urdf_sha256)."""
    d = arm.dump
    out = []
    if d.get('status') not in PLAN_STATUSES or not d.get('modules') or d.get('links') is None:
        out.append(Reason('R1 no plan', 'no plan (status %s, %d modules, %s)' % (
            d.get('status'), len(d.get('modules') or []),
            'no link list' if d.get('links') is None else '%d links' % len(d['links'])),
            {'status': d.get('status'), 'modules': len(d.get('modules') or [])}))
    if arm.urdf_mismatch:
        out.append(Reason('R1 plan made for another URDF', arm.urdf_mismatch,
                          {'dump_urdf_sha256': d.get('urdf_sha256'),
                           'urdf_sha256': arm.urdf_sha256}))
    return out


# ---- 2. the unmodified generator ran ----

def generator_ran_unmodified(arm):
    """No plan rescued by the adapter's first-module seed, no crash, not killed at the hard
    wall-clock limit (arm.timeout_s)."""
    out = []
    if rescued_by_seed(arm.dump):
        out.append(Reason('R1 crash: first-joint seed (first_hint, EXO-524)',
                          'crash: the unmodified planner raises in first_hint on this arm '
                          '(EXO-524); the plan judged was made with the adapter\'s seed',
                          {'seed_events': len((arm.dump.get('seed') or {}).get('events') or [])}))
    crashes = crash_messages(arm.dump)
    if crashes:
        out.append(Reason('R1 crash', 'crash: %s' % '; '.join(crashes),
                          {'crashes': len(crashes)}))
    if arm.timeout_s:
        out.append(Reason('R1 timeout', 'timeout: the planner was stopped at %.0f s (hard '
                          'limit); the plan judged is the best one written before that'
                          % arm.timeout_s, {'killed_at_s': arm.timeout_s}))
    return out


# ---- 3. the documented module ----

def documented_module(arm):
    """The module record the plan was made for agrees with the checker's own dimensions
    (checker.common.module); judged when the dump holds modules."""
    d = arm.dump
    if not d.get('modules'):
        return []
    diffs = module_differences(d['module']) if d.get('module') else \
        ['the dump gives no module dimensions']
    if not diffs:
        return []
    return [Reason('R1 module dimensions differ from the doc',
                   'the module the plan was made for is not the documented module '
                   '(.knuth/docs/exo-joint.md): %s' % '; '.join(diffs[:6]),
                   {'fields_differing': len(diffs)})]


# ---- 4. one module per arm joint ----

def one_module_per_arm_joint(arm):
    """As many modules as the corpus entry has arm joints."""
    n, joints = arm.model.n, len(arm.entry['arm_joints'])
    if n == joints:
        return []
    return [Reason('R1 modules do not match the arm joints',
                   '%d modules for %d arm joints' % (n, joints),
                   {'modules': n, 'arm_joints': joints})]


# ---- where every planned link sits (measured once, used by steps 5 to 7) ----

def survey_links(arm):
    """Every planned link, in dump order: its measured (pad module, plate module) and, when
    those are two consecutive arm joints, the problems that keep it from being one body."""
    out = []
    for L in planned_links(arm.dump):
        ia, ib = arm.model.link_module(L)
        between = consecutive_arm_joints(arm, ia, ib)
        problems = one_body_problems(L, arm.model, ia, ib) if between else []
        out.append(Surveyed(L, ia, ib, between, problems))
    return out


def consecutive_arm_joints(arm, ia, ib):
    """Are modules ia and ib two consecutive arm joints, i and i + 1 (count from the corpus
    entry, never from the dump)?"""
    return ia is not None and ib == ia + 1 and ib < len(arm.entry['arm_joints'])


def joint_pairs(arm, links):
    """{(i, i + 1): [names of the links placed there]} for every pair of consecutive arm
    joints."""
    pairs = dict(((i, i + 1), []) for i in range(len(arm.entry['arm_joints']) - 1))
    for s in links:
        if s.between:
            pairs[(s.pad_module, s.plate_module)].append(s.link['name'])
    return pairs


# ---- 5. every planned link between consecutive modules ----

def links_on_consecutive_modules(links):
    """Each planned link's pad sits on a module's rotor and its plate under the next arm
    joint's stator (measured: checker.common.model.Model.locate; labels a, b not read)."""
    out = []
    for s in links:
        if s.between:
            continue
        ia, ib = s.pad_module, s.plate_module
        why = ('its pad sits on no module rotor' if ia is None else
               'its plate sits under no module stator' if ib is None else
               'it joins module %d to module %d, not two consecutive arm joints'
               % (ia + 1, ib + 1))
        out.append(Reason('R1 link not between consecutive modules',
                          '%s: %s' % (s.link['name'], why),
                          {'pad_module': None if ia is None else ia + 1,
                           'plate_module': None if ib is None else ib + 1}))
    return out


# ---- 6. exactly one link per pair of consecutive arm joints ----

def one_link_per_joint_pair(arm, links):
    """Every pair of consecutive arm joints is joined by exactly one planned link. An empty
    pair is 'refused' when the dump refused a link, else 'missing'."""
    refused = [L['name'] for L in refused_links(arm.dump)]
    out = []
    for (i, j), got in sorted(joint_pairs(arm, links).items()):
        if not got:
            out.append(Reason('R1 link refused' if refused else 'R1 link missing',
                              'no link between module %d and module %d%s'
                              % (i + 1, j + 1, ' (a link was refused)' if refused else ''),
                              {'pair': [i + 1, j + 1], 'refused_links': refused}))
        elif len(got) > 1:
            out.append(Reason('R1 extra link', '%d links between module %d and module %d: %s'
                              % (len(got), i + 1, j + 1, ', '.join(got)),
                              {'pair': [i + 1, j + 1], 'links': len(got)}))
    return out


# ---- 7. each link one connected body reaching both its interfaces ----

def each_link_one_body(links):
    """Every link between consecutive arm joints passes the link sub-checks a to h."""
    return [not_one_body('%s not one connected body reaching both pads' % s.link['name'],
                         s.problems, {'pad_module': s.pad_module + 1,
                                      'plate_module': s.plate_module + 1})
            for s in links if s.problems]


def one_body_problems(L, model, ia, ib):
    """The problems of link L from module ia's rotor to module ib's stator (sub-checks a to h,
    in order); [] for a link that is one body reaching both its interfaces."""
    found = (centre_line_continuous(L),                        # a
             no_sharp_corner(L),                               # b
             section_as_planned(L),                            # c
             material_joins_pad_to_plate(L, model, ia),        # d
             plate_frame_is_a_rotation(L),                     # e
             plate_seats_on_stator(L, model, ib),              # f
             pad_on_rotor_face(L),                             # g
             clear_of_landing_module(L, model, ib))            # h
    return [p for p in found if p is not None]


def centre_line_continuous(L):
    """a. Consecutive segments meet, and every arc point lies on its radius, within
    CONNECT_TOL_MM."""
    gaps = [(k, g) for k, g in link_body.centre_line_gaps(L) if g > CONNECT_TOL_MM]
    arcs = [(k, key, e) for k, key, e in link_body.arc_radius_errors(L) if e > CONNECT_TOL_MM]
    if not gaps and not arcs:
        return None
    text = ['centre line breaks %.3f mm between segments %d and %d' % (g, k - 1, k)
            for k, g in gaps]
    text += ['arc %d: %s is %.4f mm off its radius' % (k, key, e) for k, key, e in arcs]
    return Problem('; '.join(text), {
        'centre_line_gap_mm': max([g for _k, g in gaps] or [0.0]),
        'arc_radius_error_mm': max([e for _k, _p, e in arcs] or [0.0]),
        'connect_tol_mm': CONNECT_TOL_MM})


def no_sharp_corner(L):
    """b. The tangent turns at most TANGENT_TOL_DEG where two segments meet: a bend must be an
    arc (a kink is a bend of radius 0, Fable B4)."""
    turns = [(k, a) for k, a in link_body.corner_turns_deg(L) if a > TANGENT_TOL_DEG]
    if not turns:
        return None
    return Problem('; '.join('sharp corner: the centre line turns %.2f deg between segments %d '
                             'and %d (a bend must be an arc)' % (a, k - 1, k) for k, a in turns),
                   {'corner_turn_deg': max(a for _k, a in turns),
                    'tangent_tol_deg': TANGENT_TOL_DEG})


def section_as_planned(L):
    """c. The section the builder sweeps stands within SECTION_TOL_DEG of the planner's own at
    both ends of every segment, and a straight turns its section only by a recorded roll."""
    text, worst = [], 0.0
    for k, kind, a0, a1 in link_body.section_offsets_deg(L):
        if kind == 'line' and a1 - a0 > SECTION_TOL_DEG:
            text.append('straight %d: the exported section turns %.2f deg with no recorded '
                        'roll' % (k, a1 - a0))
        elif max(a0, a1) > SECTION_TOL_DEG:
            text.append('%s %d: the swept section stands %.2f deg from the planned one at its '
                        '%s (the planner checked a section the builder does not make)'
                        % ('straight' if kind == 'line' else 'arc', k, max(a0, a1),
                           'start' if a0 >= a1 else 'end'))
        else:
            continue
        worst = max(worst, a0, a1)
    if not text:
        return None
    return Problem('; '.join(text), {'section_off_deg': worst,
                                     'section_tol_deg': SECTION_TOL_DEG})


def material_joins_pad_to_plate(L, model, ia):
    """d. Pad, ribbon and plate share material (each join overlapping by CONNECT_OVERLAP_MM)
    so that the rotor pad and the landing plate are one component."""
    joins = link_body.material_joins(L, model, ia, CONNECT_OVERLAP_MM)
    if link_body.pad_joins_plate(joins):
        return None
    numbers = dict(('%s_join' % k, v) for k, v in joins.items())
    numbers['connect_overlap_mm'] = CONNECT_OVERLAP_MM
    return Problem('no material joins the rotor pad to the landing plate (pieces must overlap '
                   'by %.1f mm)' % CONNECT_OVERLAP_MM, numbers)


def plate_frame_is_a_rotation(L):
    """e. The plate's frame is a rotation (orthonormal, det +1, within FRAME_TOL): a reflected
    frame places the mirror image of the outline the plan was checked with (Codex EXO-596)."""
    err, det = link_body.rotation_errors(L['plate']['R'])
    if err <= FRAME_TOL and abs(det - 1.0) <= FRAME_TOL:
        return None
    return Problem('the plate frame is not a rotation (det %.3f, R R^T off the identity by '
                   '%.2e): its outline would be built mirrored or distorted' % (det, err),
                   {'plate_frame_det': det, 'plate_frame_orthonormal_error': err,
                    'frame_tol': FRAME_TOL})


def plate_seats_on_stator(L, model, ib):
    """f. The plate's mating face lies on module ib's stator underside within
    PLATE_SEAT_TOL_MM at the three inserts it is screwed to."""
    off = link_body.plate_seat_offset_mm(L, model, ib)
    if off <= PLATE_SEAT_TOL_MM:
        return None
    return Problem('the plate mating face stands %.3f mm off the stator underside at an insert '
                   '(need %.1f)' % (off, PLATE_SEAT_TOL_MM),
                   {'plate_seat_offset_mm': off, 'plate_seat_tol_mm': PLATE_SEAT_TOL_MM})


def pad_on_rotor_face(L):
    """g. The rotor pad's underside is on the rotor face: pad z starts at 0 within
    CONNECT_TOL_MM (a link and the end link alike)."""
    z = min(L['pad']['z'])
    if abs(z) <= CONNECT_TOL_MM:
        return None
    return Problem('the rotor pad does not sit on the rotor face (z %.3f)' % z,
                   {'pad_underside_z_mm': z, 'connect_tol_mm': CONNECT_TOL_MM})


def clear_of_landing_module(L, model, ib):
    """h. The link does not run into the module it lands on: every part of it against that
    module's stator and joint stop, and every part but the plate against the actuator where it
    stands below the plate, at home, nothing exempt."""
    hits = link_body.landing_module_hits(L, model, ib)
    if not hits:
        return None
    return Problem('; '.join('%s runs into %s, the module it lands on' % h for h in hits),
                   {'landing_module_hits': ['%s x %s' % h for h in hits]})


# ---- 8. an end link the version plans ----

def planned_end_link_valid(arm):
    """A version that plans no end link is judged by rule 2 (2c) alone. One it plans must not
    be refused, must sit on the last arm joint's rotor, and must be one body: its pad on the
    rotor face (g) and its mount block standing on its pad within CONNECT_TOL_MM."""
    E = end_link(arm.dump)
    if E is None:
        return []
    name = E.get('name') or 'end link'
    if E.get('status') != 'planned':
        return [Reason('R1 end link refused', 'end link refused: %s' % (E.get('reason') or '?'),
                       {'end_link': name})]
    last = len(arm.entry['arm_joints']) - 1
    if arm.model.end_link is None or arm.model.end_attach != last:
        return [Reason('R1 link not between consecutive modules',
                       'the end link\'s pad sits on no rotor or not on the last joint\'s',
                       {'pad_module': None if arm.model.end_attach is None
                        else arm.model.end_attach + 1, 'last_module': last + 1})]
    problems = [p for p in (pad_on_rotor_face(E), mount_on_pad(E)) if p is not None]
    if not problems:
        return []
    return [not_one_body('%s not one connected body' % name, problems, {})]


def mount_on_pad(E):
    """The end link's mount block stands on its pad: its lowest face at the pad's top and every
    vertex within the pad radius, within CONNECT_TOL_MM."""
    m = link_body.mount_on_pad_mm(E)
    if m is None:
        return Problem('the end link has no mount block', {})
    gap, overhang = m
    if gap <= CONNECT_TOL_MM and overhang <= CONNECT_TOL_MM:
        return None
    return Problem('the end link\'s mount block does not stand on its pad (%.3f mm above its '
                   'top face, %.3f mm beyond its radius)' % (max(gap, 0.0), max(overhang, 0.0)),
                   {'mount_gap_mm': gap, 'mount_overhang_mm': overhang,
                    'connect_tol_mm': CONNECT_TOL_MM})


def not_one_body(what, problems, numbers):
    """The 'R1 link not one connected body' reason of one link (or the end link): every problem
    in its text, their numbers merged with `numbers`."""
    numbers = dict(numbers)
    for p in problems:
        numbers.update(p.numbers)
    return Reason('R1 link not one connected body',
                  '%s: %s' % (what, '; '.join(p.text for p in problems)), numbers)


# ---- numbers and information ----

def rule_numbers(arm, links, end_reasons):
    """links_planned (pairs of consecutive arm joints joined by exactly one placed link),
    links_needed (arm joints minus one), end_link (none planned, invalid, planned and valid)."""
    planned = sum(1 for got in joint_pairs(arm, links).values() if len(got) == 1)
    if end_link(arm.dump) is None:
        end = END_LINK_NONE
    else:
        end = END_LINK_INVALID if (arm.model is None or end_reasons) else END_LINK_VALID
    return {'links_planned': planned,
            'links_needed': max(0, len(arm.entry['arm_joints']) - 1), 'end_link': end}


def rule_information(arm, links):
    """Beside the verdict, never part of it: the provenance (native or rescued, finished or
    stopped by the budget, the search record), one row per link record in dump order (status,
    measured modules 0-based, problems) and the model's notes."""
    by_id = dict((id(s.link), s) for s in links)
    rows = []
    for L in arm.dump.get('links') or []:
        row = {'name': L.get('name'), 'status': L.get('status')}
        s = by_id.get(id(L))
        if s is None:
            row['reason'] = (L.get('reason') or '')[:300]
        else:
            row['modules'] = [s.pad_module, s.plate_module]
            row['connected'] = s.between and not s.problems
            row['problems'] = [p.text for p in s.problems]
        rows.append(row)
    return {'provenance': provenance(arm.dump), 'links': rows,
            'model_notes': list(arm.model.notes) if arm.model is not None else []}
