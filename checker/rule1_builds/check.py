"""Rule 1, Builds: every link gets built.

The plan the unmodified generator returned is complete and valid. `check(arm)` runs these
steps in this order (README.md, "Exact definition"); each finding is a named reason:

   1. dump_holds_a_plan            status complete or partial, modules, a link list
   2. made_for_this_urdf           the dump's URDF hash is this URDF's (else NOT CHECKED)
   3. run_records_present          the seed and solve records exist (else NOT CHECKED)
   4. generator_ran_as_shipped     no seed rescue, no crash, the plan returned by the run
   5. plan_records_valid           frames are rotations, records readable
   6. documented_dimensions        the module record, every pad and plate, as documented
   7. module_count_matches         one module per corpus arm joint
   8. no_link_refused              no link record refused
   9. links_on_consecutive_modules every planned link measured onto two consecutive joints
  10. one_link_per_joint_pair      every pair of consecutive arm joints joined exactly once
  11. each_link_one_body           each placed link passes the sub-checks a to g below
  12. planned_end_link_valid       an end link the version plans: placed, one body, clear;
                                   a second body (a cup) one body, seated on its pad

Steps 9 to 12 measure the plan's geometry (checker.common.model, the checker's own module
dimensions) and run only when there is a model; without one, step 1, 2 or 5 has said why.
What the planner says of its own plan (refusal list, plan status, coverage, labels) is never
read; the budget, the search status and the provenance are information. Verdict: FAIL on any
failure; else NOT CHECKED when step 2 or 3 could not establish what the plan is; else PASS.
Measurements: link_body.py; run records: run_records.py; connectivity, corners, arcs, frames
and placement: checker.common (material, ribbon, validate, model, arm).
"""
import collections

from ..common.dump import end_link
from ..common.model import INVALID_FRAME, MALFORMED, NO_FRAME_A, UNPLACED
from ..common import mount
from ..common.material import CONTACT_MIN_MM2, join_width_mm, one_connected_body
from ..common.module import MODULE_MATCH_TOL, module_differences
from ..common.results import FAIL, NOT_CHECKED, PASS, Reason, RuleResult
from ..common.ribbon import path_turns_deg
from ..common.validate import DUMP, MISSING
from . import link_body
from .run_records import (crash_messages, died, holds_a_plan, interim, missing_records,
                          provenance, rescued_by_seed)

RULE = 1
TITLE = 'Builds'

# ---- tolerances (README "Implementation choices") ----
CONNECT_TOL_MM = 1e-3         # consecutive centre line segments meet; an arc's declared end,
                              # centre and radius agree with its three points
TANGENT_TOL_DEG = 0.5         # the centre line turns at most this where segments meet (a bend
                              # must be an arc)
SECTION_TOL_DEG = 0.1         # the planned section vs the swept one at every segment end
CONNECT_OVERLAP_MM = 1.0      # two pieces of one part are one body where they share this much
                              # material (a 0.7 mm sliver is not a join; stored joins >= 1.86)
PLATE_SEAT_TOL_MM = 0.1       # the plate's mating face vs the stator underside at the inserts
DIMENSION_TOL_MM = MODULE_MATCH_TOL   # a pad's or plate's z vs the documented module (1e-3)

# ---- failure reasons (README "Failure reasons"); the code is what the card counts ----
REASONS = {
    'R1 no plan': 'the dump holds no plan: status not complete or partial, no modules, or no '
        'link list',
    'R1 URDF not verified': 'NOT CHECKED: the dump\'s urdf_sha256 is missing or is not the URDF '
        'judged (checker.common.arm.urdf_identity)',
    'R1 run record missing': 'NOT CHECKED: the seed or solve record the adapter always writes '
        'is absent, so nothing says how the plan was made',
    'R1 rescued by the adapter seed': 'the plan exists only because the adapter seeded the '
        'first module; the unmodified generator crashes on this arm (EXO-524)',
    'R1 crash': 'the generator raised: status crash or a crashed sign combination',
    'R1 plan not returned': 'the plan judged is not the one the generator returned: the run was '
        'killed, its process died, or the dump is a candidate written while the search ran',
    'R1 plan record invalid': 'a frame is no rotation, an axis sign not +1 or -1, a module\'s '
        'joint stop no block on its stator, or a record cannot be read '
        '(checker.common.arm.LoadedArm.plan_problems)',
    'R1 module dimensions differ from the doc': 'the module record the plan was made for is not '
        'the documented module (checker.common.module.module_differences)',
    'R1 part dimensions differ from the doc': 'a pad is not z 0 to rotor_pad_t, or a plate not '
        'plate_z, of the documented module',
    'R1 modules do not match the arm joints': 'not one module per corpus arm joint',
    'R1 link refused': 'a link record is refused',
    'R1 link not between consecutive modules': 'a planned link (or the end link) is not measured '
        'onto two consecutive arm joints (or the last joint\'s rotor): no frame_a, a pad on no '
        'rotor, a plate under no stator, modules not consecutive',
    'R1 link missing': 'a pair of consecutive arm joints has no link placed on it',
    'R1 extra link': 'more than one link is placed on the same pair of consecutive arm joints',
    'R1 centre line broken': 'a. consecutive segments do not meet, or an arc is not the arc '
        'through its three points',
    'R1 sharp corner': 'b. the centre line turns more than TANGENT_TOL_DEG where segments meet',
    'R1 section not the one swept': 'c. the planner\'s section differs from the swept one',
    'R1 link not one connected body': 'd. the printed pieces (pad, top, stop, ribbon, plate, '
        'mount) after the cuts are not one body sharing CONNECT_OVERLAP_MM, or an interface has '
        'no material',
    'R1 plate not seated': 'e. the plate\'s mating face is off the stator underside at an insert',
    'R1 link runs into its own module': 'f. a link runs into the module it lands on; g. a link '
        '(or the end link) into the module it turns on, the pairs meant to touch excepted',
    'R1 end link refused': 'the version plans an end link and refused it',
    'R1 second body not seated': 'the end link\'s second printed body (generator v5\'s cup) '
        'shares less than material.CONTACT_MIN_MM2 of face with its pad',
}
NOT_CHECKED_CODES = ('R1 URDF not verified', 'R1 run record missing')

# ---- numbers this rule reports (README "Numbers") ----
NUMBERS = ('links_planned', 'links_needed', 'end_link')
END_LINK_NONE = 'none planned (rule 2c)'
END_LINK_NOT_MEASURED = 'not measured (no model)'
END_LINK_INVALID = 'invalid'
END_LINK_VALID = 'planned and valid'
END_RECORD = 'end_link'       # the `record` number of a reason about the end link

# plan_problems another step owns, by the problem's fields (checker.common.validate.Problem): a
# missing top-level field (steps 1, 2, 3, 6; the failure list is explanation only), a missing
# frame_a (step 9), missing labels, joint names and link ends (never read here)
OWNED_FIELDS = ('frame_a', 'label', 'joint', 'name', 'a', 'b')

NOT_COVERED = (
    'plan level: a link "builds" when its planned geometry is one connected body on its two '
    'modules; no CAD is made and nothing is printed (the Fusion path does not draw the end link '
    'yet, Codex EXO-596)',
    'proxies, not solids: holes, counterbores, fillets and the actuator opening cut through a '
    'ribbon are not modelled; overlaps under 0.1 mm are not counted',
    'the end link\'s mount pose, face and holes are rule 2 (2c); the budget is not judged',
)

# One planned link record, measured: its record, index in the dump's link list, how its pad was
# placed (checker.common.model placement state), the measured (pad, plate) modules, and whether
# those are two consecutive arm joints.
Placed = collections.namedtuple('Placed', 'record index state pad_module plate_module between')
Placement = collections.namedtuple('Placement', 'links pairs')


def check(arm):
    """Rule 1 on one loaded arm (checker.common.arm.LoadedArm): the twelve steps, in order."""
    reasons = (dump_holds_a_plan(arm.dump)                       # 1
               + made_for_this_urdf(arm)                         # 2
               + run_records_present(arm.dump)                   # 3
               + generator_ran_as_shipped(arm)                   # 4
               + plan_records_valid(arm)                         # 5
               + documented_dimensions(arm.dump)                 # 6
               + module_count_matches(arm)                       # 7
               + no_link_refused(arm.dump))                      # 8
    placement = None
    if arm.model is not None:
        placement = place_links(arm)
        reasons += (links_on_consecutive_modules(placement)      # 9
                    + one_link_per_joint_pair(placement)         # 10
                    + each_link_one_body(arm.model, placement)   # 11
                    + planned_end_link_valid(arm))               # 12
    return result_of(arm, reasons, placement)


# ---- 1 to 4: the plan and how it was made ----

def dump_holds_a_plan(dump):
    """1. The dump holds a plan (run_records.holds_a_plan, the one definition)."""
    if holds_a_plan(dump):
        return []
    links = dump.get('links')
    return [Reason('R1 no plan', 'no plan (status %s, %d modules, %s)' % (
        dump.get('status'), len(dump.get('modules') or []),
        '%d links' % len(links) if isinstance(links, list) else 'no link list'),
        {'status': dump.get('status'), 'modules': len(dump.get('modules') or [])})]


def made_for_this_urdf(arm):
    """2. The dump's urdf_sha256 is the hash of the URDF judged (checker.common.arm
    urdf_identity); anything else is NOT CHECKED, never a pass and never 'no plan'."""
    if arm.urdf_verified:
        return []
    return [Reason('R1 URDF not verified', arm.urdf_identity_why,
                   {'urdf_identity': arm.urdf_identity})]


def run_records_present(dump):
    """3. The seed and solve records the adapter always writes are there (without them the
    rescue and the crash cannot be judged: NOT CHECKED, never 'native')."""
    missing = missing_records(dump)
    if not missing:
        return []
    return [Reason('R1 run record missing', 'no %s record: nothing says how the plan was made'
                   % ' or '.join(missing), {'missing': missing})]


def generator_ran_as_shipped(arm):
    """4. The generator ran unmodified and returned this plan: no plan rescued by the adapter's
    first-module seed (the seed record), no crash (status, solve.crashes), and the plan is the
    run's returned result: the run was not killed (arm.timeout_s), its process did not die
    (arm.returncode, run_records.died: any exit status but 0 in its run record) and the dump is
    not a candidate written while the search ran (run_records.interim). The budget is not
    judged."""
    d, out = arm.dump, []
    if rescued_by_seed(d):
        seed = d['seed']
        out.append(Reason('R1 rescued by the adapter seed', 'the unmodified generator raises in '
                          'first_hint on this arm (EXO-524); the plan judged was made with the '
                          'adapter\'s seed', {'seed_events': len(seed.get('events') or []),
                                              'crash_without_seed': bool(
                                                  seed.get('crash_without_seed'))}))
    crashes = crash_messages(d)
    if crashes:
        out.append(Reason('R1 crash', 'crash: %s' % '; '.join(crashes),
                          {'crashes': len(crashes)}))
    if arm.timeout_s or died(arm.returncode) or interim(d):
        why = ('the run was killed at %.0f s' % arm.timeout_s if arm.timeout_s else
               'the planner process died (exit status %d in its run record)' % arm.returncode
               if died(arm.returncode) else
               'the dump is a candidate written while the search ran (its solve record never '
               'says how the search ended)')
        out.append(Reason('R1 plan not returned', why, {'killed_at_s': arm.timeout_s,
                                                       'returncode': arm.returncode,
                                                       'interim': interim(d)}))
    return out


# ---- 5 to 8: the records, the dimensions, the counts ----

def plan_records_valid(arm):
    """5. Every frame of the plan is a rotation, every axis sign +1 or -1, every module's own
    joint stop a block on its stator, every record readable (checker.common.arm.LoadedArm
    .plan_problems), except what another step owns (`owned_elsewhere`)."""
    return [Reason('R1 plan record invalid', '%s: %s' % (p.where, p.what), {'where': p.where})
            for p in arm.plan_problems() if not owned_elsewhere(p)]


def owned_elsewhere(problem):
    """Is this plan problem judged by another step: a missing top-level field of the dump, or
    a missing field of OWNED_FIELDS of a record?"""
    return problem.kind == MISSING and (problem.record == DUMP or problem.field in OWNED_FIELDS)


def documented_dimensions(dump):
    """6. The plan is made for the documented module: its module record agrees with the
    checker's own (checker.common.module.module_differences; no record fails), and every
    planned pad and plate is the documented one within DIMENSION_TOL_MM (a 1 mm plate fails)."""
    if not dump.get('modules'):
        return []
    out = []
    diffs = module_differences(dump['module']) if dump.get('module') else \
        ['the dump gives no module record']
    if diffs:
        out.append(Reason('R1 module dimensions differ from the doc',
                          'the module the plan was made for is not the documented module '
                          '(.knuth/docs/exo-joint.md): %s' % '; '.join(diffs[:6]),
                          {'fields_differing': len(diffs)}))
    for index, rec in planned_records(dump):
        for part, off in sorted(link_body.dimension_offsets_mm(rec).items()):
            if off > DIMENSION_TOL_MM:
                out.append(Reason('R1 part dimensions differ from the doc',
                                  '%s: its %s z is %r, %.3f mm from the documented one'
                                  % (rec.get('name'), part, rec[part]['z'], off),
                                  {'record': index, 'part': part, 'offset_mm': off,
                                   'tol_mm': DIMENSION_TOL_MM}))
    return out


def module_count_matches(arm):
    """7. As many modules as the corpus entry has arm joints."""
    n, joints = len(arm.dump.get('modules') or []), len(arm.entry['arm_joints'])
    if n == 0 or n == joints:
        return []
    return [Reason('R1 modules do not match the arm joints',
                   '%d modules for %d arm joints' % (n, joints),
                   {'modules': n, 'arm_joints': joints})]


def no_link_refused(dump):
    """8. No link record is refused, whether or not the chain is otherwise full (owner: "none
    refused"); one reason per refused record."""
    return [Reason('R1 link refused', '%s refused: %s' % (L.get('name'), (L.get('reason')
                                                                         or '?')[:300]),
                   {'record': k}) for k, L in enumerate(dump.get('links') or [])
            if isinstance(L, dict) and L.get('status') != 'planned']


# ---- 9 and 10: where every link sits, and one per pair ----

def place_links(arm):
    """Every planned link record with its measured placement (checker.common.model: the pad by
    its frame_a, the plate by its frame; a label never places), and the links of every pair of
    consecutive arm joints (i, i + 1), counted from the corpus entry."""
    joints = len(arm.entry['arm_joints'])
    pairs = dict(((i, i + 1), []) for i in range(joints - 1))
    links = []
    for k, L in enumerate(arm.dump['links']):
        if not isinstance(L, dict) or L.get('status') != 'planned':
            continue
        ia, ib = arm.model.link_module(L)
        between = ia is not None and ib == ia + 1 and ib < joints
        links.append(Placed(L, k, arm.model.placement_of(L), ia, ib, between))
        if between:
            pairs[(ia, ib)].append(L.get('name'))
    return Placement(links, pairs)


def links_on_consecutive_modules(placement):
    """9. Each planned link's pad sits on a module's rotor (its frame_a is that module's frame)
    and its plate under the next arm joint's stator. A link the model could not place for a
    record problem (no rotation, unreadable) is named by step 5, not here."""
    out = []
    for p in placement.links:
        if p.between or p.state in (INVALID_FRAME, MALFORMED):
            continue
        ia, ib = p.pad_module, p.plate_module
        why = ('it has no frame_a: nothing measured places its pad (a label never does)'
               if p.state == NO_FRAME_A else
               'its pad sits on no module rotor' if p.state == UNPLACED or ia is None else
               'its plate sits under no module stator' if ib is None else
               'it joins module %d to module %d, not two consecutive arm joints'
               % (ia + 1, ib + 1))
        out.append(Reason('R1 link not between consecutive modules',
                          '%s: %s' % (p.record.get('name'), why),
                          {'record': p.index, 'placement': p.state,
                           'pad_module': None if ia is None else ia + 1,
                           'plate_module': None if ib is None else ib + 1}))
    return out


def one_link_per_joint_pair(placement):
    """10. Every pair of consecutive arm joints has exactly one link placed on it."""
    out = []
    for (i, j), got in sorted(placement.pairs.items()):
        if not got:
            out.append(Reason('R1 link missing', 'no link between module %d and module %d'
                              % (i + 1, j + 1), {'pair': [i + 1, j + 1]}))
        elif len(got) > 1:
            out.append(Reason('R1 extra link', '%d links between module %d and module %d: %s'
                              % (len(got), i + 1, j + 1, ', '.join(map(str, got))),
                              {'pair': [i + 1, j + 1], 'links': len(got)}))
    return out


# ---- 11. each placed link one connected body, as planned, on its modules ----

def each_link_one_body(model, placement):
    """11. Every link placed on a pair of consecutive arm joints passes sub-checks a to g."""
    out = []
    for p in placement.links:
        if p.between:
            found = (centre_line_continuous(p),                   # a
                     no_sharp_corner(p),                          # b
                     section_as_swept(p),                         # c
                     one_body(model, p.record, p.index),          # d
                     plate_seated(model, p),                      # e
                     clear_of_landing_module(model, p),           # f
                     clear_of_its_rotor_module(model, p))         # g
            out += [r for r in found if r is not None]
    return out


def link_reason(code, p, text, numbers):
    """A reason about one placed link: its name first, its record index in the numbers."""
    return Reason(code, '%s: %s' % (p.record.get('name'), text),
                  dict(numbers, record=p.index))


def centre_line_continuous(p):
    """a. Consecutive segments meet within CONNECT_TOL_MM, and every arc is the arc through its
    three points: not degenerate (unless its points lie within CONNECT_TOL_MM: a point), its
    declared end, centre and radius within CONNECT_TOL_MM (checker.common.ribbon.arc_defects)."""
    text, worst = [], 0.0
    for k, gap in link_body.centre_line_gaps(p.record):
        if gap > CONNECT_TOL_MM:
            text.append('the centre line breaks %.4f mm between segments %d and %d'
                        % (gap, k - 1, k))
            worst = max(worst, gap)
    for k, defects, extent in link_body.arc_problems(p.record):
        if defects.get('degenerate'):
            if extent > CONNECT_TOL_MM:            # three points in one place are a point
                text.append('arc %d: its three points fix no arc (%.4f mm apart)'
                            % (k, extent))
                worst = max(worst, extent)
            continue
        off = [(n, v) for n, v in sorted(defects.items())
               if n.endswith('_mm') and v is not None and v > CONNECT_TOL_MM]
        if off:
            text.append('arc %d: %s' % (k, ', '.join('%s %.4f' % nv for nv in off)))
            worst = max([worst] + [v for _n, v in off])
    if not text:
        return None
    return link_reason('R1 centre line broken', p, '; '.join(text),
                       {'worst_mm': worst, 'tol_mm': CONNECT_TOL_MM})


def no_sharp_corner(p):
    """b. The tangent turns at most TANGENT_TOL_DEG from one segment to the next that has a
    tangent (checker.common.ribbon.path_turns_deg: a zero-length segment hides no corner)."""
    turns = [(k, a) for k, a in path_turns_deg(p.record) if a > TANGENT_TOL_DEG]
    if not turns:
        return None
    return link_reason('R1 sharp corner', p, '; '.join(
        'the centre line turns %.2f deg into segment %d (a bend must be an arc)' % (a, k)
        for k, a in turns), {'turn_deg': max(a for _k, a in turns),
                             'tol_deg': TANGENT_TOL_DEG})


def section_as_swept(p):
    """c. The section the builder sweeps stands within SECTION_TOL_DEG of the planner's own at
    both ends of every segment, and a straight turns it only by a recorded roll."""
    text, worst = [], 0.0
    for k, kind, a0, a1 in link_body.section_offsets_deg(p.record):
        if kind == 'line' and a1 - a0 > SECTION_TOL_DEG:
            text.append('straight %d: the exported section turns %.2f deg with no recorded '
                        'roll' % (k, a1 - a0))
        elif max(a0, a1) > SECTION_TOL_DEG:
            text.append('%s %d: the swept section stands %.2f deg from the planned one at its '
                        '%s' % ('straight' if kind == 'line' else 'arc', k, max(a0, a1),
                                'start' if a0 >= a1 else 'end'))
        else:
            continue
        worst = max(worst, a0, a1)
    if not text:
        return None
    return link_reason('R1 section not the one swept', p, '; '.join(text),
                       {'off_deg': worst, 'tol_deg': SECTION_TOL_DEG})


def one_body(model, record, index):
    """d. The printed pieces of a link or the end link, after the cuts, are one connected body
    whose interfaces all have material (checker.common.material.one_connected_body, joins of
    CONNECT_OVERLAP_MM): a piece far from the rest, a plate cut away, a detached stop fail."""
    body = one_connected_body(model, record, CONNECT_OVERLAP_MM)
    if body.one_body:
        return None
    parts = ['%d bodies: %s' % (len(body.components), ' | '.join(
        '+'.join(c) for c in body.components))] if len(body.components) > 1 else []
    if body.missing:
        parts.append('no material left: %s' % ', '.join(body.missing))
    # how thin the join that fails is (checker.common.material.join_width_mm): a sliver under
    # CONNECT_OVERLAP_MM, or 0 where the pieces are apart
    width = None if body.missing else join_width_mm(model, record, CONNECT_OVERLAP_MM)
    if width:
        parts.append('its thinnest join shares %.2f mm of material (need %.1f)'
                     % (width, CONNECT_OVERLAP_MM))
    return Reason('R1 link not one connected body', '%s: not one connected body (%s)'
                  % (record.get('name'), '; '.join(parts)),
                  {'record': index, 'bodies': len(body.components), 'missing': body.missing,
                   'overlap_mm': CONNECT_OVERLAP_MM, 'join_width_mm': width})


def plate_seated(model, p):
    """e. The plate's mating face lies on the landing stator's underside within
    PLATE_SEAT_TOL_MM at the three inserts it is screwed to."""
    off = link_body.plate_seat_offset_mm(p.record, model, p.plate_module)
    if off <= PLATE_SEAT_TOL_MM:
        return None
    return link_reason('R1 plate not seated', p, 'the plate mating face stands %.3f mm off the '
                       'stator underside at an insert' % off,
                       {'offset_mm': off, 'tol_mm': PLATE_SEAT_TOL_MM})


def clear_of_landing_module(model, p):
    """f. The link does not run into the module it lands on (link_body.landing_module_hits:
    at home, nothing exempt; the actuator only below the plate)."""
    hits = link_body.landing_module_hits(p.record, model, p.plate_module)
    if not hits:
        return None
    return link_reason('R1 link runs into its own module', p, '; '.join(
        '%s runs into %s, the module it lands on' % h for h in hits),
        {'hits': ['%s x %s' % h for h in hits]})


def clear_of_its_rotor_module(model, p):
    """g. The link does not run into the module it turns on, at home (link_body.own_module_hits:
    its pad, stop, ribbon and heads against that module's stator, actuator and joint stop, the
    pairs meant to touch excepted: its fused top in the module, its stop against the joint
    stop). The two turn against each other about one axis, so a part through the other at home
    is a part through it at some angle (EXO-845: a stator block risen through its pad passed
    rules 1, 2, 3, 5; only rule 4 saw it)."""
    hits = link_body.own_module_hits(p.record, model, p.pad_module)
    if not hits:
        return None
    return link_reason('R1 link runs into its own module', p, '; '.join(
        '%s runs into %s, the module it turns on' % h for h in hits),
        {'hits': ['%s x %s' % h for h in hits]})


# ---- 12. an end link the version plans ----

def planned_end_link_valid(arm):
    """12. A version that plans no end link is judged by rule 2 (2c) alone. One it plans must
    not be refused, must sit on the last corpus arm joint's rotor (frame_a), must be one body
    with its pad and mount (d) and must not run into the module it turns on. Its mount's pose,
    face and holes are rule 2's."""
    E, model = end_link(arm.dump), arm.model
    if E is None:
        return []
    if E.get('status') != 'planned':
        return [Reason('R1 end link refused', 'end link refused: %s' % (E.get('reason') or '?'),
                       {'record': END_RECORD})]
    state = model.placement_of(E)
    if state in (INVALID_FRAME, MALFORMED):
        return []                                  # named by step 5
    last = len(arm.entry['arm_joints']) - 1
    if model.end_link is not E or model.end_attach != last:
        why = ('it has no frame_a' if state == NO_FRAME_A else
               'its pad sits on no module rotor' if model.end_attach is None else
               'its pad sits on module %d, not the last arm joint %d'
               % (model.end_attach + 1, last + 1))
        return [Reason('R1 link not between consecutive modules', 'the end link: %s' % why,
                       {'record': END_RECORD, 'placement': state,
                        'pad_module': None if model.end_attach is None
                        else model.end_attach + 1})]
    out = [one_body(model, E, END_RECORD)] + second_body(model, E)
    hits = link_body.own_module_hits(E, model, last)
    if hits:
        out.append(Reason('R1 link runs into its own module', '%s: %s' % (E.get('name'), '; '.join(
            '%s runs into %s, the module it turns on' % h for h in hits)),
            {'record': END_RECORD, 'hits': ['%s x %s' % h for h in hits]}))
    return [r for r in out if r is not None]


def second_body(model, E):
    """An end link printed in two bodies (generator v5's cup, checker.common.mount): the cup
    is one connected body of its own and stands on its pad (a shared face of at least
    material.CONTACT_MIN_MM2). Its record against what it draws is step 5's
    (checker.common.mount.cup_problems); its screws are rule 5's."""
    if not mount.is_cup(E):
        return []
    out = []
    body = one_connected_body(model, E, CONNECT_OVERLAP_MM, ('cup',), ('cup',))
    if not body.one_body:
        out.append(Reason('R1 link not one connected body', '%s: its cup is not one connected '
                          'body (%s)' % (E.get('name'), '%d bodies' % len(body.components)
                                         if body.components else 'no material'),
                          {'record': END_RECORD, 'bodies': len(body.components)}))
    seat = mount.cup_seat_mm2(model, E)
    if seat < CONTACT_MIN_MM2:
        out.append(Reason('R1 second body not seated', '%s: its cup shares %.3f mm2 of face with '
                          'its pad (need %.1f): it stands on nothing' % (E.get('name'), seat,
                                                                         CONTACT_MIN_MM2),
                          {'record': END_RECORD, 'seat_mm2': seat, 'need_mm2': CONTACT_MIN_MM2}))
    return out


# ---- the result ----

def planned_records(dump):
    """(index, record) of every planned link and of the planned end link (index END_RECORD)."""
    out = [(k, L) for k, L in enumerate(dump.get('links') or [])
           if isinstance(L, dict) and L.get('status') == 'planned']
    E = end_link(dump)
    if isinstance(E, dict) and E.get('status') == 'planned':
        out.append((END_RECORD, E))
    return out


def result_of(arm, reasons, placement):
    """The RuleResult: FAIL on any failure, else NOT CHECKED on any NOT_CHECKED_CODES reason,
    else PASS; a FAIL's not-checked reasons are listed in `not_checked`."""
    failures = [r for r in reasons if r.code not in NOT_CHECKED_CODES]
    unknown = [r for r in reasons if r.code in NOT_CHECKED_CODES]
    verdict = FAIL if failures else NOT_CHECKED if unknown else PASS
    not_covered = list(NOT_COVERED)
    if failures:
        not_covered += ['%s: %s' % (r.code, r.text) for r in unknown]
    return RuleResult(RULE, TITLE, verdict, failures or unknown,
                      numbers=rule_numbers(arm, reasons, placement), not_checked=not_covered,
                      information=rule_information(arm, reasons, placement))


def rule_numbers(arm, reasons, placement):
    """links_planned (pairs of consecutive arm joints with exactly one link placed on them,
    valid or not), links_needed (arm joints minus one), end_link."""
    planned = sum(1 for got in placement.pairs.values() if len(got) == 1) if placement else 0
    E = end_link(arm.dump)
    if E is None:
        end = END_LINK_NONE
    elif arm.model is None:
        end = END_LINK_NOT_MEASURED
    else:
        bad = E.get('status') != 'planned' or arm.model.end_link is not E or any(
            r.numbers.get('record') == END_RECORD for r in reasons)
        end = END_LINK_INVALID if bad else END_LINK_VALID
    return {'links_planned': planned,
            'links_needed': max(0, len(arm.entry['arm_joints']) - 1), 'end_link': end}


def rule_information(arm, reasons, placement):
    """Beside the verdict, never part of it: the provenance (run_records.provenance: native or
    rescued, search finished or stopped, real CPU against the budget, a kill), the URDF
    identity, one row per link record (status, placement, modules 0-based, the codes it
    failed) and the model's notes."""
    by_index = dict((p.index, p) for p in placement.links) if placement else {}
    rows = []
    for k, L in enumerate(arm.dump.get('links') or []):
        if not isinstance(L, dict):
            continue
        row = {'name': L.get('name'), 'status': L.get('status'),
               'failed': [r.code for r in reasons if r.numbers.get('record') == k]}
        p = by_index.get(k)
        if L.get('status') != 'planned':
            row['reason'] = (L.get('reason') or '')[:300]
        elif p is not None:
            row.update(placement=p.state, modules=[p.pad_module, p.plate_module])
        rows.append(row)
    return {'provenance': provenance(arm.dump, arm.timeout_s, arm.returncode),
            'urdf_identity': arm.urdf_identity, 'links': rows,
            'model_notes': list(arm.model.notes) if arm.model is not None else []}
