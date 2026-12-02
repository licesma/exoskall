"""Rule 5, Printable and assemblable: every part passes the print and assembly rules (web at
least 3 mm, 2 mm of material round screws, bend radius, nothing on a screw head).

`check(arm)` puts every printed part the plan emits (each planned link and the end link,
placed by measured geometry: parts.py) through seven named checks, and each module's printed
stator through the last of them (EXO-880: the stators are parts, each with its own stop block):

    outlines      an outline the dump gives twice is ONE solid      (input: else NOT CHECKED)
    section       neither side of the ribbon's section under 3 mm   (the owner's wall)
    bends         every bend's centre line radius and inside wall   (the owner's bend radius)
    stop_root     the stop block's root chord at least 3 mm         (the owner's wall)
    web           3 mm round the actuator opening, both plate faces (the owner's web)
    screw_rings   2 mm round every screw hole; counterbore walls    (the owner's 2 mm)
    screw_heads   no solid on a screw head                          (the owner's rule)

The first four read the part's own record and always run; the last three need the part
placed on its modules and its outlines agreeing, else the part is NOT CHECKED (never a pass).
Each check returns a `Finding` (numbers, failure reasons, not-checked reasons, details): the
thresholds and the comparisons are here, the measurements in the sibling modules (web, rings,
bends, screw_heads, outline, footprint), the reason sentences in reasons.py, the information
(bed fit, mass, part count, driver paths, head clearances) in information.py. The definition
and every implementation choice with its effect: README.md; the audit findings: CHECKLIST.md.
"""
from ..common.material import FLUSH_TOL_MM  # a ribbon face this close to a plate or pad face
                                             # lies in its plane: the one flush tolerance
from ..common.results import FAIL, NOT_CHECKED, PASS, RuleResult
from . import reasons as why
from .bends import bend_measures
from .information import report
from ..common import mount
from ..common.fasteners import NUT_HEIGHT_MM
from .parts import CUP, Poses, printed_parts
from .rings import (counterbore_walls, insert_bore_rows, insert_rings, mount_face_rings,
                    pad_face_rings, rotor_pad_rings)
from .screw_heads import covered_heads
from .stop_roots import link_roots, printed_stators, stator_roots
from .web import plate_webs

RULE = 5
TITLE = 'Printable and assemblable'

# ---- thresholds (README "Constants") ----
WEB_MIN_MM = 3.0              # the owner's web, round the actuator opening
RING_MIN_MM = 2.0             # the owner's 2 mm round a screw, from the hole's EDGE (the
                              # planner's HOLE_FLAT_RING)
COUNTERBORE_WALL_MIN_MM = 1.0  # the joint module's own design: every rotor counterbore is
                               # 1.0 mm from the centre bore (exo-link.md "Walls"); the owner
                               # is asked to confirm this exemption from the 2 mm
SECTION_SIDE_MIN_MM = 3.0     # the owner's 3 mm wall, for the ribbon's thinner side (he set no
                              # section; scorer-3's 25 x 7.8 is not his)
BEND_R_MIN_MM = 15.0          # the bend radius rule, centre line (the planner's BEND_R)
BEND_WALL_MIN_MM = 5.0        # the bend radius rule, inside wall (the planner's WALL_R_MIN)
STOP_ROOT_CHORD_MIN_MM = 3.0  # a stop block's root at least this wide, the owner's 3 mm wall
                              # (EXO-845, EXO-889): the chord 2 r_in sin(arc / 2) of both blocks,
                              # the link stop on its pad and the joint stop on its stator; the
                              # planner's 1.8 mm floor was the alternative considered (EXO-879)
# ---- tolerances: lengths only, never angles ----
MEAS_TOL_MM = 1e-3            # a length this close under its threshold passes (Lite 6, xArm 6 and
                              # 7: webs 0.00012 mm short, the planner's own rounding)
OUTLINE_AGREE_TOL_MM = 0.05   # an outline's two descriptions may differ this much (the proxies
                              # simplify outlines to 0.05 mm; stored plates: 0.0005 at most)
# ---- sampling ----
WEB_SAMPLE_MM = 0.1           # the opening's edges are walked this finely (corners included)
FOOTPRINT_STEP_MM = 0.25      # an arc of the ribbon is sliced in slabs this long (chord off the
                              # swept arc by 0.0005 mm at r 15); a straight is one exact slab
HEAD_FREE_STEP_DEG = 5.0      # a head covered by another body: each joint between the two is
                              # sampled this finely over the range the device turns it
# ---- information only ----
INSERT_HEAD_CLEAR_MM = 0.25   # clearance asked round an insert head (reported, not judged)
BEND_CAP_DEG = 135.0          # the planner's bend cap (pairgen.BEND_MAX_DEG): a solver rule
                              # against hairpins, reported
DRIVER_PATH_R_MM = 3.5        # a straight driver over each screw: the planner's report-only
DRIVER_PATH_L_MM = 30.0       # path (pairgen.DRIVER_R x DRIVER_L), out from the face driven from
BEDS = {'P1S': (256.0, 256.0, 256.0),   # Bambu P1S (x, y, z mm)
        'H2S': (340.0, 320.0, 340.0)}   # Bambu H2S
BED_FOOTPRINT_STEP_DEG = 1.0  # a part's smallest footprint is searched turning it this finely
BED_TURN_STEP_DEG = 0.5       # ... and its fit on a bed turning it this finely
PLA_G_CM3 = 1.24              # printed plastic, 100 percent solid: the mass is an upper bound

# ---- reasons (README "Reasons"); the code is what the card counts ----
REASONS = {
    'R5 no plan': 'NOT CHECKED: no model of the plan (no geometry, modules that cannot be '
        'read, or a plan made for another URDF)',
    'R5 no printed part': 'NOT CHECKED: the plan emits no planned link and no end link',
    'R5 URDF not verified': 'NOT CHECKED: the dump does not show the plan was made for this '
        'URDF (the reference pose and the joint sweeps are its)',
    'R5 part not on its modules': 'NOT CHECKED: a part whose pad is on no module rotor, whose '
        'plate is under no module, or whose record cannot be read: its web, rings and heads '
        'are not measured',
    'R5 outlines disagree': 'NOT CHECKED: an outline the dump gives twice (plate, pad chord, '
        'mount block) has descriptions more than OUTLINE_AGREE_TOL_MM apart',
    'R5 web under 3.0': 'a plate face leaves less than WEB_MIN_MM round the actuator opening '
        '(to its outline, or to where the ribbon crosses the face)',
    'R5 screw ring under 2.0': 'a screw hole has less than RING_MIN_MM of flat material from '
        'its edge (inserts, rotor pad holes, the mount face\'s flange holes and pin)',
    'R5 counterbore wall under 1.0': 'a rotor counterbore has less than '
        'COUNTERBORE_WALL_MIN_MM to the pad\'s edge, the centre bore or another counterbore',
    'R5 section side under 3.0': 'a ribbon section side under SECTION_SIDE_MIN_MM',
    'R5 bend radius': 'a bend\'s centre line radius under BEND_R_MIN_MM or its inside wall '
        'under BEND_WALL_MIN_MM',
    'R5 plate or wall on a screw head': 'a solid in a screw head\'s volume that cannot be '
        'moved off it: of its own rigid body, or of another at every sampled angle',
    'R5 stop root chord under 3.0': 'a stop block\'s root (the link stop on its pad, the '
        'joint stop on its stator; the pad ear or buttress carrying its overhang) is narrower '
        'than STOP_ROOT_CHORD_MIN_MM',
    'R5 insert bore too shallow': 'a heat-set insert bore is shallower than its insert is long '
        '(common.fasteners.INSERTS)',
    'R5 insert bore through its part': 'a heat-set insert bore is deeper than the part\'s '
        'material under it: it breaks through',
    'R5 insert wall too thin': 'a heat-set insert bore has less material round it than its '
        'insert\'s maker asks (common.fasteners.INSERTS), RING_MIN_MM, or its record declares',
    'R5 screw does not hold': 'a cup\'s screw reaches into its pad insert less than an ISO 4032 '
        'nut is high (common.fasteners.NUT_HEIGHT_MM), or ends below the insert\'s bore',
}

# ---- numbers this rule reports, each by part name (README "Numbers") ----
NUMBERS = ('web_min_mm', 'ring_min_mm', 'counterbore_wall_min_mm', 'section_min_side_mm',
           'bend_r_min_mm', 'bend_wall_min_mm', 'screws_covered', 'stop_root_chord_min_mm',
           'insert_wall_min_mm', 'cup_screw_engage_min_mm')

# ---- what a PASS does not cover (README "What a PASS does not cover") ----
NOT_COVERED = (
    'plan level: the checker\'s convex proxies of the planned geometry, not solids; no '
    'slicing, no print (fillets, labels and the counterbores themselves are not modelled)',
    'no support material, overhang or print orientation rule',
    'plate and pad thickness: rule 1\'s (the documented 8 mm), not repeated here',
    'no assembly order: each screw is judged with every part in place, a cover by another '
    'body only at sampled single joint angles',
    'no stiffness or strength',
    'screwdriver access, bed fit and the planner\'s 135 deg bend cap: information only',
    'the module\'s printed stator is judged on its own stop block\'s root chord only (its '
    'other dimensions are the documented module\'s); the rotor bottom is not judged',
    'a stop block\'s strength: its root chord is held to the 3 mm wall, not its load under '
    'impact (printed test pieces); a stop face\'s engagement is rules 2 and 3\'s',
)


def check(arm):
    """Rule 5 on one loaded arm: every printed part through the six checks."""
    model = arm.model
    if model is None:
        return RuleResult(RULE, TITLE, NOT_CHECKED, [why.no_plan(
            arm.urdf_mismatch or arm.model_problem or 'the dump has no geometry')],
            not_checked=NOT_COVERED)
    parts = printed_parts(model)
    if not parts:
        return RuleResult(RULE, TITLE, NOT_CHECKED, [why.no_printed_part()],
                          not_checked=NOT_COVERED)
    poses = Poses(model, arm.stops())
    found = [(part, judge(part, poses)) for part in parts]
    stators = [(st, [stop_root(st.name, stator_roots(st.block))])
               for st in printed_stators(model)]
    failures = [r for _p, fs in found + stators for f in fs for r in f.reasons]
    unchecked = [r for _p, fs in found for f in fs for r in f.unchecked]
    if not arm.urdf_verified:
        unchecked.append(why.urdf_not_verified(arm.urdf_identity_why))
    numbers = dict((n, {}) for n in NUMBERS)
    for part, fs in found + stators:
        for f in fs:
            for name, value in f.numbers.items():
                numbers[name][part.name] = value
    information = report(found, poses, BEDS, BED_FOOTPRINT_STEP_DEG, BED_TURN_STEP_DEG,
                         PLA_G_CM3, DRIVER_PATH_R_MM, DRIVER_PATH_L_MM, INSERT_HEAD_CLEAR_MM,
                         FLUSH_TOL_MM)
    information['stators'] = dict((st.name, dict(fs[0].detail, module=st.index + 1,
                                                 joint_stop_source=st.source))
                                  for st, fs in stators)
    information['not_checked'] = [r.to_dict() for r in unchecked]
    verdict = FAIL if failures else NOT_CHECKED if unchecked else PASS
    return RuleResult(RULE, TITLE, verdict, failures or unchecked, numbers,
                      list(NOT_COVERED) + [r.text for r in unchecked], information)


def judge(part, poses):
    """The six checks on one part, in the rule's order: the part's own record always; what
    needs it placed and its outlines agreeing only then (else NOT CHECKED)."""
    if part.unreadable:
        return [Finding(unchecked=[why.not_on_modules(part)])]
    found = [outlines(part), section(part), bends(part),
             stop_root(part.name, link_roots(part.record) if part.piece != CUP else [])]
    if part.not_placed:
        return found + [Finding(unchecked=[why.not_on_modules(part)])]
    if any(f.unchecked for f in found):
        return found
    faces = part.plate.faces(part.model, part.record, FOOTPRINT_STEP_MM, FLUSH_TOL_MM) \
        if part.plate is not None else []
    return found + [web(part, faces), screw_rings(part, faces), insert_bores(part),
                    screw_heads(part, poses), cup_screws(part)]


class Finding(object):
    """What one check found on one part: `numbers` {name in NUMBERS: value}, `reasons` (its
    failures), `unchecked` (why it could not judge), `detail` (reported as information)."""

    def __init__(self, numbers=None, reasons=(), unchecked=(), detail=None):
        self.numbers = dict(numbers or {})
        self.reasons = list(reasons)
        self.unchecked = list(unchecked)
        self.detail = dict(detail or {})


def under(value, threshold):
    """A length below its threshold by more than the measuring tolerance."""
    return value < threshold - MEAS_TOL_MM


# ---- the six checks, in the rule's order ----

def outlines(part):
    """Each outline the dump gives twice (plate, pad chord, mount block) is one solid: its two
    descriptions within OUTLINE_AGREE_TOL_MM, else the part is not measured on either."""
    gaps = part.descriptions()
    return Finding(unchecked=[why.outlines_disagree(part, what, mm, OUTLINE_AGREE_TOL_MM)
                              for what, mm in gaps if mm > OUTLINE_AGREE_TOL_MM],
                   detail={'outline_deviation_mm': dict(gaps)})


def section(part):
    """Neither side of the ribbon's section under SECTION_SIDE_MIN_MM."""
    if part.section_mm is None:
        return Finding()
    thin = part.section_mm[0]
    return Finding({'section_min_side_mm': thin},
                   [why.section_side_under(part, part.section_mm, SECTION_SIDE_MIN_MM)]
                   if under(thin, SECTION_SIDE_MIN_MM) else [],
                   detail={'section_mm': list(part.section_mm)})


def bends(part):
    """Every bend: centre line radius at least BEND_R_MIN_MM, inside wall at least
    BEND_WALL_MIN_MM; its turn against the planner's BEND_CAP_DEG is information."""
    arcs = bend_measures(part.record) if part.section_mm is not None else []
    if not arcs:
        return Finding()
    bad = [b for b in arcs if under(b['r_mm'], BEND_R_MIN_MM) or
           under(b['inside_wall_mm'], BEND_WALL_MIN_MM)]
    return Finding({'bend_r_min_mm': min(b['r_mm'] for b in arcs),
                    'bend_wall_min_mm': min(b['inside_wall_mm'] for b in arcs)},
                   [why.bend_radius(part, b, BEND_R_MIN_MM, BEND_WALL_MIN_MM) for b in bad],
                   detail={'bends': arcs, 'over_bend_cap': [
                       b['segment'] for b in arcs if b['turn_deg'] > BEND_CAP_DEG]})


def stop_root(name, roots):
    """Every stop root a part prints (stop_roots: the link stop on its pad, the joint stop on
    its stator, and the pad ear or buttress carrying a block's overhang, EXO-965) at least
    STOP_ROOT_CHORD_MIN_MM; nothing to judge without a block. The narrowest is the number."""
    if not roots:
        return Finding()
    root = min(roots, key=lambda r: r.chord_mm)
    detail = {'stop_root': {'block': root.block, 'chord_mm': root.chord_mm,
                            'root_r_mm': root.r_mm, 'half_deg': root.half_deg}}
    if len(roots) > 1:
        detail['stop_roots'] = [{'block': r.block, 'chord_mm': r.chord_mm, 'root_r_mm': r.r_mm,
                                 'half_deg': r.half_deg} for r in roots]
    return Finding({'stop_root_chord_min_mm': root.chord_mm},
                   [why.stop_root_under(name, r, STOP_ROOT_CHORD_MIN_MM) for r in roots
                    if under(r.chord_mm, STOP_ROOT_CHORD_MIN_MM)], detail=detail)


def web(part, faces):
    """At least WEB_MIN_MM of plate round the actuator opening on both plate faces: to the
    plate's outline, and to where the ribbon crosses the face."""
    if part.plate is None:
        return Finding()
    webs = plate_webs(part.plate, faces, WEB_SAMPLE_MM)
    least = min(v for w in webs.values() for v in w.values() if v is not None)
    return Finding({'web_min_mm': least},
                   [why.web_under(part, least, webs, WEB_MIN_MM)]
                   if under(least, WEB_MIN_MM) else [],
                   detail={'web_mm': webs})


def screw_rings(part, faces):
    """At least RING_MIN_MM of flat material from every screw hole's edge (the plate's inserts
    on both faces, the rotor pad's holes on both faces, the tool's flange holes and pin, a cup's
    pad inserts, dowel and screw counterbores), and at least COUNTERBORE_WALL_MIN_MM round every
    rotor counterbore."""
    rings = (insert_rings(part, faces) + rotor_pad_rings(part, FOOTPRINT_STEP_MM, FLUSH_TOL_MM)
             + mount_face_rings(part) + pad_face_rings(part))
    walls = counterbore_walls(part)
    reasons, numbers = [], {}
    if rings:
        worst = min(rings, key=lambda r: r['ring_mm'])
        bad = [r for r in rings if under(r['ring_mm'], RING_MIN_MM)]
        numbers['ring_min_mm'] = worst['ring_mm']
        if bad:
            reasons.append(why.ring_under(part, worst, len(bad), len(rings), RING_MIN_MM))
    if walls:
        thinnest = min(walls, key=lambda r: r['ring_mm'])
        thin = [r for r in walls if under(r['ring_mm'], COUNTERBORE_WALL_MIN_MM)]
        numbers['counterbore_wall_min_mm'] = thinnest['ring_mm']
        if thin:
            reasons.append(why.counterbore_wall_under(part, thinnest, len(thin),
                                                      COUNTERBORE_WALL_MIN_MM))
    return Finding(numbers, reasons, detail={'rings': rings, 'counterbore_walls': walls})


def insert_bores(part):
    """Every heat-set insert bore of the part (a mount hole of an insert's bore,
    checker.common.fasteners.thread_of_bore, and a cup's pad inserts): as deep as its insert is
    long, inside the part's material to its bottom, and walled at least as the insert's maker
    asks, RING_MIN_MM and as its own record declares (rings.insert_bores)."""
    rows = insert_bore_rows(part, RING_MIN_MM)
    if not rows:
        return Finding()
    shallow = [r for r in rows if r['depth_mm'] is not None and
               under(r['depth_mm'], r['length_mm'])]
    through = [r for r in rows if r['depth_mm'] is not None and r['material_mm'] is not None
               and r['depth_mm'] > r['material_mm'] + MEAS_TOL_MM]
    thin = [r for r in rows if r['wall_mm'] is not None and under(r['wall_mm'], r['wall_need_mm'])]
    reasons = [why.insert_too_shallow(part, r) for r in shallow[:1]]
    reasons += [why.insert_through(part, r) for r in through[:1]]
    reasons += [why.insert_wall_thin(part, r, len(thin)) for r in
                sorted(thin, key=lambda r: r['wall_mm'] - r['wall_need_mm'])[:1]]
    return Finding({'insert_wall_min_mm': min([r['wall_mm'] for r in rows
                                               if r['wall_mm'] is not None] or [None])},
                   reasons, detail={'insert_bores': rows,
                                    'insert_depth_not_given': sum(1 for r in rows
                                                                  if r['depth_mm'] is None)})


def cup_screws(part):
    """A cup (an end link's second body): each of its screws reaches into its pad insert at
    least as far as an ISO 4032 nut is high (checker.common.fasteners.NUT_HEIGHT_MM) and ends
    before the bottom of the insert's bore; a pocket of the cup clears every rotor screw head
    under it (else the cup presses on the head)."""
    if part.piece != CUP or part.cup is None:
        return Finding()
    rows = mount.screw_reach(part.record, part.cup)
    reasons = []
    for r in rows:
        need = NUT_HEIGHT_MM.get(r['thread'])
        if r['engage_mm'] is None or need is None or under(r['engage_mm'], need) or r['bottoms']:
            reasons.append(why.screw_does_not_hold(part, r, need))
    for hx, hy in mount.rotor_heads():
        if not mount.pocket_clears(part.cup, hx, hy):
            reasons.append(why.head_covered(part, {
                'screw': 'rotor M3 at (%.1f, %.1f)' % (hx, hy), 'under': [part.name],
                'own_body': [part.name], 'freed': {}}))
    return Finding({'cup_screw_engage_min_mm': min([r['engage_mm'] for r in rows
                                                    if r['engage_mm'] is not None] or [None])},
                   reasons, detail={'cup_screws': rows})


def screw_heads(part, poses):
    """No solid on a screw head that cannot be moved off it: one of its own rigid body, or of
    another body at every sampled angle of the joints between the two."""
    covered = covered_heads(part, poses, FLUSH_TOL_MM, HEAD_FREE_STEP_DEG)
    stuck = [c for c in covered if c['own_body'] or None in c['freed'].values()]
    return Finding({'screws_covered': len(stuck)}, [why.head_covered(part, c) for c in stuck],
                   detail={'screws_covered': stuck,
                           'heads_freed_by_turning': [c for c in covered if c not in stuck]})
