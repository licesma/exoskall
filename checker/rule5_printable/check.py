"""Rule 5, Printable and assemblable: every part passes the print and assembly rules (web at
least 3 mm, 2 mm of material round screws, bend radius, nothing on a screw head).

`check(arm)` applies six sub-checks to every printed part the plan emits (each planned link
and the end link, placed by measured geometry, checker/rule5_printable/parts.py):

    outlines      the plate's (and pad's) outline is one geometry
    web           WEB_MIN_MM round the actuator opening, both plate faces
    screw_rings   RING_MIN_MM round every screw hole: inserts, rotor pad, mount face
    section       the ribbon no smaller than the smallest printed link body
    bends         every bend's radius, inside wall and turn
    screw_heads   no solid on a screw head

Each returns a `Finding`: its numbers, its named reasons, its details. The measurements live in
the sibling modules (web, rings, bends, screw_heads, outline, footprint); the thresholds, the
judging and the reasons are here. What a PASS does not cover is in NOT_COVERED; bed fit,
printed mass, part count and the driver paths are information (information.py). The
definition, every constant with its reason and every reason code: README.md here; the audit
findings this rule covers: CHECKLIST.md.
"""
from ..common.results import FAIL, NOT_CHECKED, PASS, Reason, RuleResult
from .bends import bend_measures, section as ribbon_section
from .information import bed_report, part_count, printed_mass
from .parts import printed_parts, reference_pose
from .rings import insert_rings, mount_face_rings, rotor_pad_rings
from .screw_heads import blocked_driver_paths, covered_heads
from .web import plate_webs

RULE = 5
TITLE = 'Printable and assemblable'

# ---- thresholds (README "Constants") ----
WEB_MIN_MM = 3.0              # the owner's rule: plate round the actuator opening
RING_MIN_MM = 2.0             # the owner's rule: material round every screw hole (the
                              # planner's HOLE_FLAT_RING)
BEND_R_MIN_MM = 15.0          # the bend radius rule: centre line (the planner's BEND_R)
BEND_WALL_MIN_MM = 5.0        # the bend radius rule: inside wall (the planner's WALL_R_MIN)
BEND_TURN_MAX_DEG = 135.0     # the planner's bend cap (pairgen.BEND_MAX_DEG, EXO-578): no arc
                              # turns more
SECTION_MIN_W_MM = 25.0       # the smallest printed link body, Link 23's 25 x 7.8 bar
SECTION_MIN_T_MM = 7.8        # (exo-link.md)
INSERT_HEAD_CLEAR = 0.25      # radial clearance asked round an insert screw head
# ---- tolerances ----
MEAS_TOL_MM = 1e-6            # numerical tolerance on every threshold (YAM webs of 3.0001 pass)
FLUSH_TOL_MM = 0.01           # a ribbon face this close to a plate or pad face lies in its plane
                              # (gen-v2 absorbs tilts of 7e-5 mm: an edge entry stays flush)
OUTLINE_AGREE_TOL_MM = 0.05   # a dump's polygon and exact segments of one outline may differ by
                              # this (the proxies simplify outlines to 0.05 mm; stored dumps:
                              # 0.0016 mm at most, the polygon's chords on the arcs)
# ---- sampling ----
WEB_SAMPLE_MM = 0.1           # the opening's edges are walked this finely (corners included)
FOOTPRINT_STEP_MM = 0.05      # the ribbon's section is cut by a face plane this often
# ---- information only ----
DRIVER_PATH_R_MM = 3.5        # a straight driver over each screw: the planner's report-only
DRIVER_PATH_L_MM = 30.0       # path (pairgen.DRIVER_R x DRIVER_L), from the seat face
BEDS = {'P1S': (256.0, 256.0, 256.0),   # Bambu P1S (x, y, z mm)
        'H2S': (340.0, 320.0, 340.0)}   # Bambu H2S
BED_FOOTPRINT_STEP_DEG = 1.0  # a part's smallest footprint is searched turning it this finely
BED_TURN_STEP_DEG = 0.5       # ... and its fit on a bed turning it this finely
PLA_G_CM3 = 1.24              # printed plastic, 100 percent solid: the mass is an upper bound

# ---- failure reasons (README "Failure reasons"); the code is what the card counts ----
REASONS = {
    'R5 no plan': 'no model of the plan: nothing to measure',
    'R5 part not on its modules': 'NOT CHECKED: a printed part whose pad is on no module '
        'rotor, or whose plate is under no module, cannot be measured (rule 1 fails it)',
    'R5 outlines disagree': 'the dump\'s two descriptions of one plate or pad outline (exact '
        'segments and polygon) are more than OUTLINE_AGREE_TOL_MM apart',
    'R5 web under 3.0': 'a plate leaves less than WEB_MIN_MM round the actuator opening (to its '
        'outline, or to where the ribbon crosses a face) on either face',
    'R5 screw ring under 2.0': 'a screw hole has less than RING_MIN_MM of material round it '
        '(inserts on both plate faces, rotor pad holes on both pad faces, the mount face)',
    'R5 section under the smallest printed link': 'a ribbon section narrower than '
        'SECTION_MIN_W_MM or thinner than SECTION_MIN_T_MM',
    'R5 bend radius': 'a bend\'s centre line radius is under BEND_R_MIN_MM or its inside wall '
        'under BEND_WALL_MIN_MM',
    'R5 bend over 135 deg': 'an arc of the centre line turns more than BEND_TURN_MAX_DEG',
    'R5 plate or wall on a screw head': 'a solid of the arm in a rotor or insert M3 head\'s '
        'volume at the reference pose',
}

# ---- numbers this rule reports, each by part name (README "Numbers") ----
NUMBERS = ('web_min_mm', 'ring_min_mm', 'bend_r_min_mm', 'bend_wall_min_mm',
           'bend_turn_max_deg', 'screws_covered')

# ---- what a PASS does not cover (README "Not covered") ----
NOT_COVERED = (
    'plan level: the checker\'s convex proxies of the planned geometry, not solids; no '
    'slicing, no print (fillets, labels and the counterbores themselves are not modelled)',
    'no support material, overhang, plate thickness or print orientation rule',
    'no assembly order: each screw is judged with every part in place at the reference pose',
    'no stiffness or strength',
    'screwdriver access is not judged (owner: an L-shaped hex key is fine): the straight '
    'driver paths are information',
    'bed fit is information (owner)',
    'the module\'s own printed parts (stator, rotor bottom) are the documented module, not '
    'judged here',
)


class Finding(object):
    """What one sub-check found on one part: `numbers` {name in NUMBERS: value}, `reasons`
    (Reason objects), `detail` (reported as information)."""

    def __init__(self, numbers=None, reasons=(), detail=None):
        self.numbers = dict(numbers or {})
        self.reasons = list(reasons)
        self.detail = dict(detail or {})


def under(value, threshold):
    """value is below the threshold by more than the measuring tolerance."""
    return value < threshold - MEAS_TOL_MM


# ---- the sub-checks, in the rule's order ----

def outlines(part):
    """The plate (and pad) outline is ONE geometry: the dump's exact segments and polygon of it
    may not be more than OUTLINE_AGREE_TOL_MM apart (Fable E3, E3b)."""
    gaps = {}
    if part.plate is not None:
        gaps['plate'] = part.plate.outline.gap()
    if part.pad_outline() is not None:
        gaps['pad'] = part.pad_outline().gap()
    reasons = [Reason('R5 outlines disagree', '%s: the %s outline\'s segments and polygon are '
                      '%.3f mm apart (allowed %.2f)' % (part.name, what, gap,
                                                        OUTLINE_AGREE_TOL_MM),
                      {'part': part.name, 'outline': what, 'gap_mm': gap,
                       'allowed_mm': OUTLINE_AGREE_TOL_MM})
               for what, gap in sorted(gaps.items())
               if gap is not None and gap > OUTLINE_AGREE_TOL_MM]
    return Finding(reasons=reasons, detail={'outline_gap_mm': gaps})


def web(part, faces):
    """At least WEB_MIN_MM of plate round the actuator opening on both plate faces: to the
    plate's outline, and to where the ribbon crosses the face from outside the plate."""
    if part.plate is None:
        return Finding()
    webs = plate_webs(part.plate, faces, WEB_SAMPLE_MM)
    least = min(v for w in webs.values() for v in w.values() if v is not None)
    reasons = []
    if under(least, WEB_MIN_MM):
        per_face = '; '.join('%s face %.3f to the outline%s' % (
            face, w['to_outline'], '' if w['to_ribbon'] is None else
            ', %.3f to the ribbon' % w['to_ribbon']) for face, w in sorted(webs.items()))
        reasons.append(Reason('R5 web under 3.0', '%s: web %.3f mm round the actuator opening '
                              '(need %.1f; %s)' % (part.name, least, WEB_MIN_MM, per_face),
                              {'part': part.name, 'web_mm': least, 'need_mm': WEB_MIN_MM}))
    return Finding({'web_min_mm': least}, reasons, {'web_mm': webs})


def screw_rings(part, faces):
    """At least RING_MIN_MM of material round every screw hole: the plate's inserts (both
    faces), the rotor pad's holes (both faces), the tool's flange holes and pin."""
    rings = (insert_rings(part, faces) + rotor_pad_rings(part, FOOTPRINT_STEP_MM, FLUSH_TOL_MM)
             + mount_face_rings(part))
    worst = min(rings, key=lambda r: r['ring_mm'])
    bad = [r for r in rings if under(r['ring_mm'], RING_MIN_MM)]
    reasons = []
    if bad:
        reasons.append(Reason('R5 screw ring under 2.0', '%s: screw ring %.3f mm (need %.1f) at '
                              'the %s, %s, bounded by the %s (%d of %d rings under %.1f)'
                              % (part.name, worst['ring_mm'], RING_MIN_MM, worst['screw'],
                                 worst['face'], worst['bound'], len(bad), len(rings),
                                 RING_MIN_MM),
                              {'part': part.name, 'ring_mm': worst['ring_mm'],
                               'need_mm': RING_MIN_MM, 'rings_under': len(bad)}))
    return Finding({'ring_min_mm': worst['ring_mm']}, reasons, {'rings': rings})


def section(part):
    """The ribbon at least SECTION_MIN_W_MM wide and SECTION_MIN_T_MM thick."""
    if not part.has_ribbon:
        return Finding()
    w, t = ribbon_section(part.record)
    reasons = []
    if under(w, SECTION_MIN_W_MM) or under(t, SECTION_MIN_T_MM):
        reasons.append(Reason('R5 section under the smallest printed link', '%s: ribbon section '
                              '%.2f x %.2f mm, under the smallest printed link body %.1f x %.1f '
                              '(exo-link.md)' % (part.name, w, t, SECTION_MIN_W_MM,
                                                 SECTION_MIN_T_MM),
                              {'part': part.name, 'width_mm': w, 'thickness_mm': t}))
    return Finding(reasons=reasons, detail={'section_mm': [w, t]})


def bends(part):
    """Every bend: centre line radius at least BEND_R_MIN_MM, inside wall at least
    BEND_WALL_MIN_MM, turn at most BEND_TURN_MAX_DEG."""
    arcs = bend_measures(part.record) if part.has_ribbon else []
    if not arcs:
        return Finding()
    reasons = []
    for b in arcs:
        if under(b['r_mm'], BEND_R_MIN_MM) or under(b['inside_wall_mm'], BEND_WALL_MIN_MM):
            reasons.append(Reason('R5 bend radius', '%s: bend %d has centre line r %.2f and '
                                  'inside wall r %.2f (need %.1f and %.1f)'
                                  % (part.name, b['segment'], b['r_mm'], b['inside_wall_mm'],
                                     BEND_R_MIN_MM, BEND_WALL_MIN_MM),
                                  dict(b, part=part.name)))
        if b['turn_deg'] > BEND_TURN_MAX_DEG + MEAS_TOL_MM:
            reasons.append(Reason('R5 bend over 135 deg', '%s: bend %d turns %.1f deg (at most '
                                  '%.0f)' % (part.name, b['segment'], b['turn_deg'],
                                             BEND_TURN_MAX_DEG), dict(b, part=part.name)))
    return Finding({'bend_r_min_mm': min(b['r_mm'] for b in arcs),
                    'bend_wall_min_mm': min(b['inside_wall_mm'] for b in arcs),
                    'bend_turn_max_deg': max(b['turn_deg'] for b in arcs)},
                   reasons, {'bends': arcs})


def screw_heads(part, pose):
    """No solid in any screw head's volume at the reference pose (rotor and insert M3); the
    driver path above each head is information."""
    covered = covered_heads(part, pose, INSERT_HEAD_CLEAR, FLUSH_TOL_MM)
    reasons = [Reason('R5 plate or wall on a screw head', '%s: %s under %s'
                      % (part.name, c['screw'], ', '.join(c['under'])),
                      dict(c, part=part.name)) for c in covered]
    paths = blocked_driver_paths(part, pose, DRIVER_PATH_R_MM, DRIVER_PATH_L_MM)
    return Finding({'screws_covered': len(covered)}, reasons,
                   {'screws_covered': covered, 'driver_path_blocked': paths})


def sub_checks(part, pose):
    """The six sub-checks on one placed part."""
    faces = [] if part.plate is None else part.plate.faces(
        part.model, part.record, FOOTPRINT_STEP_MM, FLUSH_TOL_MM)
    return (outlines(part), web(part, faces), screw_rings(part, faces), section(part),
            bends(part), screw_heads(part, pose))


# ---- the rule ----

def check(arm):
    """Rule 5 on one loaded arm: every printed part through every sub-check."""
    model = arm.model
    if model is None:
        why = arm.urdf_mismatch or 'the dump has no geometry'
        return RuleResult(RULE, TITLE, FAIL, [Reason('R5 no plan', 'no plan: %s' % why)],
                          not_checked=NOT_COVERED)
    pose = reference_pose(model)
    parts = printed_parts(model)
    placed = [p for p in parts if p.not_placed is None]
    reasons, details = [], {}
    numbers = dict((n, {}) for n in NUMBERS)
    for part in placed:
        details[part.name] = {}
        for f in sub_checks(part, pose):
            reasons += f.reasons
            details[part.name].update(f.detail)
            for name, value in f.numbers.items():
                numbers[name][part.name] = value
    unplaced = [Reason('R5 part not on its modules', '%s: not measured, %s'
                       % (p.name, p.not_placed), {'part': p.name})
                for p in parts if p.not_placed]
    information = {'parts': details,
                   'bed_fit': bed_report(placed, BEDS, BED_FOOTPRINT_STEP_DEG, BED_TURN_STEP_DEG),
                   'printed_mass': printed_mass(placed, model.n, PLA_G_CM3),
                   'part_count': part_count(placed, model.n)}
    not_checked = list(NOT_COVERED) + [r.text for r in unplaced]
    if reasons:
        return RuleResult(RULE, TITLE, FAIL, reasons, numbers, not_checked, information)
    if unplaced:
        return RuleResult(RULE, TITLE, NOT_CHECKED, unplaced, numbers, not_checked, information)
    return RuleResult(RULE, TITLE, PASS, numbers=numbers, not_checked=not_checked,
                      information=information)
