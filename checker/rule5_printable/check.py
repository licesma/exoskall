"""Rule 5, Printable and assemblable: web at least 3 mm, 2 mm of material around screws, bend
radius, nothing on a screw head.

The definition, every tolerance with its reason, every failure reason and what is information
only (bed fit): README.md in this directory. The audit findings this rule must cover:
CHECKLIST.md.

Entry point: `check(arm)` -> checker.common.results.RuleResult. `arm` is a
checker.common.arm.LoadedArm (arm.model, arm.dump, arm.urdf). The constants below are the
agreed values (scorer-3's, tools/score_arm.py at df7949b); the reasons are the names a FAIL must
use.

STATUS: stub. EXO-613 step 1 ports scorer-3's rule 5 here (README "Source in scorer-3").
"""
from ..common.results import RuleResult

RULE = 5
TITLE = 'Printable and assemblable'

# ---- tolerances (README "Tolerances") ----
WEB_MIN_MM = 3.0              # material round the actuator opening, both plate faces
RING_MIN_MM = 2.0             # flat material round every screw hole, both faces
BEND_R_MIN_MM = 15.0          # centre line radius of any bend
BEND_WALL_MIN_MM = 5.0        # radius left on the inside wall of any bend
SECTION_MIN_W_MM = 25.0       # ribbon section at least this wide and ...
SECTION_MIN_T_MM = 7.8        # ... this thick: the smallest printed link body (exo-link.md)
INSERT_HEAD_CLEAR = 0.25      # radial clearance asked round an insert screw head
MEAS_TOL_MM = 1e-6            # numerical tolerance on every threshold
FLUSH_TOL_MM = 0.01           # a ribbon face this close to a plate face lies in its plane
                              # (gen-v2 absorbs tilts of 7e-5 mm: an edge entry stays flush)
# information only: printer beds (x, y, z mm)
BEDS = {'P1S': (256.0, 256.0, 256.0),   # Bambu P1S
        'H2S': (340.0, 320.0, 340.0)}   # Bambu H2S

# ---- failure reasons (README "Failure reasons"); the code is what the card counts ----
REASONS = {
    'R5 no plan': 'no model of the plan',
    'R5 web under 3.0': 'a plate leaves less than WEB_MIN_MM round the actuator opening (to its '
        'outline, or to where the ribbon crosses a face) on either face',
    'R5 screw ring under 2.0': 'a screw hole has less than RING_MIN_MM of flat material round '
        'it (plate inserts on both faces, rotor pad holes on both faces, end link pad)',
    'R5 bend radius': 'a bend\'s centre line radius is under BEND_R_MIN_MM or its inside wall '
        'radius under BEND_WALL_MIN_MM',
    'R5 section under the smallest printed link': 'a ribbon section narrower than '
        'SECTION_MIN_W_MM or thinner than SECTION_MIN_T_MM',
    'R5 plate or wall on a screw head': 'a part of the arm on a rotor M3 head or an insert M3 '
        'head at the reference pose',
}

# ---- numbers this rule reports (README "Numbers") ----
NUMBERS = ('web_min_mm', 'ring_min_mm', 'bend_r_min_mm', 'bend_wall_min_mm', 'screws_covered')


def check(arm):
    """Rule 5 on one loaded arm. Stub until EXO-613 step 1: returns NOT IMPLEMENTED."""
    return RuleResult.not_implemented(RULE, TITLE, 'rule 5 is not implemented yet (EXO-613 '
                                      'step 1 ports it from scorer-3)')
