"""Rule 1, Builds: every link gets built.

The definition, every tolerance with its reason, every failure reason and what is information
only: README.md in this directory. The audit findings this rule must cover: CHECKLIST.md.

Entry point: `check(arm)` -> checker.common.results.RuleResult. `arm` is a
checker.common.arm.LoadedArm (arm.dump, arm.urdf, arm.entry, arm.model, arm.urdf_mismatch,
arm.timeout_s). The constants below are the agreed values (scorer-3's, tools/score_arm.py at
df7949b); the reasons are the names a FAIL must use.

STATUS: stub. EXO-613 step 1 ports scorer-3's rule 1 here (README "Source in scorer-3").
"""
from ..common.results import RuleResult

RULE = 1
TITLE = 'Builds'

# ---- tolerances (README "Tolerances") ----
CONNECT_TOL_MM = 1e-3         # consecutive centre line segments meet; arc points on their radius;
                              # the rotor pad on the rotor face; the end link's mount on its pad
TANGENT_TOL_DEG = 0.5         # the centre line turns at most this where segments meet (a bend
                              # must be an arc)
SECTION_TOL_DEG = 0.1         # the planned section vs the swept one at every segment end
CONNECT_OVERLAP_MM = 0.5      # two pieces of one link share material if they overlap by this
PLATE_SEAT_TOL_MM = 0.1       # the plate's mating face vs the stator underside at the inserts

# ---- failure reasons (README "Failure reasons"); the code is what the card counts ----
REASONS = {
    'R1 no plan': 'the dump holds no plan (status crash / no_plan, or no modules)',
    'R1 plan made for another URDF': 'the dump\'s urdf_sha256 is not the URDF judged',
    'R1 crash': 'the unmodified generator raised (a crash record, or status crash)',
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
        'no stator, or joins modules that are not consecutive (measured, labels not read)',
    'R1 link not one connected body': 'a link is not one body reaching both interfaces: broken '
        'centre line, sharp corner, section off the swept one, no material join, plate off the '
        'stator, pad off the rotor face, runs into the module it lands on; or the end link\'s '
        'mount does not stand on its pad',
    'R1 end link refused': 'the version plans an end link and refused it',
}

# ---- numbers this rule reports (README "Numbers") ----
NUMBERS = ('links_planned', 'links_needed', 'end_link')


def check(arm):
    """Rule 1 on one loaded arm. Stub until EXO-613 step 1: returns NOT IMPLEMENTED."""
    return RuleResult.not_implemented(RULE, TITLE, 'rule 1 is not implemented yet (EXO-613 '
                                      'step 1 ports it from scorer-3)')
