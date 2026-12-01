"""Rule 3, Reaches nothing the robot cannot: mechanically, no joint can pass the robot's limit
(the stops guarantee it); in software, the recorder rejects poses where the robot would hit
itself (reported, not a mechanical requirement).

The definition, every tolerance with its reason, every failure reason and what is information
only: README.md in this directory. The audit findings this rule must cover: CHECKLIST.md.

Entry point: `check(arm)` -> checker.common.results.RuleResult. `arm` is a
checker.common.arm.LoadedArm (arm.stops() holds the measured stops; arm.robot_collision() the
robot's own collision model; arm.model the device). The verdict is the MECHANICAL half (3a);
the software half (3b) is information. The constants below are the agreed values (scorer-3's,
tools/score_arm.py at df7949b); the reasons are the names a FAIL must use. The stop engagement
threshold is shared with rule 2: checker.common.stops.STOP_ENGAGE_MIN_MM.

STATUS: stub. EXO-613 step 1 ports scorer-3's rule 3 here (README "Source in scorer-3").
"""
from ..common.results import RuleResult

RULE = 3
TITLE = 'Reaches nothing the robot cannot'

# ---- tolerances (README "Tolerances") ----
OVERTRAVEL_TOL_DEG = 1e-6     # 3a: numerical only (the planner puts contact exactly on the limit)
# 3b, information: device poses sampled for the robot self-collision share
R3B_SAMPLES = 1000
R3B_SEED = 5353
# information: criteria v0's "full range with a stop at each limit"
STOP_TOL_DEG = 0.01           # a stop contact this close to the URDF limit is "at" it
HYPOTHETICAL_CAPS = (340.0, 350.0)   # would the joint pass with a wider single-turn cap?

# ---- failure reasons (README "Failure reasons"); the code is what the card counts ----
REASONS = {
    'R3a no plan': 'no model of the plan',
    'R3a no stop: the device passes a URDF limit': 'a joint with finite URDF limits has no stop: '
        'it turns freely past them',
    'R3a no stop: the device passes a URDF limit (last joint)': 'the same, on the last joint '
        '(no end link carries its stop)',
    'R3a stop does not engage': 'the stop blocks overlap by less than STOP_ENGAGE_MIN_MM '
        'radially or axially: the device turns past the limit',
    'R3a stop travel undefined': 'the stop blocks overlap inside the range: no contact angles',
    'R3a overtravel past a URDF limit': 'a stop contact lies beyond a URDF limit by more than '
        'OVERTRAVEL_TOL_DEG',
}

# ---- numbers this rule reports (README "Numbers") ----
NUMBERS = ('joints_passing', 'joints_total', 'overtravel_deg')


def check(arm):
    """Rule 3 on one loaded arm. Stub until EXO-613 step 1: returns NOT IMPLEMENTED."""
    return RuleResult.not_implemented(RULE, TITLE, 'rule 3 is not implemented yet (EXO-613 '
                                      'step 1 ports it from scorer-3)')
