# Rule 3: Reaches nothing the robot cannot

## The rule, in the owner's words

"Reaches nothing the robot cannot: mechanically, no joint can pass the robot's limit (the stops
guarantee it); in software, the recorder rejects poses where the robot would hit itself
(reported, not a mechanical requirement; links shaped differently from the robot's are expected
and encouraged)." (Esteban, criteria v1, EXO-528.) And (EXO-567): "Most importantly the
exoskeleton should not have a position the robot cannot reach, because that can cause an error
when moving from the exoskeleton to the robot." It comes before coverage.

## Decisions taken (owner)

- Rule 3's verdict is the MECHANICAL half (3a). The software half (3b) is reported, never a
  verdict, and never a pass when it cannot be computed (2026-11-30, 2026-12-01).
- Limits come from the robot's URDF through the checker's own parser, never from the planner.
  A joint with finite limits is limited whatever its range (a +-360 deg UR joint, Sawyer's
  540 deg wrist); only a joint whose URDF TYPE is continuous has no limit to pass.
- A capped joint (range over the module's 330 deg cap) whose stops lie inside its limits passes.
- Since the owner removed the 330 deg cap (EXO-530), each module may carry its own joint stop
  (`joint_stop`, any arc and radii, EXO-736): the travel is computed in closed form from that
  block and the link's, so a 332, 350 or 180 deg joint is judged exactly; a module without the
  record has the documented 15 deg block.
- 2026-12-01, after the checks of 7051a5b (Codex EXO-642, Fable EXO-643):
  - any turn: a stop whose free arc fits inside the limits on some turn PASSES; the turn is
    reported; a planner window never changes the verdict;
  - a stop block cut by the pad chord is information only;
  - a print margin inside each limit is the generator's matter; each joint's margin to its
    limits is reported;
  - arms whose URDF limits are placeholders (Koch v1.1, ARX L5): only the comparison
    against the limits is NOT CHECKED (from the corpus boolean `limits_placeholder`, never
    from the wording of the notes); a joint with no stop, or a stop that is not solid, not
    attached, not engaged or fills the circle, still FAILS: it fails against any real limit
    (coordinator's default, the owner may override);
  - no plan is NOT CHECKED, as in rule 4: rule 1 fails a missing plan (same default);
  - a module beyond the robot's joints fails rule 3 (same default);
  - YAM's gripper mesh: not now; without it the 3b share is optimistic (said on the result).

## The rule as code

`check(arm)` in check.py (3a only; 3b in software.py, the per joint report in joint_report.py):

| step | catches | reason (constant) |
|---|---|---|
| the plan is for this URDF | `arm.urdf_identity` is not a match | NOT CHECKED `R3a not checked: the plan is not shown to be for this URDF` (NOT_THIS_URDF) |
| a plan | no model of the plan | NOT CHECKED `R3a not checked: no plan` (NO_PLAN) |
| every module a robot joint | a module beyond the corpus arm joints | `R3a module beyond the robot's joints` (EXTRA_MODULE) |
| `joint_fault`, every corpus joint in order, the first of: | | |
| a module | the corpus joint has no module | `R3a no module: the joint is not in the plan` (NO_MODULE) |
| `not_judged` | the URDF joint does not turn, or is revolute without `<limit>` | NOT CHECKED `R3a not checked: not a turning joint` (NOT_TURNING), `R3a not checked: a revolute joint without URDF limits` (LIMITS_UNKNOWN) |
| `is_continuous` | URDF type continuous: nothing to pass, it holds | |
| `no_stop` | no stop block on its rotor | `R3a no stop: the device passes a URDF limit` (NO_STOP); the last joint with nothing on its rotor: `R3a no stop: the device passes a URDF limit (last joint)` (NO_STOP_LAST) |
| `stop_not_solid` | the block is no solid of positive volume | `R3a stop is not a solid` (NOT_SOLID) |
| `stop_detached` | the block does not sit on its link's pad | `R3a stop not attached to its link` (DETACHED) |
| `stop_does_not_engage` | radial or axial overlap under 1.0 mm | `R3a stop does not engage` (NOT_ENGAGED) |
| `stops_fill_the_circle` | the two blocks span 360 deg or more | `R3a stops fill the circle` (FILLS_CIRCLE) |
| `past_a_limit` | on the turn that fits (none does), a contact beyond a limit by more than OVERTRAVEL_TOL_DEG | `R3a overtravel past a URDF limit` (OVERTRAVEL) |
| `limits_not_compared` | with placeholder limits, a joint its stops hold is not compared with them (every other fault stands) | NOT CHECKED `R3a not checked: placeholder URDF limits` (PLACEHOLDER) |

The verdict (`verdict_of`): FAIL when any joint or module fails; else NOT CHECKED when a joint
could not be judged (the codes in NOT_CHECKED_CODES); else PASS. With placeholder limits each
held joint's comparison is NOT CHECKED, what it says against them kept in its reason's numbers.

## Exact definition

**3a, the verdict.** Each corpus arm joint i (corpus order; module i stands for it) is judged
from the shared stop row of module i (`arm.stops()`, checker.common.stops.joint_stops) and its
`travel_state`, decided in the order of the table above. A joint with URDF limits [lower,
upper] (deg) holds when its stop block is a solid attached to the pad of the part the model
placed on that rotor, engages the checker's own joint stop by at least STOP_ENGAGE_MIN_MM
radially and axially, leaves a free arc, and that arc, on the turn that fits the limits (the
shared `held_travel_deg`: the turn holding the URDF mid-range when that angle is free, else the
turn overlapping the range most; the arc fits on some turn exactly when it fits on that one),
has `max(0, lower - down) <= OVERTRAVEL_TOL_DEG` and `max(0, up - upper) <= OVERTRAVEL_TOL_DEG`.

Generator v5's lanes (EXO-916 2, EXO-965): a block standing out past its part (the stator's r
27, the link's pad) is carried by printed material its record draws, the stator's `buttress`
(checker.common.module) or the pad's `pad_ear` (checker.common.stops.pad_ear); a block
overhanging with no support, or a support that does not carry its overhang (its arc or outer
radius short of the block's, off its part's edge, off the block's foot or the pad's z range),
is no stop (`R3a stop is not a solid`, the support named); a `lane_r_out` that is not the
block's r_out likewise. The support adds to the block's root and never replaces it: the
attachment is measured on the pad alone, so a block moved off its pad onto its ear is
`R3a stop not attached to its link` (R3-56).

**3b, information (software.py).** The population (`population`, one state per joint):
FREE_RANGE (no stop holds the joint: its URDF limits, one turn ONE_TURN_DEG for a continuous
joint), BOUNDED (the held travel inside the URDF limits), EMPTY (no angle inside both: the
share is undefined), UNRESOLVED (no module, not a turning joint, no URDF limits: not computed).
R3B_SAMPLES draws from the seeded stream R3B_SEED, each joint uniform and independent; of those
free of the device's own collisions, the share the robot model (COMPLETE, PARTIAL or
UNAVAILABLE) finds free of its own collisions, with up to R3B_WITNESSES poses where it is not
(WITNESS_DECIMALS). The result says what the share is conditioned on (`conditioned_on`, CONDITIONED_ON).
The robot model is UNAVAILABLE, named, for a mesh that cannot be read, a mesh scale that is not
three finite non-zero numbers, a malformed or null folder record, or no pair of links it can
test (checker.common.robot_collision); PARTIAL when it leaves a body out (a file absent, a link
the folder's file map leaves out while the URDF gives it geometry, a degenerate piece lost). An
error inside 3b is reported in it (`why`), never raised past the 3a verdict (EXO-880: a
two-number mesh scale turned YAM's 3a PASS into ERROR).

## Constants

| Constant | Value | Why |
|---|---|---|
| OVERTRAVEL_TOL_DEG (check.py) | 1e-6 deg | numerical only. The planner puts first contact exactly on the limit; the largest rounding on the stored dumps is 8.5e-14 deg (gen-v0 Gen3 joint_4). 1e-6 deg is 4e-7 mm of arc at the stop: nothing physical, so any planned overtravel fails (0.009 deg does, R3-03; 2e-6 does, R3-42) |
| R3B_SAMPLES (software.py) | 1000 | scorer-3's count, so the shares compare; tests pass fewer |
| R3B_SEED (software.py) | 5353 | scorer-3's seed (checker.common.sampling.SCORER3_SEEDS) |
| R3B_WITNESSES (software.py) | 5 | witnesses kept (scorer-3's count) |
| WITNESS_DECIMALS (software.py) | 2 | a witness in deg to 0.01 (scorer-3) |
| ONE_TURN_RANGE_DEG (software.py) | -180 to 180 | a continuous joint drawn over one turn |
| ONE_TURN_DEG (joint_report.py) | 360 | one turn, in the dead wedge (one name, one meaning: EXO-880) |
| PAD_EDGE_TOL_MM (joint_report.py) | 1e-3 mm | information: a stop corner this close to the pad outline is on it (scorer-3's inline value) |
| STOP_ENGAGE_MIN_MM, ENGAGE_TOL_MM (common.stops) | 1.0 mm, 1e-9 mm | shared with rule 2: a block ending at r 20.5 misses the joint stop at r 21.05 (Codex EXO-516), a 0.3 mm tall block rides over it (Fable C4); the tolerance is the rounding of the subtraction (z -1.4 overlaps 0.9999999999999999 mm) |
| FLUSH_TOL_MM, CONTACT_MIN_MM2 (common.material) | 0.01 mm, 1 mm2 | a stop is attached when a face of it lies on its pad within 0.01 mm over at least 1 mm2 |
| WINDOW_TOL_DEG (common.stops) | 0.01 deg | information: a planner window matches the travel within this |

## Reasons

FAIL: EXTRA_MODULE, NO_MODULE, NO_STOP, NO_STOP_LAST, NOT_SOLID, DETACHED, NOT_ENGAGED,
FILLS_CIRCLE, OVERTRAVEL. NOT CHECKED (NOT_CHECKED_CODES): NOT_THIS_URDF, NO_PLAN,
PLACEHOLDER, NOT_TURNING, LIMITS_UNKNOWN. The codes are in the table above and in `REASONS`;
one reason per failing joint, its sentence naming the module and joint and why, its numbers
the URDF limits plus: radial_mm, axial_mm, need_mm (NOT_ENGAGED); gap_mm, contact_mm2 and
the two thresholds (DETACHED); joint_stop_half_deg, link_stop_half_deg (FILLS_CIRCLE);
contact_lower_deg, contact_upper_deg, past_lower_deg, past_upper_deg, tolerance_deg,
turn_index (OVERTRAVEL); corpus_index, corpus_joints (NO_MODULE); module_index (EXTRA_MODULE);
verdict_against_placeholders, past_lower_deg, past_upper_deg (PLACEHOLDER).

## Numbers reported

`joints_passing`, `joints_total` (corpus arm joints), `overtravel_deg` (per corpus joint: 0.0
for a continuous joint, past lower plus past upper when its stops hold it, else None),
`robot_also_reaches_share` (3b; None when not computed or undefined).

## Information only (never the verdict)

`information['joints']` (joint_report.py), per corpus joint: the 3a outcome (`passes`, `code`,
`overtravel_deg`), `motion`, `urdf_limits_deg`, `urdf_range_deg` (a revolute joint's span), the
module and the joint it declares (`declared_joint`, `joint_matches_declared`), the stop
(`travel_state`, `carrier`, `carrier_status`, `stop_problem`, `stop_volume_mm3`,
`attachment_mm`, `engagement_mm`, `engaged`), the signs (`sign` measured, `declared_sign`,
`sign_matches_declared`), the travel (`travel_deg`, `free_arc_deg`, `turn`, `turn_index`,
`turns_in_range`, `turns_that_fit`: two or more and the assembly picks the turn),
`margin_to_limits_deg`, the range lost (`urdf_angles_lost_deg`, `urdf_range_lost_deg`), the dead
wedge (`dead_wedge_deg`, `dead_wedge_centre_deg`, EXO-556), the planner's window
(`planner_window_deg`, `planner_window_matches`) and `stop_block_cut_by_pad_chord`.
`information['3b']`: computed or why not, `conditioned_on`, `population`, `robot_model`, the
model sentence, samples, seed, `sample_box_deg`, `device_collision_free`, `robot_also_free`,
`share_robot_also_reaches`, `witnesses_robot_hits_itself_deg`, `note` (a partial model).
`information['plan_problems']` (frames that are no rotation, signs that are not +1 or -1,
malformed records: rules 1 and 2 judge them), `urdf_identity`.

## What a PASS does not cover

`NOT_COVERED`, on every result's `not_checked`, plus one line for 3b (software.not_covered):
the plan, not a print (no margin is asked; each joint's margin is reported); the turn the
recorder reads (rule 2's encoder zero; where several turns fit, the assembly chooses one);
multi-turn stops or turn counting; module frames, placement and the module record (rules 1 and
2; reported here). 3b: a sample, robot self-collision only (no table, no environment), no
recorder run; a partial robot model gives an optimistic share; not computed without a robot
model.

## Every implementation choice and its effect

| # | where | choice | effect |
|---|---|---|---|
| 1 | check.check | a plan not shown to be for this URDF (hash missing, another file, no file) is NOT CHECKED before anything else | was FAIL "no plan" (hash mismatch) or a judgement (hash missing) |
| 2 | check.check | no model of the plan is NOT CHECKED `R3a not checked: no plan`, as rule 4 (rule 1 fails it) | scorer-3 said FAIL; no stored arm lacks a plan; CODE_MAP reads the old code |
| 3 | check.limits_not_compared | the corpus boolean `limits_placeholder` only; only a held joint's comparison with the limits is NOT CHECKED, every other fault stands | Koch v1.1 and ARX L5 at gen-v0: FAIL on the unstopped last joint, their other joints NOT CHECKED (scorer-3 passed them) |
| 4 | check.corpus_joints | corpus joints in corpus order; module i is joint i (common.stops) | a missing module is FAIL NO_MODULE (it passed 5 of 5), an extra module FAIL EXTRA_MODULE; the dump's `joint` label never picks the limits |
| 5 | check.joint_fault | the first failing sub-check of a joint is its one reason | a joint never reports two codes |
| 6 | check.verdict_of | FAIL beats NOT CHECKED beats PASS | a prismatic joint beside a joint with no stop: FAIL; placeholder limits beside a joint with no stop: FAIL |
| 7 | check.is_continuous | continuous means the URDF type continuous; a bound left out of `<limit>` is the URDF default 0 (common.urdf) | a revolute joint missing its lower bound is limited to [0, upper] (it passed as continuous) |
| 8 | check.not_judged | revolute without `<limit>`: NOT CHECKED; prismatic, fixed, absent: NOT CHECKED | metres never read as degrees |
| 9 | common.stops.stop_carrier | the carrier by module index: the planned link whose pad the model placed on that rotor by its measured frame_a, else the placed end link, else a refused record labelled for the module (only when the label is unique) | a relabelled module borrows nothing (Gen3 passed 7 of 7) |
| 10 | common.stops.stop_carrier | only the first planned part on a rotor is measured | a second block on one rotor can only narrow the travel, so this can only fail a joint that holds |
| 11 | common.stops | a stop is a solid (finite numbers, 0 < half width <= 180, r_out > r_in >= 0, z1 > z0) attached to its carrier's pad (FLUSH_TOL_MM over CONTACT_MIN_MM2) | a zero-width or floating block fails (they passed) |
| 12 | common.stops.engages | both overlaps at least 1.0 mm less 1e-9 against the module's own joint stop (its `joint_stop` record checked by common.module.module_joint_stop; without one the checker's documented block: 15 deg at 168.00225, r 21.05 to 27, z -4 to -0.4); the dump's module record is never read; a joint stop record that is no block, or that stands on no stator material (its foot on the top face's ring outside the bearing seat, r 21.05 to 27, at least 1 mm2), makes the joint `R3a stop is not a solid`; its angles are compared modulo a turn, every angular number present must agree, a shape other than plain (tapered flanks the dump does not draw) is refused, and once one module carries a record every module must (EXO-845) | 0.99 mm fails, 1.0 holds, radially and axially (R3-21); the number is the audits', the owner said "physically engage"; a joint stop in the bearing seat FAILS (R3-51, EXO-880) |
| 13 | common.stops, model | the axis sign measured (module z against the URDF axis); the dumped `axis_sign` is reported | a flipped declared sign changes nothing; rule 2 judges it |
| 14 | common.stops.free_arc | the travel in closed form from the two blocks | no walk, no reference angle: equals scorer-3's walk within 1.2e-13 deg on every stored stop |
| 15 | common.stops.place_turn | the turn holding the URDF mid-range when free, else the one overlapping the range most (ties: centre nearest the mid-range, then the lower turn) | UR5e's wedge on its mid-range holds (it failed "travel undefined"); a failing arc is reported on one of the turns that overlap most |
| 16 | joint_report.turns_that_fit | several turns that fit: PASS, all listed | the assembly picks the turn (rule 2's encoder zero) |
| 17 | check.past_a_limit | each end against OVERTRAVEL_TOL_DEG on its own; the number is their sum | Fable's C2 reads 10 deg |
| 18 | check.stops_fill_the_circle | blocks spanning 360 deg or more: FAIL | named, not "travel undefined" |
| 19 | check.no_stop | `(last joint)` only for the last corpus joint with nothing on its rotor; a refused end link or an end link without a block is the plain code | scorer-3 named it by range class (parity, below) |
| 20 | common.stops.planner_window | the planner's stop window is a claim: compared within WINDOW_TOL_DEG, never used; malformed is ignored | a window never fails or passes an arm |
| 21 | check.result | plan problems (frames, signs, malformed records) are reported, not judged | rules 1 and 2 fail them |
| 22 | software.joint_population | a stop that does not hold (not solid, detached, not engaged) narrows nothing; a held travel is intersected with the URDF limits, also for joints of 360 deg or more | scorer-3 narrowed by any stop and used the travel unclipped at 360 deg or more; same boxes on every stored dump |
| 23 | software.robot_also_reaches | EMPTY or UNRESOLVED population: not computed, share None | it reported a share of 3/4 for blocks filling the circle |
| 24 | software.robot_also_reaches | computed on a failing arm too, over the population conditioned on the limits | the recorder's question is the same |
| 25 | software.draw | device collisions filtered with the model's proxies (overlaps under COLLISION_TOL_MM 0.1 mm not counted, common.collision); joints drawn independently and uniformly | a sample, not a certificate |
| 26 | common.robot_collision | robot self-collision only, chain bodies two or more apart; fixed geometry folded into its body (Sawyer's pedestal and controller box); mesh pieces by k-means (seed 7) as hulls of extreme points in 162 directions (an over-approximation); piece pairs overlapping at home skipped | Sawyer's share 0.936 to 0.772 (EXO-653 fix 6) |
| 27 | common.robot_collision, software | a mesh set leaving bodies out is PARTIAL (said, share optimistic); a mesh that cannot be read makes the model UNAVAILABLE, never an exception | YAM's vendored meshes are partial (no gripper) |
| 28 | software.draw | the first R3B_WITNESSES robot hits, rounded to WITNESS_DECIMALS | |
| 29 | joint_report | no class against the 330 deg cap (the owner removed the cap, EXO-530; the label went in EXO-880): the URDF span (`urdf_range_deg`, revolute joints) and `motion` say what the joint is; a joint no stop holds (FREE_STATES) loses no range; blocks filling the circle lose it all; a joint 3a cannot judge (NOT_JUDGED) has none reported; the dead wedge runs from the upper contact round to the lower | information only |
| 30 | joint_report.stop_block_cut_by_pad_chord | the block's sector corners against the pad outline within PAD_EDGE_TOL_MM | information only (the builder joins the block whole) |

## Inputs

`arm.urdf_identity`, `arm.urdf_identity_why`, `arm.stops()`, `arm.urdf`, `arm.entry`,
`arm.model` (3b, the pad outline), `arm.robot_collision()`, `arm.plan_problems()`. Shared code:
checker.common.stops (rows, travel states, STOP_ENGAGE_MIN_MM, the row's joint_stop, stop_carrier),
urdf (CONTINUOUS), model (collides), material
(FLUSH_TOL_MM, CONTACT_MIN_MM2), sampling (rng, uniform_vector), proxies (sector_pieces),
geometry2d (polygon; the pad chord asked of Shapely), transforms (wrap180), robot_models (the
vendored meshes, `checker/common/robot_models/`: YAM since EXO-638; WidowX, ViperX, SO-101,
UR5e, Panda and iiwa 14 since EXO-794, arm links only, a SOURCE.md each: 3b is a number on
these arms).

## Parity with scorer-3

`python3 -I checker/parity.py --rules 3 --details` on every stored scorer-3 card pair
(2026-12-01, after the two defaults: 34 arms, gen-v0 28 with Piper's card a scorer failure,
gen-v2 3, gen-v3 3; every verdict the same; 31 arms the same in all, 3 differ in numbers or
codes; about 5 minutes). Verdicts and numbers as scorer-3 except where listed (the 3b shares
included: YAM gen-v0 0.95660, gen-v2 0.95507, gen-v3 0.95807 with the vendored meshes); codes compared through `scorer3.stored_codes`,
which reads one relabel (the fix of choice 19): scorer-3 wrote `(last joint)` from a criteria
v0 sentence it used only for joints under 360 deg, and did not see a refused end link. So a
last joint of 360 deg or more with no end link (abb_irb120, dobot_cr5, doosan_m1013,
fanuc_lrmate200id, lite6, sawyer, ur10e, ur5e, xarm6, xarm7 on gen-v0) is read as `(last
joint)`, and gen-v3 Panda's refused end link as the plain code. Differences that remain, each a
fix:

- gen-v0 koch_v11 and arx_l5: FAIL as scorer-3, on the same last joint; their other joints
  are not compared with the placeholder limits, so they carry the PLACEHOLDER code and
  `joints_passing` is 0 (scorer-3: 4 and 5) (choice 3).
- gen-v0 sawyer: `robot_also_reaches_share` 0.772 (scorer-3 0.936): the robot model folds
  the geometry fixed to each body (choice 26).


## Tests

`tests/test_check.py`: one test per CHECKLIST line (R3-01 to R3-46; R3-19 has two), planted
faults asserted by reason code, valid arms that must pass, 3b counts, ratio and witnesses
pinned on seeded draws. `checker/common/robot_models/tests/`: the vendored files against
SOURCE.md. The reviewers' reproductions are kept in `tests/fixtures/audit_scripts/codex_exo642`
and `fable_exo643` (data, not run). The placeholder-limits arms (ARX L5 as of 557a573^, Koch
v1.1) are frozen in `tests/fixtures/placeholder_limits/` (README there), so R3-20 and R3-39 do not
follow the live corpus as their limits are replaced.

Mutation run (`tests/fixtures/audit_scripts/exo638_mutations/`: mutate.py, results.json; one
change at a time in a scratch copy, the rule's tests after each): 59 of 61 caught; every 3b
mutation (16 of 16) and every one the reviewers saw survive. The two survivors are equivalent:
`<=` to `<` in `past_a_limit` (differs only at an overtravel of exactly 1e-6 deg) and
"continuous means no lower bound" (the shared parser now fills a missing bound with the URDF
default, and `not_judged` runs first). At 7051a5b the reviewers caught 4 of 9 (Codex) and 50 of
72 (Fable; 3b 2 of 10).

## Source in scorer-3

tools/score_arm.py at df7949b: `rule3a` (3886) became `joint_fault` and its sub-checks, its
measurement now the shared closed form; `rule3b` (4124) became software.py with an explicit
population; the information of `rule3` (2301: class, range lost, dead wedge, the pad chord)
became joint_report.py. Not ported: rule3's criteria v0 problems, `would_pass_at_cap` and its
STOP_TOL_DEG and HYPOTHETICAL_CAPS (criteria v0's full range, which v1 dropped),
`drawn_pose_outside_range`.
