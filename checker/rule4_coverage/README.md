# Rule 4: Covers the robot's reach

## The rule, in the owner's words

"Covers the robot's reach: at least 95 percent of the robot's end effector positions and
orientations, counting only poses free of the device's own collisions." (Esteban, criteria v1,
EXO-528: "what percentage of the robot's end effector position and orientation can we cover";
pass mark "95 percent of position plus orientation, counting only collision-free device poses".)

## Decisions taken

- "Nothing touches except the stops" is no longer a rule: device collisions lower this number,
  and a joint blocked before its stop shows here (owner, 2026-11-30).
- Reachable from home (Fable EXO-580): a collision-free shape counts only if the device gets
  there from home without passing through a collision.
- No plan is NOT CHECKED (cross-rule convention: only rule 1 fails it).
- Fix round after Codex EXO-673 and Fable EXO-674 (coordinator, 2026-12-01): (1) every move
  from home is certified by swept volume, between any two bodies; (2) a witness lies inside the
  robot's URDF limits; (3) one axis sign, the measured one (shared stop rows); (4) `check()`
  reads validate plan, home, measure, decide, information, and information never touches the
  verdict; (5) malformed plans and wrong module counts are named states; (6) an empty target
  population is NOT CHECKED, placeholder limits come from the corpus flag; (7) FAIL only when
  the losses with a named cause alone keep the share under the mark, NOT CHECKED when search
  give-ups or a missing robot model decide it; (8) a joint with no travel FAILS with 0 and its
  own code; (9) home is the URDF zero or the nearest collision-free shape; (10) C_task is
  information, tagged on the targets already drawn.

## The rule as code

`check(arm, settings=STORED)` in `check.py`:

| step | module | what it does |
|---|---|---|
| 1. the plan | `check.validate_plan` | this URDF, a model, one module per robot joint, no malformed field, joints able to move |
| 2. home | `reach.find_home` | URDF zero, or the nearest collision-free shape inside stops and limits |
| 3. measure | `targets.py` | the robot's target poses |
| | `reach.travel_from_home`, `contacts.py` | each joint's travel from home, exact |
| | `search.py` | device shapes reaching a target, confirmed by forward kinematics, inside the limits |
| | `reach.Roadmap`, `contacts.py` | free of contacts and reached from home by a certified move |
| | `covered.py` | the rule's sentence per target: its outcome |
| | `estimate.py` | batches, the share covered, its interval |
| 4. decide | `check.decide` | PASS, FAIL or NOT CHECKED |
| 5. information | `information.py` | stop-only bound, tool box, lost to each pair, C_conf, C_pos, C_task |

`device.py` is the device (stops, flange, forward kinematics), `intervals.py` the one type for
angles and whole turns.

## Exact definition

Angles in degrees, lengths in mm. q is a robot shape (one angle per arm joint), theta a device
shape (one per module, URDF angles). Two angles a whole turn apart are the same joint shape.

STEP 1, THE PLAN. In this order: the dump's urdf_sha256 must match the URDF (else NOT CHECKED
`R4 not checked: the plan is not shown to be for this URDF`); a model (else NOT CHECKED
`R4 no plan`); at least one module per robot joint (else FAIL `R4 a robot joint has no module`,
value 0); no malformed frame, sign or record (`arm.plan_problems()`, else NOT CHECKED
`R4 not checked: the plan has malformed fields`); no module beyond the robot joints (else NOT
CHECKED `R4 not checked: a module is not a robot joint`); no joint whose stops overlap all the
way round, engaged or with their solids overlapping under the engagement minimum (common.stops
`solids_overlap_all_round`; else FAIL `R4 a joint cannot move`, value 0); every joint a
revolute or continuous
URDF joint with limits (else NOT CHECKED `R4 not checked: a joint the rule cannot turn`).

THE DEVICE (`device.py`). Joint j moves in the interval S_j its shared stop row gives
(checker.common.stops, `travel_state`): HELD, the measured travel `held_travel_deg`; NOT
ENGAGED with the two blocks' solids overlapping by more than the collision tolerance radially
and axially (`solids_meet`), only their free arc (`contacts_deg`; the stop pair is exempt from
the collision model, so the solids are measured here; EXO-880); FREE, NOT SOLID, DETACHED or
NOT ENGAGED otherwise, every angle (nothing holds it; a stop solid stays in the collision
model). The axis sign is the measured one, the same for the stop travel and the
kinematics. The device's flange is F(theta) = B_n(theta) F_0: B_n the last body by the plan's
own product of exponentials, F_0 = T(0) the robot flange's home frame (the corpus `flange_link`,
null: the tip link; `flange_from_tip` is the same fixed transform, tested on all 30 arms). The
planned mount is rule 2's.

STEP 2, HOME (`reach.find_home`). Per joint, z_j = 0, or the nearest URDF limit when 0 lies
outside the limits [l_j, u_j]; the box H_j = the piece of S_j inside [l_j, u_j] (modulo turns)
nearest z_j; the URDF zero moved into H_j. If the device's parts meet there, home is the first
collision-free shape on rings of HOME_STEP_DEG around it (HOME_DIRECTIONS directions each, seed
SEED_HOME, out to HOME_MAX_DEG; each point moved into H) that is also a pose the robot itself
can take: inside its URDF limits and, where a robot model exists, free of its own collisions
(`reach.robot_can_take`; EXO-880: gen-v3 Panda passed 24 of 24 from a home moved 38.86 deg that
the robot's model rejected). The card reports `home_source`,
`home_moved_deg` (Euclidean, from the zero) and `home_moved_max_deg`. No free shape found: FAIL
`R4 the device collides with itself at home`, value 0; a joint whose stops never meet its
limits (H_j empty): FAIL `R4 a joint's stops never meet its URDF limits`, value 0.

STEP 3, MEASURE.
- Targets (`targets.py`): q uniform in B = prod_j [l_j, min(u_j, l_j + 360)] (continuous:
  [-180, 180]), seed SEED_TARGETS; where a robot collision model exists
  (`arm.robot_collision()`: meshes, YAM's vendored, partial without its gripper; or the URDF's
  primitive geometry, Sawyer) a q where the robot hits itself is drawn again (at most 4 draws
  per target). The target is the robot's flange frame T(q). This weights a pose by
  1 / |det J| summed over the robot shapes reaching it: poses near singular shapes and with
  several inverse kinematics branches weigh more than under a uniform measure on poses, the
  workspace boundary less (EXO-549).
- Travel from home (`reach.travel_from_home`): bodies j and j + 1 move against each other by
  joint j alone, so joint j turned alone from h_j both ways (to the ends of S_j; a free joint a
  turn each way) is cut where they first meet: R_j, and inside R neighbouring bodies never meet.
- Certified moves (`contacts.py`): on a straight joint move a + s d (s from 0 to 1), body j
  relative to a still body i moves by joints i .. j - 1; a point of body j strays from the chord
  of its end positions by at most (sum |d_k|)^2 rho / 8 (d in rad, rho its distance from the
  axis point of joint j - 1, plus the axis-point distances i .. j - 1) and travels at most
  (sum |d_k|) rho; for one joint alone the arc's own sag rho (1 - cos(d / 2)). A primitive's
  swept volume is inside the hull of its two placements grown by that sag; a segment whose
  swept volumes meet nothing (GJK) is free, else it is halved, left first, until its parts
  travel under RESOLUTION_MM, where the shape at the far end decides. Segments travelling over
  SWEEP_COARSE_MM are tested with bounding spheres only (speed: the answer is the same). Exact to
  RESOLUTION_MM: a contact cannot fall between samples.
- Witness box (`reach.witness_box`): R_j narrowed to [l_j, u_j] around h_j when they share one
  piece, else R_j (it crosses the limits' seam: robot angles on both sides are reached by turning
  the long way).
- Witnesses (`search.py`): theta in the box, inside the URDF limits (modulo turns), with
  |p(F(theta)) - p(T)| <= POSE_TOL_MM and angle(R(F(theta)) R(T)^T) <= POSE_TOL_DEG. Every witness
  is confirmed by the device's forward kinematics, the robot's own angles included. Search: (1)
  q moved by whole turns into the box; (2) damped least squares (IK_DAMPING, steps of at most
  IK_MAX_STEP_RAD, clamped into the box, stopping at IK_EXIT_FRACTION of the tolerance) from the
  clamped q and the IK_SEEDS - 1 device samples nearest the target (position plus ROT_SCALE_MM
  per rad), IK_ITERS steps; (3) IK_SEEDS_DEEP more seeds (twice on 7 joint arms) at
  IK_ITERS_DEEP steps, half from the 200 nearest samples, half from all, seed SEED_IK. The device
  sample: DEVICE_SAMPLES shapes uniform in the box and inside the limits, seed SEED_DEVICE,
  their flange positions in a scipy KDTree (the 3 x k nearest, ranked by position plus
  ROT_SCALE_MM per rad; EXO-885). The device chain, its flange and Jacobian are a pinocchio
  model (checker.common.kinematics.DeviceModel); the damped least squares is pinocchio's
  documented pattern with numpy's solver. A solution within DEDUPE_DEG of one tried is
  skipped; at most WITNESS_TRIES witnesses per target.
- Outcome (`covered.py`): covered, when a witness has no contact (`contacts.at`, every body
  pair) and a certified move joins it to home or to one of the ROADMAP_TRIES nearest reached
  witnesses (reached witnesses join the roadmap); blocked (a free witness, no certified move;
  or q fits the stops and confirms but lies beyond a cut of R); colliding (every witness in
  contact); unresolved (no witness: the search stopped on its budget, a give-up); proven, cause
  `not reachable from home`: the target lies outside the flange's certified reach over the
  witness box (`reach.FlangeReach`). The flange is R_0(t_0) ... R_n-1(t_n-1) applied to F_0, each
  R_k a turn about module k's axis at t = 0; from the last joint to the first, the positions
  reached so far stay inside a ball (c, r): turning it by t in [lo, hi] keeps it inside the ball
  round c turned by the mid angle, radius r + 2 rho sin(h / 2) (rho: c's distance from the
  axis, h: half the range, at most 180 deg), and inside the ball round c's foot on the axis,
  radius rho + r (the smaller is kept); orientations inside a ball of angle growing by h; also
  the sphere |p - o_1| <= sum_k |o_k+1 - o_k| + |p(F_0) - o_n|. A target beyond either ball (by
  more than the tolerances) is reached by no shape from home inside the limits: a proof, so it
  is a loss with a named cause (coordinator, 2026-12-01: a chain that cannot move its tip must
  fail; Codex's chain with every axis on one line keeps its flange on one circle).
- The estimate (`estimate.py`): batches of BATCH_TARGETS until the Wilson interval at
  INTERVAL_Z lies wholly above or below PASS_MARK, or MAX_TARGETS, or an empty batch. The value
  `covered_share` = covered / N. The interval is nominal (the stopping is adaptive and witnesses
  join the roadmap for later targets).

STEP 4, DECIDE (`check.decide`), in this order: no target: NOT CHECKED
`R4 not checked: no target`; placeholder limits (corpus `limits_placeholder`): NOT CHECKED
`R4 not checked: placeholder URDF limits`, the value shown; covered_share >= PASS_MARK (less
1e-12): PASS; else `undecided_value` = (covered + unresolved) / (N - colliding without a robot
model) under PASS_MARK: FAIL `R4 covered share under 95 percent`; else NOT CHECKED, naming
`R4 not checked: the search gave up on the targets that decide it` when targets were given up,
and `R4 not checked: no robot model to tell the poses the robot cannot take` when, without a
robot model, colliding targets were counted. "Losses with a named cause" are proven, blocked
and colliding targets (decision 7 says "proven"; blocked and colliding are not proofs, see
"Open").

## Constants

In `check.py`, each with its reason:

| constant | value | reason |
|---|---|---|
| PASS_MARK | 0.95 | the owner's mark |
| OTHER_MARKS | 0.90, 0.95, 0.99 | information: the value against other marks |
| POSE_TOL_MM, POSE_TOL_DEG | 1.0, 0.5 | a pose matches (EXO-549) |
| BATCH_TARGETS, MAX_TARGETS, INTERVAL_Z | 500, 4000, 1.96 | batches until the interval clears the mark |
| SEED_POS, SEED_DEVICE, SEED_TARGETS, SEED_IK | 5352, 5353, 5354, 5356 | scorer-3's streams: the same targets |
| SEED_HOME | 5357 | the free-home directions (new) |
| DEVICE_SAMPLES, ROT_SCALE_MM | 60000, 100 | the IK seed pool and its nearest-pose ranking |
| IK_SEEDS, IK_ITERS | 20, 40 | EXO-549: 20 seeds |
| IK_SEEDS_DEEP, IK_ITERS_DEEP | 20, 80 | Codex EXO-579, Fable EXO-587; twice on 7 joints |
| IK_DAMPING, IK_MAX_STEP_RAD, IK_EXIT_FRACTION | 5.0, 0.3, 0.5 | scorer-3's damped least squares |
| WITNESS_TRIES, DEDUPE_DEG | 40, 0.5 | witnesses per target (scorer-2 tried 6), distinct by this much |
| RESOLUTION_MM | 0.01 | every move and turn exact to this much point travel |
| SWEEP_COARSE_MM | 60 | speed only (measured 2 to 3 times faster, same outcomes) |
| ROADMAP_TRIES | 3 | a witness is joined from home or from this many nearest |
| HOME_STEP_DEG, HOME_DIRECTIONS, HOME_MAX_DEG | 2, 16, 180 | the free-home search |
| POS_ROBOT_SAMPLES, POS_VOXEL_DIV, POS_IK_SEEDS | 4000, 40, 3 | C_pos (EXO-549) |
| TOOL_BOX_MM | 60 x 80 x 100 | the tool box share (Codex EXO-596) |
| CHEAP_TARGETS, CHEAP_DEVICE_SAMPLES, CHEAP_IK_SEEDS, CHEAP_POS_SAMPLES, CHEAP_HOME | 24, 1500, 6, 60, (10, 8, 60) | `CHEAP`, the tests' settings |

`Settings` bundles every sample count and effort, built by name: `STORED` (the values above) and
`CHEAP`. Reason codes are named constants too: NO_MODULE, JAMMED, OUTSIDE_LIMITS, NO_FREE_HOME,
UNDER, NOT_THIS_URDF, NO_PLAN, UNMEASURABLE, EXTRA_MODULE, UNTURNABLE, NO_TARGET, GAVE_UP,
NO_ROBOT_MODEL, PLACEHOLDER. Numerical constants of the steps (module tops): intervals.py
TURN_DEG, ANGLE_EPS_DEG 1e-9, TURN_ROUND_EPS 1e-12, CLAMP_TURNS 3, NO_LIMIT_DEG; targets.py
DRAWS_PER_TARGET 4; search.py SEED_POOL 200,
NEAREST_OVERSAMPLE 3, DEEP_ARM_JOINTS 7, DRAWS_PER_SAMPLE 4; contacts.py CACHE_DECIMALS 6, TINY,
SAG_FACTOR 1/8; estimate.py PASS_SLACK 1e-12; information.py TOOL_LIFT_MM 0.1,
ANY_ROTATION_DEG, SHARE_DIGITS, TASK_REACH, TASK_HEIGHT, TASK_AXIS_DEG, TASK_CELL_DIV,
TASK_ANGLE_BIN_DEG. Shared: `checker.common.collision.COLLISION_TOL_MM` (0.1 mm).

## Reasons

The keys of `REASONS` in `check.py`. FAIL, value 0: `R4 a robot joint has no module`,
`R4 a joint cannot move`, `R4 a joint's stops never meet its URDF limits`,
`R4 the device collides with itself at home`. FAIL on the value:
`R4 covered share under 95 percent`. NOT CHECKED:
`R4 not checked: the plan is not shown to be for this URDF`, `R4 no plan`,
`R4 not checked: the plan has malformed fields`, `R4 not checked: a module is not a robot joint`,
`R4 not checked: a joint the rule cannot turn`, `R4 not checked: no target`,
`R4 not checked: the search gave up on the targets that decide it`,
`R4 not checked: no robot model to tell the poses the robot cannot take`,
`R4 not checked: placeholder URDF limits`.

## Numbers reported

`covered_share` (EXO-549's C_pose_cf), `ci95_low`, `ci95_high`, `targets`, `home_in_collision`,
`home_moved_deg` and `home_moved_max_deg` (0 when home is the URDF zero), `unresolved_share`, `targets_covered`, `targets_lost_to_a_cause` (proven, blocked, colliding),
`targets_proven_not_covered`, `targets_search_gave_up`, `undecided_value` (step 4).

## Information only (never the verdict)

Computed after the verdict; an error is reported as `information_error`, never raised.
`stop_only_bound` (the measure's own targets with no links and nothing to collide: reached
targets count, given-up ones searched again inside the stops; value, covered, targets,
searched_again, outcomes; Fable EXO-603), `C_pose_cf_tool_box` (covered witnesses also free with
the TOOL_BOX_MM box on the flange; a lower bound), `lost_to_pairs` (share of all targets lost to
each pair of parts: a colliding target's first contact, a blocked one's move from home or cut),
`C_conf` and `C_conf_closed_form` (the stops alone; a zero-width URDF range is one angle),
`C_pos` (flange position voxels in the witness box, no collisions), `C_task`, `C_task_targets`,
`C_task_cells` (EXO-549's task region over the drawn targets, cell averaged), `outcomes`,
`joints_cut_off_from_home`, `joint_states`, `home_note` (one sentence: HOME MOVED, by how much,
and every pair of parts touching at the URDF zero), `home_deg`, `home_source`, `home_moved_deg`,
`home_moved_max_deg`, `home_moved`, `met_at_urdf_zero`, `touching_at_urdf_zero`,
`target_distribution`,
`robot_collision_model`, `robot_model`, `robot_model_partial`, `targets_drawn`,
`targets_rejected_robot_self_collision`, `flange_link`, `flange_note`, `reach_bound_mm`,
`device_samples`, `stop_intervals_deg`, `witness_box_deg`, `at_marks`.

Not ported from scorer-3: C_task_cf, C_pos_cf, C_conf_cf (scorer-3 added its shapes to the
roadmap, so information moved the verdict), criteria v0's sampled "nothing touches" sweep.

## What a PASS does not cover

On every result's `not_checked` (`PASS_DOES_NOT_COVER` in `check.py`): a sample, not a proof (at
most 5 percent of the sampled poses lost; the interval is nominal); a give-up counts as not
covered; moves from home are straight in joint space from home or a few reached shapes (another
route is not searched); without a robot model the targets include poses the robot cannot take;
the planned mount is rule 2's; no table, environment, cables or tool in the verdict; convex
proxies, overlaps under 0.1 mm and contacts shorter than RESOLUTION_MM of travel not counted.

## Implementation choices (what the owner did not decide; Codex EXO-673, Fable EXO-720)

- Targets uniform in joint angles over one turn per joint (pose-volume weighting gave YAM gen-v0
  0.660 against 0.625, Fable); robot self-collisions removed only where a model exists (YAM,
  Sawyer).
- Another inverse kinematics branch counts (10 of 75 covered YAM gen-v0 targets, Fable).
- Home: the nearest free shape is the first on seeded rings, nearest to HOME_STEP_DEG.
- Moves: straight from the ROADMAP_TRIES nearest reached witnesses, then home.
- A partial robot model (YAM without its gripper mesh) counts as a model; its gap is reported.
- A stop under the engagement minimum whose solids still overlap limits the joint to its free
  arc, and jams it when they overlap all the way round (EXO-880: 0.99 mm engagement at every
  angle passed 24 of 24).
- The verdict reads the value, not the interval.
- Generator v5's printed material is drawn as the collision model's parts, over the whole range
  (EXO-965, `checker.common.model`): a stator block's buttress on the stator's body, a link
  block's pad ear on the link's, a cup (the end link's second body, role `cup`) on the last
  body, a register boss standing proud of the face round its corner circle (a hex boss's turn
  is not recorded) less its cut-outs (`scallops`, in convex pieces, EXO-983); recesses, notches, pockets and bores are not cut (the solid is kept, which
  only lowers coverage). R4-37.

## Cost

See EXO-639 for the measured times at STORED (certified moves cost more than the 5 deg samples
they replace). CHEAP: the rule's tests run in about 160 s.

## Checklist lines not tested

- R4-26: the input is a planner-format plan of the published YAM (C596/results/yam-claim.json),
  not in the repository; the tool box itself is tested by R4-25 and FR_14.
- R4-29: SO-101 with A5 slid by the planner; the slid plan is not stored and cannot be rebuilt
  from a dump without the planner; contacts at rest are tested by R4-01, R4-02, R4-27, R4-28.

## Owner answers (coordinator, 2026-12-01, defaults the owner may override)

- Decision 7 reads "losses with a named cause" (beyond reach, blocked, colliding); a give-up is a
  target the search stopped on its budget; a target outside the certified reach is a proven
  loss, `not reachable from home`: Codex's chain that cannot move its tip FAILS near 0 (R4-08).
- No robot model: NOT CHECKED with the measured number when only colliding targets would make
  the FAIL (no assumed self-collision share).
- YAM's mesh set without the gripper counts as a model, its gap reported.
- Home moved off a contact is intended (device collisions only lower rule 4); the card says so
  first (`home_note`, `home_moved_deg`). The moved home is a pose the robot can take (EXO-880).

## Open (owner)

- The task region as a co-headline (Fable EXO-592).

## Changes from scorer-3 (fixes)

Exact single-joint travel and certified moves (R4-05, Codex EXO-673 #1, Fable EXO-716);
witnesses inside the URDF limits (EXO-718); the measured axis sign and the closed-form stop
travel from the shared rows (Codex #2, #3); home kept inside the limits, or moved to the
nearest free shape; NOT CHECKED for no plan, give-ups, no robot model, no target; a jammed joint
fails with 0; information never moves or blocks the verdict; the stop-only bound on the same
targets; C_task tagged.

## Parity with scorer-3

`scorer3.py` reads verdict `rules.4` of the v1 card ('not checked' when `scoreable` is false),
numbers `value` (as `covered_share`), `ci95`, `targets`, `home_in_collision`,
`unresolved_share`, codes from `reason_code_counts`; `CODE_MAP` translates the renamed codes. The
results on the new shared code, arm by arm, and every difference: EXO-639 and its children; the
first build's per-target comparison: `tests/fixtures/verification/`.
