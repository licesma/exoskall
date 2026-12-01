# Rule 4: Covers the robot's reach

## The rule, in the owner's words

"Covers the robot's reach: at least 95 percent of the robot's end effector positions and
orientations, counting only poses free of the device's own collisions." (Esteban, criteria v1,
EXO-528: "what percentage of the robot's end effector position and orientation can we cover";
pass mark "95 percent of position plus orientation, counting only collision-free device poses".)

## Decisions already taken

- "Nothing touches except the stops" is no longer a rule: device collisions lower this number,
  and a joint blocked before its stop shows here (owner, 2026-11-30).
- Reachable from home (Fable EXO-580, adopted in scorer-3): a collision-free shape counts only
  if the device can get there from home without passing through a collision.
- NOT CHECKED, never FAIL, when the number cannot mean anything: no plan, or URDF limits the
  corpus calls placeholders (Koch v1.1, ARX L5; the value is shown).
- Information beside the verdict, never in it: the stop-only bound, the tool box share, C_pos,
  C_conf, the share of targets lost to each pair of parts.

## The rule as code

`check(arm, settings=STORED)` in `check.py`, one step per module:

| step | module | what it does |
|---|---|---|
| 0 | `check.py` | no plan: NOT CHECKED; a joint that cannot move: FAIL `R4 not evaluated` |
| the device | `device.py` | the plan's own axes, each joint inside its stops, carrying the flange |
| 1 | `reach.py` `valid_home` | home inside the stops and the URDF limits; a contact there: FAIL |
| 2 | `targets.py` | draw the robot's target poses |
| 3 | `search.py` | find device shapes reaching each target, each confirmed by forward kinematics |
| 3 | `contacts.py`, `reach.py` | free of the device's own collisions, reached from home |
| 4 | `estimate.py` | each target's outcome; the share covered with its 95 % interval |
| info | `information.py` | stop-only bound, tool box, lost to each pair, C_conf, C_pos |

## Exact definition

Angles in degrees, lengths in mm. q is a robot shape (one angle per arm joint), theta a device
shape (one per module, URDF angles).

TARGETS (`targets.py`). q is drawn uniformly in the box B = prod_j [l_j, min(u_j, l_j + 360)]
of the ORIGINAL URDF limits (a joint without limits: [-180, 180]), seed SEED_TARGETS. Where a
robot collision model exists (`arm.robot_collision()`: the robot's meshes, for YAM vendored in
checker/common/robot_models/yam, or the URDF's own primitive collision geometry, Sawyer), a q
where the robot hits itself is drawn again (at most 4 draws per target wanted); otherwise it is
kept, and the card says so. The target is the robot's flange frame T(q), the corpus
`flange_link` (null: the tip link; the corpus `flange_from_tip` is the same fixed transform from
the tip) by the checker's own URDF forward kinematics.
What this distribution weights: a pose counts once per robot shape that reaches it and in
proportion to how densely shapes crowd there (1 / |det J|), so poses near singular shapes
(stretched arm, aligned wrist axes) and poses with several inverse kinematics branches weigh
more than under a uniform measure on poses, and the workspace boundary less. A stated choice
(EXO-549), not a uniform measure on positions and orientations.

DEVICE (`device.py`). Joint j moves in its stop interval S_j = [a_j, b_j] (`arm.stops()`, the
measured contacts; a joint without a stop block turns freely). The device's flange is
F(theta) = B_n(theta) F_0: B_n the last body's transform by the plan's own product of
exponentials (`arm.model.body_T`), F_0 = T(0) the flange's home frame. One flange definition for
robot and device.

HOME (`reach.valid_home`). h_j = the angle of S_j, whole turns allowed, nearest to z_j that also
lies in [l_j, u_j] modulo a turn, where z_j = 0, or the nearest URDF limit when 0 lies outside
the limits (Panda joint 4, FR3 joints 4 and 6, Jaco2 joints 2 and 3). Every joint whose home is
not 0 is listed on the card (`home_moved`) with its reason. If the device's own parts meet at h:
FAIL `R4 the device collides with itself at home`, C_pose_cf = 0.

TRAVEL FROM HOME (`reach.travel_from_home`, `contacts.Contacts.turning`). Bodies j and j + 1 move
against each other by joint j alone, so a contact between them blocks every shape beyond it.
Joint j is turned alone from h_j both ways (to the stop ends; a free joint one turn each way);
R_j = [c_j-, c_j+] is the interval before its two bodies first meet. EXACT to
REACH_RESOLUTION_MM: each REACH_STEP_DEG step's swept volume (the hull of the moving part at both
ends of the step, grown by the arc's sag rho (1 - cos(step / 2))) is tested by GJK, and a step
that may touch is halved until its parts travel under the resolution; the shape at the far end
then decides. A contact cannot fall between samples. Inside R, neighbouring bodies never meet.

WITNESSES (`search.py`). theta is a witness of target T when theta lies in R and
|p(F(theta)) - p(T)| <= C_POSE_TOL_MM and angle(R(F(theta)) R(T)^T) <= C_POSE_TOL_DEG. Every
witness is confirmed by the device's forward kinematics, the robot's own joint angles included.
The search, in order: (1) q moved by whole turns into R (a full-turn joint matches modulo a
turn); (2) damped least squares (lambda IK_DAMPING, steps of at most IK_MAX_STEP_RAD, clamped
into R, stopping at IK_EXIT_FRACTION of the tolerance) from the clamped q and the
C_IK_SEEDS - 1 device samples nearest the target (position plus C_ROT_SCALE_MM per rad),
C_IK_ITERS steps: other inverse kinematics branches; (3) C_IK_SEEDS2 more seeds (twice on arms
of 7 joints) at C_IK_ITERS2 steps, half from the 200 nearest samples, half from all, seed
SEED_IK. The device sample: C_DEVICE_SAMPLES shapes uniform in R inside the URDF limits, seed
SEED_DEVICE, hashed by flange position in C_HASH_MM cells. A solution within C_DEDUPE_DEG of one
already tried is skipped; at most C_CF_TRIES witnesses per target.

COVERED (`estimate.Judge`). A target is covered when one of its witnesses theta has no contact
(`contacts.at`: every body pair, the plan's convex proxies, overlaps under 0.1 mm not counted)
and is reached from home: a straight joint-space move from h, or from one of the
C_ROADMAP_TRIES nearest witnesses already reached, free at every C_PATH_STEP_DEG of the largest
joint move (bodies that are not neighbours; neighbours are free inside R). Reached witnesses
join the roadmap. Outcomes: covered; blocked (a free witness none of whose moves is free, or q
fits S but lies beyond a cut of R); colliding (witnesses, all in contact); unresolved (no
witness: the search gave up); proven (|p(T) - o_1| > sum_k |o_k+1 - o_k| + |p(F_0) - o_n| +
C_POSE_TOL_MM, o_k a point on module k's axis: no shape can reach it).

THE NUMBER. C_pose_cf = covered / N. Its interval: Wilson at z = C_POSE_Z. N grows in batches
of C_POSE_SAMPLES until the interval lies wholly above or below RULE4_PASS, or N = C_POSE_MAX.
PASS when C_pose_cf >= RULE4_PASS (less 1e-12, float noise) and the limits are not placeholders.
C_pose_cf is a lower bound of the share under this distribution: unresolved targets count as
not covered, and a blocked move does not prove a witness unreachable.

## Constants

In `check.py`, each with its reason:

| constant | value | reason |
|---|---|---|
| RULE4_PASS | 0.95 | the owner's mark |
| RULE4_MARKS | 0.90, 0.95, 0.99 | information: the value against other marks |
| C_POSE_TOL_MM, C_POSE_TOL_DEG | 1.0, 0.5 | a pose matches (EXO-549) |
| PLACEHOLDER_WORD | 'placeholder' | a corpus note with it: the limits are not the robot's |
| C_POSE_SAMPLES, C_POSE_MAX, C_POSE_Z | 500, 4000, 1.96 | batches until the 95 % interval clears the mark |
| C_SEED, SEED_DEVICE, SEED_TARGETS, SEED_IK | 5352, +1, +2, +4 | scorer-3's streams (+3 was its task region): the same targets |
| C_DEVICE_SAMPLES, C_HASH_MM, C_ROT_SCALE_MM | 60000, 20, 100 | the IK seed pool and its nearest-pose search |
| C_IK_SEEDS, C_IK_ITERS | 20, 40 | EXO-549: 20 seeds |
| C_IK_SEEDS2, C_IK_ITERS2 | 20, 80 | Codex EXO-579 (Panda target 10, eighth seed), Fable EXO-587 (28 of 120 given-up Panda targets had a free shape); twice on 7 joints |
| IK_DAMPING, IK_MAX_STEP_RAD, IK_EXIT_FRACTION | 5.0, 0.3, 0.5 | scorer-3's damped least squares, unchanged |
| C_CF_TRIES, C_DEDUPE_DEG | 40, 0.5 | witnesses tried per target (scorer-2 tried 6), distinct by this much |
| REACH_STEP_DEG, REACH_RESOLUTION_MM | 5.0, 0.01 | the exact walk: first step (speed only), resolution (an overlap at most this much deeper than 0.1 mm can be missed) |
| C_PATH_STEP_DEG, C_ROADMAP_TRIES | 5.0, 3 | moves from home sampled; Fable EXO-590 |
| C_POS_ROBOT_SAMPLES, C_POS_VOXEL_DIV, C_POS_IK_SEEDS | 4000, 40, 3 | C_pos, information (EXO-549) |
| TOOL_BOX_MM | 60 x 80 x 100 | the tool box share, information (Codex EXO-596) |
| CHEAP_TARGETS, CHEAP_DEVICE_SAMPLES, CHEAP_IK_SEEDS, CHEAP_POS_SAMPLES | 24, 1500, 6, 60 | `CHEAP`: the tests' settings, every step and branch in seconds |

Numerical constants of the steps (module tops): device.py TURN_DEG, ANGLE_EPS_DEG 1e-9,
TURN_ROUND_EPS 1e-12, CLAMP_TURNS 3; targets.py DRAWS_PER_TARGET 4, NO_LIMIT_DEG; search.py
SINGULAR 1e-18, HASH_RINGS 10, SEED_POOL 200, NEAREST_OVERSAMPLE 3, DEEP_ARM_JOINTS 7;
contacts.py CACHE_DECIMALS 6; estimate.py PASS_SLACK 1e-12; information.py TOOL_LIFT_MM 0.1,
ANY_ROTATION_DEG, SHARE_DIGITS. Shared: `checker.common.collision.COLLISION_TOL_MM` (0.1 mm).

`Settings` bundles every sample count and effort; `STORED` holds the values above, `CHEAP`
(tests) fewer targets, device samples and seeds. Cost at STORED: see "Cost".

## Failure reasons

The keys of `REASONS` in `check.py`:

- `R4 no plan`: NOT CHECKED. No model of the plan (no geometry, or a plan made for another URDF).
- `R4 not evaluated`: FAIL. A joint whose stop blocks overlap at every reference has no travel;
  the device cannot move it (scorer-3's verdict; open for the owner, see below). The text never
  says "under 95 percent" (Codex EXO-581).
- `R4 the device collides with itself at home`: FAIL, C_pose_cf = 0; the two parts are named.
- `R4 C_pose (collision-free) under 95 percent`: FAIL, with C_pose_cf, its interval, N, the mark.
- `R4 not scoreable: placeholder URDF limits`: NOT CHECKED, the value shown in its numbers.

## Numbers reported

`C_pose_cf`, `ci95_low`, `ci95_high`, `targets`, `home_in_collision`, `unresolved_share`,
`targets_covered`, `targets_proven_not_covered` (beyond the reach bound), `targets_search_gave_up`
(unresolved).

## Information only (never the verdict)

`stop_only_bound` (the same `coverage` with no links and nothing to collide: value, interval,
targets, outcomes; Fable EXO-603), `C_pose_cf_tool_box` (covered witnesses also free with the
TOOL_BOX_MM box on the flange; a lower bound), `lost_to_pairs` (share of all targets lost to
each pair of parts: the first contact of a colliding target's first witness, the move from
home of a blocked one, or the cut of its joint), `C_conf` (the robot's own shape fits the stops
and confirms) and `C_conf_closed_form`, `C_pos` (flange position voxels, no collisions),
`outcomes`, `joints_cut_off_from_home`, `home_deg`, `home_moved`, `target_distribution`,
`robot_collision_model`, `targets_rejected_robot_self_collision`, `reach_bound_mm`,
`stop_intervals_deg`, `travel_intervals_deg`, `at_marks`.

Not ported from scorer-3 (not asked for in the decided rule, each a full extra search): C_task
and C_task_cf (the task region; a co-headline is open, Fable EXO-592), C_pos_cf, C_conf_cf
(scorer-3 added its shapes to the roadmap, so information moved the verdict), criteria v0's
sampled "nothing touches" sweep.

## What a PASS does not cover

On every result's `not_checked` (`PASS_DOES_NOT_COVER` in `check.py`):

- It is sampled: a PASS means no more than 5 percent of the sampled poses were lost, not that
  every pose is covered; the interval says how sure.
- A target the search gives up on counts as not covered: C_pose_cf is a lower bound.
- Moves from home are checked every C_PATH_STEP_DEG between bodies that are not neighbours: a
  thinner blockage there can be missed (one joint turning alone is followed exactly).
- The robot's other inverse kinematics branches are not drawn as targets (robot shapes are drawn;
  the device side searches many seeds).
- No table, environment, cables; the tool is information. The plan's convex proxies, not CAD.

## Cost

The device's own collision test dominates (60 to 90 ms per shape on this laptop). Measured at
STORED (stop-only bound, the measure and the information together, one process): YAM gen-v2
103 s (scorer-3 434 s), Dobot CR5 gen-v0 90 s (316 s), YAM gen-v0 with its meshes 124 s
(965 s). Arms whose witnesses need many moves from home (scorer-3: Panda gen-v0 5,003 s, Kinova
Gen3 6,194 s, xArm7 6,285 s) are expected to stay long (the moves are the same; the exact walk,
5 to 7 times faster than scorer-3's, and the dropped task region save the rest). The stop-only
bound runs up to C_POSE_MAX targets when it sits near the mark (UR arms). CHEAP: seconds; the
rule's 35 tests about 90 s.

## Checklist lines not tested

- R4-26: the input is a planner-format plan of the published YAM (C596/results/yam-claim.json),
  not in the repository; the tool box itself is tested by R4-25.
- R4-29: SO-101 with A5 slid by the planner; the slid plan is not stored and cannot be rebuilt
  from a dump without the planner; a contact at rest is tested by R4-27 and R4-28.

## Open (owner)

- `R4 not evaluated` (a joint with no travel): FAIL as scorer-3, or NOT CHECKED.
- The task region as a co-headline (Fable EXO-592).

## Changes from scorer-3 (fixes)

- One joint turning alone from home is followed exactly (swept volumes), not every 0.25 deg:
  Codex's plates touching only near 4.132102 deg now cut joint 2 (R4-05). Where scorer-3's walk
  found a contact, the cut moves by less than its 0.25 deg step (YAM joint 5 -11.125 against
  -11.0, ARX joint 2 -14.871 against -14.75, FR3 joint 2 98.372 against 98.25).
- Home stays inside the URDF limits as well as the stops, and every joint moved is stated.
- No plan: NOT CHECKED `R4 no plan` (scorer-3: FAIL `R4 not evaluated`).
- Information never moves the verdict: scorer-3's C_conf_cf added its shapes to the roadmap.
- New: the share lost to each pair of parts, the counts proven not covered and given up, the
  stop-only bound on every card.

## Parity with scorer-3

`scorer3.py` reads verdict `rules.4` of the v1 card ('not checked' when `scoreable` is false),
numbers `value`, `ci95`, `targets`, `home_in_collision`, `unresolved_share`, codes from
`reason_code_counts`; no code is renamed.

Port, target by target (`tests/fixtures/verification/compare_scorer3.py` and its logs): scorer-3's
own `Workspace.pose_test` and this rule's `Judge` on the same small settings (30 to 40 targets,
3,000 device samples), YAM gen-v0, Dobot CR5, UR5e, Panda, Kinova Gen3, ARX L5 (gen-v0) and
SO-101 gen-v2: 0 differences in outcome, with scorer-3's travel intervals given to the checker,
and on YAM and ARX also with the checker's own exact walk.

`checker/parity.py --rules 4` at STORED (logs beside the script):

| arm | result |
|---|---|
| YAM gen-v2 (its meshes) | same: pass, 1.000, interval, 500 targets, codes |
| Dobot CR5 gen-v0 | same: fail, 0.812, interval, 500 targets, unresolved 0.062, codes |
| YAM gen-v0 (its meshes) | same verdict, 0.656, interval, 500 targets, codes; `unresolved_share` 0.0 against 0.344 |

The one difference: the stored YAM gen-v0 card was computed before scorer-3 labelled "blocked"
the targets whose own shape lies beyond a joint's cut (39337a6, "the value is unchanged"; the
card also lacks the tool box share added later). scorer-3 at df7949b labels the same targets
blocked (`compare_yam_gen-v0_*.log`: 15 of 40 blocked by both). The other 28 arms were not
re-run at STORED (hours of CPU on a shared laptop); the per-target comparison covers the code.
