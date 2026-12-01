# Rule 4: Covers the robot's reach

## The rule, in the owner's words

"Covers the robot's reach: at least 95 percent of the robot's end effector positions and
orientations, counting only poses free of the device's own collisions." (Esteban, criteria v1,
EXO-528: "What percentage of the robot's end effector positions and orientations the
exoskeleton covers"; pass mark "95 percent of position plus orientation, counting only
collision-free device poses".)

## Decisions already taken

- "Nothing touches except the stops" is no longer a rule: device collisions lower this number,
  and a joint blocked before its stop shows here (owner, 2026-11-30).
- Placeholder URDF limits (the corpus notes say so: Koch v1.1, ARX L5) make the targets not the
  robot's: the value is shown, the rule is NOT CHECKED (scorer-3: "not scoreable").
- Reachable from home (Fable EXO-580, adopted in scorer-3): a collision-free shape counts only
  if it can be reached from home without passing through a collision.

## Exact definition (scorer-3's measure C_pose_cf, EXO-549 names)

TARGETS. Robot shapes drawn uniformly in the ORIGINAL URDF joint box (seed C_SEED + 2), each
joint of more than one turn taken over one turn from its lower limit, a continuous joint over
one turn; shapes where the robot hits itself are redrawn when a robot collision model exists
(`arm.robot_collision()`), otherwise kept (stated). The target is the robot's FLANGE frame
(`checker.common.flange.flange_link`) by the checker's own URDF forward kinematics.

DEVICE. The device's own product of exponentials (`arm.model.body_T`), each joint inside its
stop interval (`arm.stops()`: device_interval_deg; a joint with no stop turns freely), carrying
the robot's flange frame rigidly on its last rotor body (the physical mount is rule 2's).

WITNESSES. Every witness, the same joint angles included, is confirmed by the device's forward
kinematics: its flange within C_POSE_TOL_MM and C_POSE_TOL_DEG of the target. Search: the same
shape (modulo whole turns), then damped least squares from the clamped shape and the
C_IK_SEEDS - 1 nearest device samples (C_IK_ITERS steps), then, for a target still open,
C_IK_SEEDS2 more seeds (twice on 7 joint arms) at C_IK_ITERS2 steps; solutions within
C_DEDUPE_DEG of one already checked are skipped; up to C_CF_TRIES distinct solutions are checked
for device collisions (`checker.common.model.collides`).

REACHABLE FROM HOME. Home is URDF zero clamped into the stops; a device that collides there
scores 0. Each joint is first narrowed to the interval it reaches from home before its own two
bodies touch (C_REACH_STEP_DEG steps). A collision-free witness counts only if a straight
joint-space path joins it to home, or to one of the C_ROADMAP_TRIES nearest witnesses already
joined, free of collisions at every C_PATH_STEP_DEG.

OUTCOMES per target: covered, blocked, reached only in collision, unresolved (the search gave
up), proven unreachable (beyond the device's reach bound about module 1's axis point).
C_pose_cf = covered / targets: a LOWER bound; the unresolved share is published beside it.
Batches of C_POSE_SAMPLES targets are added until the 95 % Wilson interval
(`checker.common.sampling.wilson`) clears RULE4_PASS either way, or C_POSE_MAX targets.

Rule 4 PASSES when C_pose_cf >= RULE4_PASS (1e-12 slack).

## Tolerances and sample counts

All in `check.py` with a comment each: RULE4_PASS 0.95 (the owner's mark), RULE4_MARKS;
C_POSE_TOL_MM 1.0 and C_POSE_TOL_DEG 0.5 (EXO-549); C_POSE_SAMPLES 500, C_POSE_MAX 4000,
C_POSE_Z 1.96; C_SEED 5352; C_DEVICE_SAMPLES 60000; C_HASH_MM 20; C_ROT_SCALE_MM 100;
C_IK_SEEDS 20, C_IK_ITERS 40, C_IK_SEEDS2 20, C_IK_ITERS2 80 (Codex EXO-579: Panda target 10
was found by the eighth seed; Fable EXO-587: 28 of 120 "uncovered" Panda targets had a free
shape); C_CF_TRIES 40 (scorer-2 checked 6); C_DEDUPE_DEG 0.5; C_REACH_STEP_DEG 0.25,
C_PATH_STEP_DEG 5, C_ROADMAP_TRIES 3 (Fable EXO-590: a strut behind a blockage scored 0.962,
real 0.077). Information: C_POS_ROBOT_SAMPLES 4000, C_POS_VOXEL_DIV 40, C_POS_IK_SEEDS 3,
C_TASK_SAMPLES 300, C_TASK_MAX_DRAWS 60000, TOOL_BOX_MM 60 x 80 x 100; the v0 sweep
SINGLE_STEP_DEG 2, PAIR_STEP_DEG 10, RANDOM_POSES 2000, RANDOM_SEED 535. Shared:
`checker.common.collision.COLLISION_TOL_MM` (0.1 mm: shallower overlaps are not counted),
`checker.common.joint_ranges.SWEEP_MARGIN_DEG` (0.5).

## Failure reasons

The keys of `REASONS` in `check.py` (scorer-3's codes): `R4 no plan`,
`R4 C_pose (collision-free) under 95 percent`, `R4 the device collides with itself at home`,
`R4 not scoreable: placeholder URDF limits` (verdict NOT CHECKED, not FAIL), `R4 not evaluated`
(a joint with an empty stop interval; scorer-3 failed the rule; the builder decides with the
owner whether this is a FAIL, the device cannot move that joint, or NOT CHECKED).

## Numbers reported

`C_pose_cf`, `ci95_low`, `ci95_high`, `targets`, `home_in_collision`, `unresolved_share`.

## Information only (never the verdict)

C_pos, C_pose (collisions ignored), C_conf, C_conf_cf, C_conf_closed_form, C_task, C_task_cf,
C_pos_cf (pointwise, no path check); proven-not-covered share; the outcomes; joints cut off
from home; the tool box share (`C_pose_cf_tool_box`: covered witnesses also free with a
TOOL_BOX_MM box on the flange, a lower bound); the stop-only bound (EXO-603: the same targets
and search with no links and no collisions); criteria v0's sampled collision sweep (witness
pairs, free share alone, home collisions, exempt pairs, robot self-collision of the witnesses).

## Not checked

- A sampled measure is not a certificate: a target the search gives up on is not covered
  (unresolved), so C_pose_cf is a lower bound; a path check every 5 deg can miss a blockage
  thinner than that.
- Other inverse kinematics branches of the ROBOT are not searched for a target (the device
  search starts from many seeds, the robot side samples shapes).
- A table, the environment, cables: not modelled. The tool is information only.
- The target distribution is uniform in joint space (weights a pose by how many robot shapes
  reach it), a stated choice, not a uniform measure on poses.

## Inputs

`arm.model`, `arm.stops()`, `arm.robot_collision()`, `arm.urdf`, `arm.entry` (arm_joints,
base_link, notes for placeholder limits). Shared code: checker.common.flange (flange_link,
tool_direction), kinematics, model (collides, envelope_hits, pair_hits), transforms (rot_log,
mt, frame_along, wrap180), sampling (wilson, grid, rng, uniform_vector), collision (Prim),
joint_ranges (sweep_interval for the v0 sweep).

## Source in scorer-3 (port these here)

tools/score_arm.py at df7949b: class `Workspace` (line 3242 to 3870: robot_fk, device_fk,
pose_err, confirm, to_box, clamp, in_robot, free_at, path_free, reach_from_home, connect, ik,
prepare, nearest, pose_test, draw_targets, run, conf_closed_form; its `collides` is now
checker.common.model.collides), `solve_linear` (3196), `RULE4_PASS` and `RULE4_MARKS` (3878),
`stops_only_bound` (1653), the rule 4 part of `card_v1` (4171) and of `score` (4291, placeholder
flag); information: `rule4` (2463, the v0 sweep), `intervals` (2291), `grid` and `fmt_pose`
(2615). Already in common: wilson, grid, rot_log, mt, frame_along, flange_link, tool_direction,
RobotModel, RobotMeshModel. Tests to port: tools/test_score_arm.py
`PlantedFaults.test_collision_inside_a_joint_range`, `test_body_placed_in_collision`,
`test_configuration_coverage_is_exact`, `CodexAudit.test_clear_bore`,
`test_coverage_confirms_every_witness`, `test_panda_target_ten_is_covered`,
`FableAudit.test_placeholder_limits_are_not_scoreable`, `test_clash_at_home_scores_zero`,
`test_shapes_behind_a_blockage_are_not_counted` (the strut: `checker.common.model.Model.add_part`).

## Parity with scorer-3

`scorer3.py`: verdict `rules.4` of the v1 card ('not checked' when `scoreable` is false);
numbers `value`, `ci95`, `targets`, `home_in_collision`, `unresolved_share`; codes from the
card's `reason_code_counts` (R4). Same seeds and same order of draws give the same targets; YAM
was scored with its meshes (parity.py reads the mesh directory from the stored card). Known
differences: none expected. The run is long: run parity for rule 4 one arm at a time
(`--rules 4 --arms yam`).
