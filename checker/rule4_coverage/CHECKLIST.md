# Rule 4 checklist: every audit finding this rule must cover

One line per finding or planted fault: what it is, what rule 4 must do, its source issue, the
reproduction (temporary folders; copies in `tests/fixtures/audit_scripts/`), the input fixture
in `tests/fixtures/` (`*.patch.json`, rebuilt exactly by `checker.common.testing.patched_dump`),
and the scorer-3 test that encodes it today (tools/test_score_arm.py). Rule 4 is slow: tests use
fewer samples (scorer-3's tests lowered C_POSE_SAMPLES, C_DEVICE_SAMPLES and the sweep counts;
pass them as parameters rather than editing module constants). Write one test per line.

Tests: `tests/test_check.py`, one per line, named `test_R4_NN_...`, at `check.CHEAP` or on one
step alone; the fix round's findings (Codex EXO-673, Fable EXO-674 to 722) as `test_FR_NN_...`.
R4-26 and R4-29 cannot be reproduced from the repository (README "Checklist lines not tested");
R4-30 is planted (Codex's fold was on an older plan); R4-16 checks that rule 4's named contacts
equal the shared collision test (the solids are not in the repository). Changed by the fix
round's decisions: R4-02, R4-04 and R4-22 (a contact at the URDF zero moves home to the nearest
free shape, decision 9; R4-02 now passes: the strut sits at the end of joint 2's range), R4-08
(the certified reach proves its targets not reachable from home: FAIL near 0), R4-32 (its own
code, value 0).

Folders: C579 = /tmp/codex_exo/scratch_scorer, F580 = /tmp/exo580/work,
C596 = /tmp/codex_exo/scratch_review3, F597 = /tmp/exo597_review/scratch and out.

## Planted faults and reproductions

- **R4-01** PiPER link_34 40 mm thick: it cuts into module A3's stator at every angle (Fable r4_always). Home in collision, C_pose_cf 0, FAIL. EXO-590. F580/r4_always.py. recipe: section thickness 40. FableAudit.test_clash_at_home_scores_zero.
- **R4-02** a 30 x 4 x 4 mm strut through link_23 at home (Fable P1; scored 0.972 at 59fabb6). Home in collision, FAIL. EXO-590. F580/tunnel.py, tunnel2.log. recipe: `add_strut(q0 = 0)` in tools/test_score_arm.py with `checker.common.model.Model.add_part`. same test.
- **R4-03** the same strut 20 deg along joint 2 (Fable P2; scored 0.962, real 0.077). Joint 2 reaches 0 to about 13 deg from home; C_pose_cf under 0.3 (scorer-3 0.080). EXO-590. F580/tunnel.py, tunnel.log. FableAudit.test_shapes_behind_a_blockage_are_not_counted.
- **R4-04** PiPER link_23's plate moved into link_45's first straight (Codex home). Home in collision, FAIL. EXO-581. C579/collide/print_probes.py. `codex_plate_into_link_at_home.patch.json`. analogue of R4-01.
- **R4-05** two 0.5 mm plates 500 mm off the A2 axis that touch only at A2 = 4.132102 deg, between sampling grid angles (Codex off-grid; escaped 92 grid angles and two 2000-pose streams). A contact that exists must not be missed for falling between samples; 63 of 64 covered may still pass. EXO-581. C579/collide/off_grid.py, mini_gate.py. `codex_contact_off_grid.patch.json`. none.
- **R4-06** a 4 x 4 mm ribbon down the 13.8 mm through bore of link_12's pad (4.9 mm radial clearance) (Codex). No collision: the proxies keep the bore open. EXO-579. C579/collide/false_pose.py (copy collide_false_pose.py). `codex_clear_bore.patch.json`. CodexAudit.test_clear_bore.
- **R4-07** a 1 mm cube well inside link_23's plate opening (Codex: hit in scorer-2). No hit: the plate proxy has the opening cut (checked on the port: no hit). EXO-579. C579/collide/print_probes.py, last lines. none.
- **R4-08** PiPER with no links and every module axis vertical, 2000 mm apart: the flange height never changes (Codex; scorer-2 credited 2000 of 2000 through same joint angles). At most 3 of 2000 targets coverable. EXO-579. C579/repro/empty_chain.py, constant_height.py. `codex_empty_vertical_chain.patch.json`. CodexAudit.test_coverage_confirms_every_witness.
- **R4-09** PiPER module A1 moved 1000 mm: a same-angle witness must still be confirmed by forward kinematics (target q = (90, 45, -80, 0, 0, 0) deg not covered by the same angles). EXO-579. C579/repro/false_pose.py. `codex_piper_axis_1000mm.patch.json`. none.
- **R4-10** Panda target 10 of seed 5354 declared uncovered by scorer-2: the eighth seed solves it within 0.0083 mm and 0.00393 deg, collision-free. Covered. EXO-579. C579/repro/panda_attempts.py, reachlib.py, attempts.log. CodexAudit.test_panda_target_ten_is_covered.
- **R4-11** Panda: 28 of 120 targets called uncovered have a free shape by the scorer's own collision test (own IK, 80 seeds); Panda at least 0.67 against 0.566 on those 500 samples (Fable). Search deeper (C_IK_SEEDS2, twice on 7 joints). EXO-587. F580/ik_giveup.py, own.py, panda_giveup.log.
- **R4-12** ARX L5 joint 2 behind a blocked band from -139 to -15 deg: free share 0.621, reachable 0.545 (Fable). Count only shapes reachable from home. EXO-587. F580/pockets.py, pockets.log.
- **R4-13** Koch v1.1 placeholder limits: NOT CHECKED (value shown). Own check 0.330 +- 0.019; 0.337 against 0.338 on 600 shared samples, 595 agree (Fable). EXO-587. F580/koch_check1.py, cov_own.py, koch_own_600.log, koch_own_rows.log. FableAudit.test_placeholder_limits_are_not_scoreable.
- **R4-14** YAM joint5 widened to +-2.5 rad: the share of robot shapes inside the device box is 180 / 286.5 deg (+-0.03). EXO-535. recipe: `urdf_with_limits`. PlantedFaults.test_configuration_coverage_is_exact.
- **R4-15** YAM narrowed to a few degrees per joint: no collision; joint5 opened to -30 deg: link_45 x link_56 found between -30 and -10, none at home; module A2 pushed 30 mm toward A1: collisions at home. EXO-535. PlantedFaults.test_collision_inside_a_joint_range, test_body_placed_in_collision (criteria v0's sweep, information now; the same contacts lower C_pose_cf).

## Validation numbers (what an independent check measured)

- **R4-16** Collision proxies against exact point-in-solid tests: 519 of 520 random shapes agree (Koch, Panda, UR5e) (Fable EXO-587, EXO-588). F580/koch_check1.py, ur5e_check1.log, panda_check1.log.
- **R4-17** YAM against the solids (EXO-519): all 11 clashing pairs at the three poses; joint5 blocked from -11.25 deg (own -11 to -12, EXO-521 -12.9); joint4 from -17.0 at zero, -20.25 at the reference pose (Fable EXO-588). F580/yam_solids.py.
- **R4-18** robot-feasible targets: YAM 0.590 over the URDF box, 0.627 without the 8.5 percent of poses where YAM hits itself (Fable EXO-587). F580/yam_feasible.py.
- **R4-19** sampling spread: Koch 0.348 / 0.349 / 0.3575 at 500 / 2000 / 8000 targets, another seed 0.312 / 0.362 (Fable); PiPER 99.800 / 99.300 / 99.225 percent at seed 5352, 99.000 / 99.200 / 99.2875 at 6327 (Codex). F580/spread.py; C579/repro/sensitivity.py, sensitivity.log.
- **R4-20** gen-v2 positive controls: Panda at 1100 s C_pose 1.000 on 1000 targets; YAM at 900 s 0.959 +- 0.009 (Fable EXO-597, EXO-598, EXO-604); the stored gen-v2 YAM v1 card 1.000 on 500 targets. F597/out/judge_franka_panda_1100.json, judge_yam_900.json (copied).

## Findings the rule must hold to

- **R4-21** Matching joint angles skipped the forward kinematics comparison (Codex EXO-579 #3). Every witness, the same shape included, is confirmed by device FK.
- **R4-22** Collision-free was tested shape by shape, not as reachable from home; home need not be free (Z1: 10 clashes at URDF zero, rule 4 0.926) (Fable EXO-580 #2, EXO-591). Home in collision scores 0; joints narrowed from home; paths checked.
- **R4-23** The target population (Codex EXO-579 #6; Fable EXO-591): uniform in joint space, one turn per joint, robot self-colliding shapes redrawn where a model exists (Sawyer: 214 of 2000). Stated on the result.
- **R4-24** Full-turn joints: poses must match modulo whole turns, and other IK branches searched; the planner's own coverage is blind there (at most 0.019 on UR5e). UR5e with a full solve: 0.58 +- 0.06 on 300, 0.47 on 600, FAIL; Codex: 10 of 600 natively against 311 of 600 by independent FK (Fable EXO-597 caveat 2, EXO-600; Codex EXO-596 #5). F597/out/judge_ur5e_full2.json, judge_ur5e_full2b.json; C596/coverage_ind.py. The planner's estimate is never read (dump `planner_coverage` is a claim).
- **R4-25** Tool box (Codex EXO-596 #3; Fable EXO-597 caveat 4): information, `C_pose_cf_tool_box` with a 60 x 80 x 100 mm box. Codex 60 x 80 x 100: YAM 17 of 512, UR5e 28 of 512, Panda 6 of 512 (10 of 67 at the wrist), SO-101 39 of 512 poses touch; Fable: YAM 0.959 to 0.773 with 80 x 80 x 120, 0.855 with 50 x 50 x 100. C596/end_review.py; F597/out/judge_yam_900_tool.json, judge_yam_900_tool50.json, judge_franka_panda_1100_tool*.json.
- **R4-26** On the published YAM a stator vertex lies 1.56 mm inside the tool at (157.594469, 106.042178, 27.664997, -88.713635, -8.260206, 118.764393) deg (Codex EXO-596 #3). Tool box information; its input is a planner-format plan (C596/results/yam-claim.json, not copied).
- **R4-27** 300 s plans: pads 1 and 2 overlap at rest, a home clash: 0, FAIL (Fable EXO-599). F597/out/judge_ur5e_300.json, judge_franka_panda_300.json.
- **R4-28** Panda, one full combination: link_A67's ribbon 7.0 mm inside A5's pad at rest: FAIL although C_pose is 0.995 without collisions (Fable EXO-604). F597/out/judge_panda_full0.json, full_one.py.
- **R4-29** SO-101 with A5 slid -75 mm: rules 1, 2, 3, 5 pass, rule 4 0.47 +- 0.08 (contact at rest) (Fable EXO-606). F597/out/judge_so101_A5_-75.json, try_slide.py.
- **R4-30** a four-joint fold (155, 10, -35, -45) where Y12's and Y56's plates meet while every joint subset is clear; a Y6 screw hit at (42, 28, -93, -18, -91) (Codex EXO-596). Whole-arm poses must be tested, not joint pairs only. C596/replay_gate.py.
- **R4-31** The stop-only bound (Fable EXO-603): information beside the verdict (UR5e 0.937, UR10e 0.933, xArm6 0.940, ARX L5 0.947, UR3e 0.960, WX250s 0.963, VX300s 0.967, FR3 and Rizon4 0.997, Koch 0.807, the rest 1.000; Fable's own branch search may miss a branch). F597/stoponly.py, out/stoponly.log. scorer-3 `stops_only_bound`.
- **R4-32** When coverage is not evaluated, scorer-2's reason said "under 95 percent" (Codex EXO-581). Use `R4 not evaluated`.
- **R4-33** All six gen-v0 rule 4 passes came from runs that failed rule 1 (Codex EXO-579). Provenance is rule 1's information; rule 4 stays independent of it.
- **R4-34** (Codex EXO-877 item 4, st_jam_both.py) the round 4 iiwa's A2 link stop widened to 350 deg at r 22.04: it engages 0.99 mm (rules 2 and 3 fail it) and its solid overlaps the joint stop at every angle (59.6 mm3 at the least); the stop pair is exempt from collisions, so rule 4 counted a free joint and PASSED 24 of 24. Must: FAIL `R4 a joint cannot move`, value 0 (common.stops `solids_overlap_all_round`, measured apart from the engagement); solids overlapping by 0.45 mm with a free arc turn only within it; 0.05 mm (under the collision tolerance) is no overlap. Findings.test_R4_34_stop_solids_overlapping_at_every_angle_jam.
- **R4-35** (Codex EXO-877 item 7, partial.py) SO-101 meshes on two adjacent chain links (zero eligible pairs) counted as a partial robot model, so 90 covered and 10 colliding targets decided FAIL where no model gives NOT CHECKED. Must: a model with no pair to test is no model (common.robot_collision), NOT CHECKED `R4 not checked: no robot model to tell the poses the robot cannot take`. Findings.test_R4_35_a_model_with_no_pair_to_test_is_no_model.
- **R4-36** (Codex EXO-877 item 8, home_robot.py) gen-v3 Panda's home moved 38.86 deg off a contact at the URDF zero to a shape the robot's own collision model rejects, and passed 24 of 24 from there. Must: a moved home is a pose the robot itself can take (inside its URDF limits, free of its own collisions where a model exists: `reach.robot_can_take`); with the first free shape refused, the next one is taken; with every one refused, no home (said in the reason). Findings.test_R4_36_a_moved_home_is_a_pose_the_robot_can_take.
- **R4-37** (EXO-916, EXO-965) generator v5 prints material its records draw: a buttress under a stator block's overhang, a pad ear over a link block's, a cup (the end link's second body), a register boss on the face. Must: the collision model draws each on its body, over the whole range (a part of another body over a buttress collides). GenV5PrintedMaterial.test_R4_37_supports_cups_and_bosses_are_drawn_and_collide.

## Open (owner)

- Task region as a co-headline (Fable EXO-592); C_task is information, tagged on the drawn targets.
- YAM's meshes are vendored in checker/common/robot_models/yam (EXO-638); rule 4 filters its
  targets with them (load_arm uses them by default; parity reads the stored
  card's directory).
- A joint with no travel: FAIL with value 0, `R4 a joint cannot move` (decided in the fix round).
- Decision 7's reading: accepted, with proven losses from the certified reach (README).
