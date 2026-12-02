# Rule 3 checklist: every audit finding this rule must cover

One line per finding or planted fault: what it is, what rule 3 must do, its source issue, the
reproduction (temporary folders; copies in `tests/fixtures/audit_scripts/`), the input fixture
in `tests/fixtures/` (`*.patch.json`, rebuilt exactly by `checker.common.testing.patched_dump`),
and the scorer-3 test that encodes it today (tools/test_score_arm.py). Write one test per line.

Covered (EXO-638): every line has a test in `tests/test_check.py` named after its id
(`test_R3_NN_...`; R3-19 has two). Where the test asserts more or other than the line says, the
line ends with a "Test:" note. Lines R3-29 to R3-46 are the checks of 7051a5b (Codex EXO-642,
Fable EXO-643 and EXO-684 to EXO-692); their reproductions are copied in
`tests/fixtures/audit_scripts/codex_exo642/` and `fable_exo643/`: C642 and F643 below.

Folders: C579 = /tmp/codex_exo/scratch_scorer, F580 = /tmp/exo580/work,
C596 = /tmp/codex_exo/scratch_review3, F597 = /tmp/exo597_review/scratch.

## 3a, the verdict: planted faults

- **R3-01** link_45's stop turned 5 deg (Fable C1). FAIL: overtravel past a limit. EXO-590. F580/fp_run2.py. `fable_C1.patch.json`. PlantedFaults.test_stop_at_the_wrong_angle (3 deg).
- **R3-02** the stop 5 deg narrower each side (Fable C2). FAIL: 5 deg overtravel. EXO-590. `fable_C2.patch.json`. none alone.
- **R3-03** the stop 0.009 deg past each limit (Fable C2b). FAIL: above OVERTRAVEL_TOL_DEG (criteria v0 passed it at 0.01). EXO-590. `fable_C2b.patch.json`. none.
- **R3-04** the stop block ends at r 20.5 (Fable C3; Codex EXO-516). FAIL `R3a stop does not engage`. EXO-590. `fable_C3.patch.json`. FableAudit.test_stop_that_does_not_engage_fails_3a_and_encoder.
- **R3-05** the stop block 0.3 mm tall (Fable C4). FAIL `R3a stop does not engage`. EXO-590. `fable_C4.patch.json`. same test.
- **R3-06** the dump claims a joint stop r_in 26.5 (Fable C5). 3a is judged with the checker's own joint stop (rule 1 fails the claim). EXO-590. `fable_C5.patch.json`. none.
- **R3-07** the dump claims a 25 deg joint stop and the link stop is 10 deg narrower (Fable C6). FAIL: 10 deg overtravel with the true 15 deg joint stop. EXO-590. `fable_C6.patch.json`. FableAudit.test_module_dimensions_that_lie_fail_rule1.
- **R3-08** UR5e with no stop on any joint (Fable G4b). FAIL on all six (finite limits, +-360 included). EXO-590. F580/fp_run7.py. `fable_G4b.patch.json`. FableAudit.test_ur5e_without_any_stop_fails_3a.
- **R3-09** UR5e as planned by gen-v0 (Fable G4a; Codex). wrist_3 FAILS (+-360 deg, no stop); shoulder_pan PASSES. EXO-579, EXO-590. CodexAudit.test_finite_limits_are_finite.
- **R3-10** UR5e's elbow stop turned 20 deg: contact at -185 against -180 (Codex). FAIL, overtravel 5.0 deg. EXO-579. C579/geom/probes.py. `codex_ur5e_elbow_five_over.patch.json`. CodexAudit.test_finite_limits_are_finite.
- **R3-11** Gen3 links[1] stop turned 5 deg (Codex five_degrees). FAIL joint_2. EXO-581. `codex_gen3_stop_five_degrees.patch.json`. none.
- **R3-12** Gen3 links[1] stop turned 0.005 deg (Codex small_over). FAIL joint_2. EXO-581. `codex_gen3_stop_small_over.patch.json`. none.
- **R3-13** Gen3 links[1] stop r_out 20.5 (Codex no_contact). FAIL joint_2. EXO-581. `codex_gen3_stop_no_contact.patch.json`. CodexAudit.test_finite_limits_are_finite.
- **R3-14** Gen3 as planned (Codex control). PASS: its continuous joints have no limit to pass. EXO-581. `codex_gen3_control.patch.json`. CodexAudit.test_finite_limits_are_finite.
- **R3-15** counterfeit PiPER: the A6 stop r 12 to 15, 6.05 mm short of the joint stop (Codex). FAIL. EXO-579. C579/false_verdict.py. `codex_counterfeit_piper.patch.json`. CodexAudit.test_counterfeit_piper_fails. Test: as edited, the extra link is labelled A6 but its frame_a is link_56's, so measured placement puts it on A5's rotor (behind link_56, whose stop holds A5) and the arm fails on A6 (nothing on its rotor); moved onto A6's rotor, its stop gives `R3a stop does not engage`, radial -6.05 mm.
- **R3-16** link_34 refused: its joint (A3) has no stop carrier. FAIL. EXO-581. recipe: status 'refused'. PlantedFaults.test_refusal_and_crash_fail_rule1.
- **R3-17** limits from the URDF, never the planner: YAM joint4 narrowed to +-90 in the URDF, plan unchanged: FAIL, overtravel 7.0 deg; joint1 widened to (-3.0, 3.2) rad: the capped stops lie inside, PASS; the last joint (no stop) FAILS. EXO-535. recipe: `checker.common.testing.urdf_with_limits`. PlantedFaults.test_limits_come_from_the_urdf, test_rule3a_overtravel_v1.

- **R3-18** an index notch instead of a stop on the last joint (gen-v3): rule 2b passes on it, 3a still FAILS the limited joint. EndLink.test_index_notch_is_a_zero_reference.
- **R3-19** gen-v3 places a capped joint's 330 deg window where coverage is highest (EXO-608 item 6), not on the URDF midpoint: the contacts are measured from the planner's window midpoint when it lies inside the limits (df7949b), so the right branch is found. Planted windows: `checker/common/tests/golden.py` planted_windows (UR5e and xArm6 A4: [-525, -195] from -359.5); a window reaching past a limit is ignored. SUPERSEDED (owner, 2026-12-01; EXO-653): the travel is the closed form on the turn that fits, the window is information. Test: UR5e shoulder lift with its stop turned 180 deg (dead wedge on the mid-range) PASSES with no window and with any window (matching, on the other turn, past a limit, malformed); two turns fit and both are listed; the planted A4 window [-360, -359] changes nothing; Panda gen-v2 joint7 turned 1.003 deg off the midpoint passes, 1.004 deg fails by 0.00094 deg, with or without a window.

## Findings the rule must hold to

- **R3-20** Scorer-1 treated 360 deg or more as unlimited: an unstopped UR5e wrist passed although its URDF limit is +-360; only 3 of 20 gen-v0 arms hold (UR3e, Gen3, Jaco2) (Codex EXO-579 #2; Fable EXO-580 #1, EXO-591). C579/baseline_evidence.py.
- **R3-21** Scorer-1 passed a stop that does not engage (Fable EXO-580 #1). Engagement is `row['engaged']` (common). Test: at the 1.0 mm boundary radially (r_out 22.05 holds, 22.04 fails) and axially (z -1.4 holds, -1.39 fails).
- **R3-22** gen-v2 positive control (Codex EXO-601): the end link's stop engages 4.950 mm radially, 3.200 axially; YAM contacts +-120.00028; SO-101 -157.21102 / +162.78934 inside its limits; UR5e +-165 inside +-360; Panda +-165 inside +-166.003 (the 330 deg cap). C596/end_review.py, ur5e-end-caps.log, complete-ends.log. `checker/common/tests/fixtures/dumps_gen_v2/`. Test: the three stored gen-v2 plans; UR5e (no stored gen-v2 plan) with an end link stop planted on gen-v0: +-165 inside +-360.

## 3b, information

- **R3-23** Sawyer: 214 of 2000 targets self-collide under its URDF primitives (Codex EXO-579 #6). C579/repro/witness.py, witness.log. Test: the same 2000 draws (seed 5354, rule 4's box) give 588 with the shared model since EXO-653 fix 6 (the pedestal and controller box fixed under the base are part of it); 3b on 40 draws pinned: 39 device free, 29 robot free, the first witness.
- **R3-24** YAM: the device clears 23 poses where the robot hits itself (base x link4 at (-77.155, 136.863, 4.917, 13.400, -14.639, -6.728) deg) (Codex EXO-596). C596/robot_tri.py, robot_witness.py, robot_witness.log (planner-format input, not copied). Test: that pose on gen-v2 YAM with the vendored meshes: the robot hits itself, the device is free and inside its stops. The other 22 came from that input and cannot be rebuilt.
- **R3-25** YAM with its meshes: 8.5 percent of sampled poses self-collide (Fable EXO-587). F580/yam_feasible.py. Test: 3b on gen-v2 YAM with the vendored meshes, 80 draws pinned (78 device free, 77 robot free, the one witness), the model PARTIAL (no gripper: optimistic), the arm still PASSES; at the full count parity gives the stored shares. Fable's 8.5 percent counts robot shapes over the URDF box, not device-free poses.
- **R3-26** 3b needs robot meshes; YAM's stored cards used /tmp/exo535_yam_meshes_dl (six STL files, 3.8 MB, a TEMPORARY folder). OPEN: vendor the meshes or record how to fetch them (the corpus entry names the i2rt commit), or 3b and rule 4's targets for YAM cannot be reproduced. Done (EXO-638): vendored in `checker/common/robot_models/yam/` (I2RT, MIT, commit efd1e43, byte for byte the six files of the temporary folder; SOURCE.md lists every sha256).

## Information (criteria v0's full range)

- **R3-27** per joint: the URDF span (the class against the 330 deg cap removed in EXO-880, the cap being gone), contacts, degrees lost, the dead wedge (EXO-556), would pass at 340 or 350 deg; the stop block cut by the pad chord. Reported, never the verdict. Test: class, range lost, dead wedge and a planted pad chord cut; "would pass at 340 or 350 deg" is not ported (criteria v0's full range: under v1 a capped joint passes 3a whatever the cap; its range lost is reported).

## Open (owner)

- **R3-28** Joints of 360 deg or more with finite limits need a multi-turn stop or a recorder
  counting turns (Fable EXO-592, criteria proposal): no version plans one, so they fail 3a.
  Test: they fail without a stop (UR5e wrist 3, Sawyer right_j6) and pass with a single-turn
  stop inside their limits (UR5e shoulder lift, +-165 inside +-360); a multi-turn stop is a
  coverage question, not a rule 3 one.

## C642: Codex's check of 7051a5b (EXO-642), must fix

Reproductions: `codex_exo642/probe_mechanical.py`, `reporting_repros.py`, `review_edges.py`; full
text `rule3_out.md`; mutation run `mreview/` (4 of 9 caught at 7051a5b).

- **R3-29** the dumped axis sign decided the verdict: gen-v2 YAM `modules[0].axis_sign = -1` failed unchanged geometry by 30 deg; with the block mirrored to suit it, a contact at -180 against -150 passed (and Fable W3a: A2 turned 210 deg past a limit passed). Must: the measured sign. PASS unchanged; FAIL mirrored.
- **R3-30** a label hid a missing stop: Gen3 `modules[1].joint = 'joint_1'` with joint_2's stop removed passed 7 of 7; A4 relabelled A2 borrowed link_23 (and Fable W3b: A5 relabelled joint6 was judged on joint6's limits). Must: joint and carrier by module index. FAIL `R3a no stop`; W3b still overtravel.
- **R3-31** a stop with no volume passed (UR3e `half_deg = 0`; Fable: `half_deg = -7.4`). Must: FAIL `R3a stop is not a solid`.
- **R3-32** a stop floating 1 mm below its pad passed (gen-v2 YAM end link `z = [-3.6, -1]`). Must: FAIL `R3a stop not attached to its link`.
- **R3-33** two blocked references read as no travel: Panda gen-v2 A4 travel -160 / -140 inside -176 / -4 failed "travel undefined" (and Fable W5: UR5e shoulder lift placements 166 to 194, a +-200 deg joint). Must: PASS on the turn that fits.
- **R3-34** (Fable W6) a planner window failed unchanged geometry (UR5e A4 windows [195, 360], [100, 300], [-360, -359]); malformed windows raised. Must: the window never decides, never raises.
- **R3-35** a revolute joint missing one bound read as continuous and passed (YAM joint6). Must: the URDF default 0 for the missing bound; without `<limit>`, NOT CHECKED.
- **R3-36** a prismatic joint was judged in degrees (Gen3 joint_2). Must: NOT CHECKED; a FAIL elsewhere still FAILS.
- **R3-37** a robot mesh that cannot be read made check() raise. Must: 3b unavailable, 3a unchanged (PASS).
- **R3-38** a wrong URDF hash gave FAIL no plan, a missing one was judged. Must: NOT CHECKED. Also no plan at all: NOT CHECKED since 2026-12-01, as rule 4 (rule 1 fails it; Interface.test_no_plan_is_not_checked).

## F643: Fable's check of 7051a5b (EXO-643, EXO-684 to EXO-692)

Reproductions: `fable_exo643/scripts/` (break1 to break4, closed_form, proposed_tests), the
mutation run `fable_exo643/work/` (50 of 72 caught at 7051a5b), the issue texts in `issues/`.

- **R3-39** (W2) placeholder limits judged as the robot's (Koch v1.1, ARX L5 with an end link planted passed). Must: NOT CHECKED from the corpus boolean `limits_placeholder`. Narrowed 2026-12-01 (coordinator's default): only a held joint's comparison with the limits is NOT CHECKED; no stop, a stop not solid, not attached, not engaged or filling the circle still FAILS (gen-v0 ARX L5: FAIL on its last joint; with an end link planted: NOT CHECKED; Koch with a planted stop that misses: FAIL). The two arms are frozen in `tests/fixtures/placeholder_limits/` (corpus entries, URDFs, gen-v0 plans) since the corpus replaces their limits (ARX L5 in 557a573, EXO-848); R3-20 reads them there too.
- **R3-40** (W4) a module dropped from the plan passed 5 of 5. Must: FAIL `R3a no module`, joints_total 6; a module beyond the robot's joints FAILS.
- **R3-41** (Codex, should fix) 3b had no explicit population: blocks filling the circle gave a share of 3/4; a stop that does not engage narrowed the box; a travel off the limits gave a reversed box. Must: free, bounded, empty and unresolved told apart; empty is undefined.
- **R3-42** (EXO-692 1) the tolerance was bounded from above only. Must: 5e-7 deg past a limit holds, 2e-6 fails, both directions.
- **R3-43** (EXO-692 3) a middle joint with nothing on its rotor. Must: plain `R3a no stop` ("no link sits on its rotor"), the last joint `(last joint)`.
- **R3-44** (EXO-692 6) a continuous joint carrying a stop. Must: PASS, overtravel 0, range lost 30.
- **R3-45** (EXO-688) a refused end link was named "nothing on its rotor". Must: the refused end link is the carrier (gen-v3 Panda); gen-v3 YAM passes 6 of 6 with every window matching.
- **R3-46** (owner, 2026-12-01) each joint's turn and margin to its limits reported.
- **R3-47** (EXO-736, owner 2026-12-01: the 330 deg cap removed) gen-v2 Panda A1 (332 deg) with its own equal blocks of 13.997 deg: held exactly at its limits, PASS (read as the documented 15 deg block the same link block stops it 0.5 deg early); its joint stop declared 30 deg and drawn 20: FAIL `R3a stop is not a solid`.
- **R3-48** (EXO-736) gen-v2 YAM, joint1's limits edited to +-175 with two 5 deg blocks and A5 (180 deg) with two 90 deg blocks: PASS, travel -175 to 175 and -90 to 90; a 4 deg stator block beside the 5 deg link block: FAIL `R3a overtravel past a URDF limit`.
- **R3-49** (EXO-736) blocks of 200 and 170 deg: FAIL `R3a stops fill the circle`, named with the module's own arc.
- **R3-50** (EXO-736) a real round 4 plan (iiwa 14 by the planner at 1da0e77, blocks of 15 and 60 deg, `checker/common/tests/fixtures/dumps_round4`): PASS; read as the fixed 15 deg block (its records removed), A2, A4 and A6 travel 285 deg against 240: FAIL `R3a overtravel past a URDF limit`.
- **R3-51** (Codex EXO-877 items 3 and 6) the round 4 iiwa's A2 joint stop inside the bearing seat (r 19.5 to 21.04, its link stop r 20 to 21.04): it stands on no stator material (common.module, the ring from r 21.05 to 27), so nothing stops the joint: FAIL `R3a stop is not a solid` (was PASS); its centre written 360 deg round: the same block, PASS (was `R3a stop is not a solid`). PerJointStops.test_R3_51_a_joint_stop_in_the_bearing_seat_holds_nothing.
- **R3-52** (Codex EXO-877 item 7, lib_scale.py) a two-number mesh scale (`scale="1 1"` on YAM's base) raised IndexError in the robot model: rule 3 was ERROR. Must: the robot model UNAVAILABLE, named (common.robot_collision: a scale of three finite non-zero numbers), 3a PASS; an error inside 3b is reported in it, never raised past 3a. PerJointStops.test_R3_52_a_malformed_mesh_scale_leaves_3a_alone.
- **R3-53** (EXO-845 W2, make_missing_record_dump.py) the round 4 iiwa with A1's stator block 3 deg wide FAILS on its overtravel (-171 / +171 against -170 / +170); with that one record deleted, six modules keeping theirs, A1 was read as the documented 15 deg block and the arm was REPRODUCED. Must: once one module carries a `joint_stop`, every module must (common.module.module_joint_stops): FAIL `R3a stop is not a solid` (and `R1 plan record invalid`). PerJointStops.test_R3_53_one_module_without_its_record_is_no_stop.
- **R3-54** (EXO-916 2, EXO-965) generator v5's lanes as planned (iiwa 14: blocks to r 38, buttresses, pad ears) hold. GenV5Supports.test_R3_54_lanes_as_planned_hold.
- **R3-55** (EXO-965) a support that carries nothing makes no stop: no buttress, a buttress short of its block, no pad ear, an ear off the pad's z: `R3a stop is not a solid`, the support named. GenV5Supports.test_R3_55_a_support_that_carries_nothing_is_no_stop.
- **R3-56** (EXO-965) the ear adds to a root and never replaces it: a block moved off its pad onto its ear is `R3a stop not attached to its link`. GenV5Supports.test_R3_56_a_root_must_stand_on_its_part.

Fable's other proposed tests (EXO-692) are folded into lines above: every failing joint in
`reasons` and both limits on a no stop reason (R3-08), the numbers (R3-09), NOT_COVERED on a
PASS (R3-14), 3b pinned (R3-23, R3-25), the sampling box (R3-41), range lost (R3-27), the
default count (Interface), W1 to W6 (R3-29 to R3-35).

