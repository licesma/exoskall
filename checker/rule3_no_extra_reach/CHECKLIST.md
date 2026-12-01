# Rule 3 checklist: every audit finding this rule must cover

One line per finding or planted fault: what it is, what rule 3 must do, its source issue, the
reproduction (temporary folders; copies in `tests/fixtures/audit_scripts/`), the input fixture
in `tests/fixtures/` (`*.patch.json`, rebuilt exactly by `checker.common.testing.patched_dump`),
and the scorer-3 test that encodes it today (tools/test_score_arm.py). Write one test per line.

Covered (EXO-638): every line has a test in `tests/test_check.py` named after its id
(`test_R3_NN_...`; R3-19 has two). Where the test asserts more or other than the line says, the
line ends with a "Test:" note.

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
- **R3-19** gen-v3 places a capped joint's 330 deg window where coverage is highest (EXO-608 item 6), not on the URDF midpoint: the contacts are measured from the planner's window midpoint when it lies inside the limits (df7949b), so the right branch is found. Planted windows: `checker/common/tests/golden.py` planted_windows (UR5e and xArm6 A4: [-525, -195] from -359.5); a window reaching past a limit is ignored. Test: UR5e shoulder lift with its stop turned 180 deg (dead wedge on the mid-range): passes from a window [15, 345] or [-345, -15]; `R3a stop travel undefined` with no window or one past a limit; the planted A4 window [-360, -359] fails with contacts [-525, -195] on its turn; Panda gen-v2 joint7 window 1 deg off the midpoint passes, 2 deg off fails (the window past the limit is ignored).

## Findings the rule must hold to

- **R3-20** Scorer-1 treated 360 deg or more as unlimited: an unstopped UR5e wrist passed although its URDF limit is +-360; only 3 of 20 gen-v0 arms hold (UR3e, Gen3, Jaco2) (Codex EXO-579 #2; Fable EXO-580 #1, EXO-591). C579/baseline_evidence.py.
- **R3-21** Scorer-1 passed a stop that does not engage (Fable EXO-580 #1). Engagement is `row['engaged']` (common).
- **R3-22** gen-v2 positive control (Codex EXO-601): the end link's stop engages 4.950 mm radially, 3.200 axially; YAM contacts +-120.00028; SO-101 -157.21102 / +162.78934 inside its limits; UR5e +-165 inside +-360; Panda +-165 inside +-166.003 (the 330 deg cap). C596/end_review.py, ur5e-end-caps.log, complete-ends.log. `checker/common/tests/fixtures/dumps_gen_v2/`.

## 3b, information

- **R3-23** Sawyer: 214 of 2000 targets self-collide under its URDF primitives (Codex EXO-579 #6). C579/repro/witness.py, witness.log.
- **R3-24** YAM: the device clears 23 poses where the robot hits itself (base x link4 at (-77.155, 136.863, 4.917, 13.400, -14.639, -6.728) deg) (Codex EXO-596). C596/robot_tri.py, robot_witness.py, robot_witness.log (planner-format input, not copied). Test: that pose on gen-v2 YAM with the vendored meshes: the robot hits itself, the device is free and inside its stops.
- **R3-25** YAM with its meshes: 8.5 percent of sampled poses self-collide (Fable EXO-587). F580/yam_feasible.py. Test: 3b on gen-v2 YAM with the vendored meshes, 80 draws: computed, share under 1, the arm still PASSES; at the full count parity gives 0.95507 of device-free poses (gen-v0 0.95660), the stored values. Fable's 8.5 percent counts robot shapes over the URDF box, not device-free poses.
- **R3-26** 3b needs robot meshes; YAM's stored cards used /tmp/exo535_yam_meshes_dl (six STL files, 3.8 MB, a TEMPORARY folder). OPEN: vendor the meshes or record how to fetch them (the corpus entry names the i2rt commit), or 3b and rule 4's targets for YAM cannot be reproduced. Done (EXO-638): vendored in `checker/common/robot_models/yam/` (I2RT, MIT, commit efd1e43, byte for byte the six files of the temporary folder; SOURCE.md lists every sha256).

## Information (criteria v0's full range)

- **R3-27** per joint: class, contacts, degrees lost, the dead wedge (EXO-556), would pass at 340 or 350 deg; the stop block cut by the pad chord. Reported, never the verdict. Test: class, range lost, dead wedge and a planted pad chord cut; "would pass at 340 or 350 deg" is not ported (criteria v0's full range: under v1 a capped joint passes 3a whatever the cap; its range lost is reported).

## Open (owner)

- **R3-28** Joints of 360 deg or more with finite limits need a multi-turn stop or a recorder
  counting turns (Fable EXO-592, criteria proposal): no version plans one, so they fail 3a.
  Test: they fail without a stop (UR5e wrist 3, Sawyer right_j6) and pass with a single-turn
  stop inside their limits (UR5e shoulder lift, +-165 inside +-360); a multi-turn stop is a
  coverage question, not a rule 3 one.
