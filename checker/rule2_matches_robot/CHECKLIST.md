# Rule 2 checklist: every audit finding this rule must cover

One line per finding or planted fault: what it is, what rule 2 must do, its source issue, the
reproduction (temporary folders; copies in `tests/fixtures/audit_scripts/`), the input fixture
in `tests/fixtures/` (`*.patch.json`, rebuilt exactly by `checker.common.testing.patched_dump`),
and the scorer-3 test that encodes it today (tools/test_score_arm.py). Write one test per line.
The tests are `test_R2_NN_...` in tests/test_axes.py (2a), tests/test_encoder_zero.py (2b) and
tests/test_gripper_mount.py (2c), each asserting the reason code of check.py's REASONS.

Folders: C579 = /tmp/codex_exo/scratch_scorer, F580 = /tmp/exo580/work,
C596 = /tmp/codex_exo/scratch_review3, F597 = /tmp/exo597_review/scratch.

## 2a, axes

- **R2-01** module A3 moved 1 mm square to its axis (Fable A1; Codex shift). FAIL 2a. EXO-590, EXO-581. F580/fp_run1.py, C579/geom/probes.py. `fable_A1.patch.json`, `codex_axis_shift_1mm.patch.json`. PlantedFaults.test_axis_moved_off_its_line (0.5 mm).
- **R2-02** the same by 0.0009 mm (Fable A1b, control). PASS (under AXIS_POS_TOL_MM). EXO-590. F580/fp_run1.py. `fable_A1b.patch.json`. none.
- **R2-03** module A5 tilted 0.5 deg (Fable A2); A3 tilted 0.5 deg (Codex). FAIL 2a. EXO-590, EXO-581. `fable_A2.patch.json`, `codex_axis_tilt_half_degree.patch.json`. PlantedFaults.test_axis_tilted (0.002 rad).
- **R2-04** module A3 and its plate moved 1 mm together (Fable A3). FAIL 2a. EXO-590. F580/fp_run1.py. `fable_A3.patch.json`. none.
- **R2-05** module A4's dumped axis sign flipped (Fable A4). FAIL 2a (sign against the frame). EXO-590. F580/fp_run1.py. `fable_A4.patch.json`. none.
- **R2-06** module A2 slid 30 mm along its own axis (Fable A5). 2a PASSES (a slide along the axis is legal; rule 1 fails it). EXO-590. `fable_A5.patch.json`. none.
- **R2-07** PiPER module A1 moved 1000 mm along world x (Codex). FAIL 2a. EXO-579. C579/repro/false_pose.py. `codex_piper_axis_1000mm.patch.json`. none.

## 2b, encoder zero

- **R2-08** link_45's stop block ends at r 20.5, the joint stop starts at r 21.05 (Fable C3; Codex EXO-516). FAIL 2b for A4. EXO-590. F580/fp_run2.py. `fable_C3.patch.json`. FableAudit.test_stop_that_does_not_engage_fails_3a_and_encoder.
- **R2-09** link_45's stop block 0.3 mm tall, it rides over the joint stop (Fable C4). FAIL 2b for A4. EXO-590. F580/fp_run2.py. `fable_C4.patch.json`. same test.
- **R2-10** Gen3 links[1] stop r_out 20.5 (Codex no_contact). FAIL 2b for joint_2. EXO-581. C579/geom/probes.py. `codex_gen3_stop_no_contact.patch.json`. CodexAudit.test_finite_limits_are_finite.
- **R2-11** link_12's stop block removed. FAIL 2b. EXO-535. recipe: `stop_block = None`. PlantedFaults.test_missing_stop.
- **R2-12** "A stop record counts as encoder zero" (Codex EXO-579 #4; Fable EXO-591). 2b needs an engaging stop that meets the joint stop at a known angle, measured.
- **R2-13** Continuous wrists (Gen3, Jaco2, UR3e) get no zero reference (Codex EXO-596 #2; Fable EXO-592 "accept an index feature, else continuous joints never pass"). An index notch on the planned end link (gen-v3 `end_link.index`, exported since df7949b) is a zero reference with no stop: 2b PASSES for that joint (rule 3a still fails a limited one). recipe: the synthetic Panda end link with `stop_block = None` and `index = {angle_deg: 0, kind: 'a notch on the pad rim'}`. EndLink.test_index_notch_is_a_zero_reference. DECIDED (owner's "the planned part"): a notch on an inter-joint link counts too; tested.
- **R2-14** The sign: 2b uses the sign MEASURED from the module frame; checker.common.stops rows (rule 3, rule 4) use the dumped `axis_sign`. They agree whenever 2a passes (R2-05 is the case where they do not). DONE as: 2b reads the shared rows (one stop definition for rules 2 and 3); 2a fails a declared sign that is not the measured one, so no PASS rests on it; tested on R2-05's fixture.

## 2c, end mount

- **R2-15** the URDF tip frame written into the dump as `end_mount`, no part (Fable G3). FAIL 2c: a declared frame is not a mount. EXO-590. F580/fp_run7.py. `fable_G3.patch.json`. PlantedFaults.test_end_mount_checked_both_ways.
- **R2-16** a ghost link plus a declared mount frame (Codex). FAIL 2c. EXO-579. C579/geom/probes.py. `codex_ghost_link_and_frame_mount.patch.json`. same test.
- **R2-17** counterfeit PiPER with a declared mount (Codex). FAIL 2c. EXO-579. C579/false_verdict.py. `codex_counterfeit_piper.patch.json`. CodexAudit.test_counterfeit_piper_fails.
- **R2-18** a legacy `end_mount` body: a pad on the last rotor and a 20 x 8 ribbon to the flange frame. PASS; the flange frame 1 mm off: FAIL. EXO-579. recipe in the test. PlantedFaults.test_end_mount_checked_both_ways. CHANGED: `end_mount` is a claim field and no generator version writes a body there, so the record FAILS 2c (`R2c no end link`); both ways are tested on a real end link (R2-20, R2-21).
- **R2-19** the flange is pinned per arm from the corpus: Panda panda_link8 (its tip link7 is 107 mm short), UR5e flange, Rizon4 flange, YAM gripper, SO-101 gripper_link (Codex EXO-579 #4, fix 3). `checker.common.flange.flange_link`. CodexAudit.test_flange_pinned.
- **R2-20** a gen-v2 end link with its face on the Panda flange (synthetic on gen-v0 Panda: hub 14 x 14, four corner pieces, face z 107). PASS 2c; 2b passes on the last joint (engagement 4.95 radial, 3.2 axial). EndLink.test_mount_face_on_the_flange.
- **R2-21** the same face at z 106. FAIL "the robot flange lies 1.000 mm above the mount face". EndLink.test_mount_face_off_the_flange_or_refused.
- **R2-22** the end link refused. FAIL 2c, and 2b on the last joint. same test.
- **R2-23** a legal axis sign turns the last module over (Panda A7 sign -1, slid 123 mm out): the face holds the flange origin but faces the arm (Codex EXO-596 #2: all seven parts accepted, the tool 8 mm inside its own block). FAIL 2c "points back into the arm" and "the tool side of the mount face is not free"; 2a PASSES. EXO-596, EXO-601. C596/reverse_full.py, reversed_panda.py, panda-reversed-full.log. EndLink.test_mount_face_turned_back_into_the_arm.
- **R2-24** a misspelled flange link still yields a planned mount in the planner (Codex EXO-596). The checker's flange comes from the corpus, never from the planner's claim (`end_mount` is recorded only). C596/valid_tip.py.
- **R2-25** positive controls, gen-v2 as planned: YAM's face holds the gripper frame (stand-off 27.747, FK error under 1e-12 mm; its stored v1 card passes rule 2), SO-101 and Panda end links (Codex EXO-601, Fable EXO-597). `checker/common/tests/fixtures/dumps_gen_v2/`. C596/end_review.py, yam-claim-end-final.log, complete-ends.log, *-end.log; F597/judge.py (common fixtures).
- **R2-26** UR5e's ISO 9409 50-4-M6 hole circle does not fit an r 26 blank (Codex EXO-596 #1). gen-v3 plans the holes, a dowel pin and the clocking (b94b593) and its dumps carry them (df7949b); scorer-3's 2c does not compare them with the corpus `flange_pattern` (rule 5 measures their rings). DECIDED (owner, 2026-12-01): where the plan drills holes and a pin for a corpus pattern, 2c checks their count and places (iso9409.py); sizes stay rule 5's.
- **R2-27** "Rule 4 carries the robot's tip even when the device lacks a mount" (Codex EXO-579 #4). The physical mount is this rule's; rule 4 measures reach as if mounted. Keep the two apart.

## Open (owner or builder decision)

- Decided by the owner on 2026-12-01 (EXO-637): R2-13 (a notch on the planned part), R2-26
  (holes and pin at the pattern's places), and a refused end link fails 2c here and rule 1 by
  its own check.
- Still open: whether a blank face fails where the corpus names a pattern (gen-v2 Panda passes
  with the fact stated under "not checked"); the pin's ISO place on each maker's flange frame
  (iso9409.py assumes the ISO 9787 x axis through the pin, checked against UR's tool0 only).
