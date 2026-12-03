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
- **R2-14** The sign: 2b uses the sign MEASURED from the module frame; checker.common.stops rows (rule 3, rule 4) use the dumped `axis_sign`. They agree whenever 2a passes (R2-05 is the case where they do not). DONE (EXO-653): the shared rows now turn the stop by the MEASURED sign and report the declared one; 2a fails a declared sign that is not it; tested on R2-05's fixture.

## 2c, end mount

- **R2-15** the URDF tip frame written into the dump as `end_mount`, no part (Fable G3). FAIL 2c: a declared frame is not a mount. EXO-590. F580/fp_run7.py. `fable_G3.patch.json`. PlantedFaults.test_end_mount_checked_both_ways.
- **R2-16** a ghost link plus a declared mount frame (Codex). FAIL 2c. EXO-579. C579/geom/probes.py. `codex_ghost_link_and_frame_mount.patch.json`. same test.
- **R2-17** counterfeit PiPER with a declared mount (Codex). FAIL 2c. EXO-579. C579/false_verdict.py. `codex_counterfeit_piper.patch.json`. CodexAudit.test_counterfeit_piper_fails.
- **R2-18** a legacy `end_mount` body: a pad on the last rotor and a 20 x 8 ribbon to the flange frame. PASS; the flange frame 1 mm off: FAIL. EXO-579. recipe in the test. PlantedFaults.test_end_mount_checked_both_ways. CHANGED: `end_mount` is a claim field and no generator version writes a body there, so the record FAILS 2c (`R2c no end link`); both ways are tested on a real end link (R2-20, R2-21).
- **R2-19** the flange is pinned per arm from the corpus: Panda panda_link8 (its tip link7 is 107 mm short), UR5e flange, Rizon4 flange, YAM gripper, SO-101 gripper_link (Codex EXO-579 #4, fix 3). `checker.common.flange.flange_link`. CodexAudit.test_flange_pinned.
- **R2-20** a gen-v2 end link with its face on the Panda flange (synthetic on gen-v0 Panda: hub 14 x 14, four corner pieces, face z 107). Position, orientation and tool side pass; 2b passes on the last joint (engagement 4.95 radial, 3.2 axial). CHANGED (owner, 2026-12-01): its face is blank where the corpus names A50, so 2c fails `R2c flange pattern not drilled` alone; the drilled gen-v3 Panda end link passes. EndLink.test_mount_face_on_the_flange.
- **R2-21** the same face at z 106. FAIL "the robot flange lies 1.000 mm above the mount face". EndLink.test_mount_face_off_the_flange_or_refused.
- **R2-22** the end link refused. FAIL 2c, and 2b on the last joint. same test.
- **R2-23** a legal axis sign turns the last module over (Panda A7 sign -1, slid 123 mm out): the face holds the flange origin but faces the arm (Codex EXO-596 #2: all seven parts accepted, the tool 8 mm inside its own block). FAIL 2c "points back into the arm" and "the tool side of the mount face is not free"; 2a PASSES. EXO-596, EXO-601. C596/reverse_full.py, reversed_panda.py, panda-reversed-full.log. EndLink.test_mount_face_turned_back_into_the_arm.
- **R2-24** a misspelled flange link still yields a planned mount in the planner (Codex EXO-596). The checker's flange comes from the corpus, never from the planner's claim (`end_mount` is recorded only). C596/valid_tip.py.
- **R2-25** positive controls, gen-v2 as planned: YAM's face holds the gripper frame (stand-off 27.747, FK error under 1e-12 mm; its stored v1 card passes rule 2), SO-101 and Panda end links (Codex EXO-601, Fable EXO-597). `checker/common/tests/fixtures/dumps_gen_v2/`. C596/end_review.py, yam-claim-end-final.log, complete-ends.log, *-end.log; F597/judge.py (common fixtures). Now also gen-v3 YAM (tests/fixtures/dumps_gen_v3); gen-v2 Panda fails only its blank face (owner).
- **R2-26** UR5e's ISO 9409 50-4-M6 hole circle does not fit an r 26 blank (Codex EXO-596 #1). gen-v3 plans the holes, a dowel pin and the clocking (b94b593) and its dumps carry them (df7949b); scorer-3's 2c does not compare them with the corpus `flange_pattern` (rule 5 measures their rings). DECIDED (owner, 2026-12-01): where the corpus names a pattern the plan must drill it (a blank face fails); the holes' count, places and material are checked; since EXO-965 the places, sizes, pin, register and face are the corpus `tool_interface`'s (tool_interface.py, which replaced iso9409.py). Acceptance fixtures: the drilled gen-v3 UR5e and Panda end links (bored for the 31.5 mm recess, as wide as the 63 mm face).
- **R2-27** "Rule 4 carries the robot's tip even when the device lacks a mount" (Codex EXO-579 #4). The physical mount is this rule's; rule 4 measures reach as if mounted. Keep the two apart.

## The checks of this rule (Codex EXO-648, Fable EXO-649 and children)

Reproductions: tests/fixtures/audit_scripts/codex_exo648 (rule2_repros.py, mutation results),
fable_exo649 (c_*.py, mutate.py). Tests in tests/test_axes.py, test_encoder_zero.py,
test_gripper_mount.py, test_check.py (README "The checks of this rule").

- **R2-28** a mount with a 12 mm air gap to its pad, a mount with no solid pieces, a block of no height. FAIL `R2c mount not attached to its pad`, `R2c no mount block`. Codex 1.
- **R2-29** flange registered on the declared outline: bores in air under a 14 mm square FAIL `R2c flange hole not in material`; a plate round an 8 mm central opening PASSES; pieces off to one side FAIL `R2c flange outside the mount face`. Codex 2, Fable W1.
- **R2-30** the device supplied its own target normal: Panda's flange turned 30 deg FAILS `R2c mount face not along the flange` at 30 deg; OpenMANIPULATOR-X with one of four bores FAILS beside `R2c flange outward sense unknown`. Codex 3, Fable S1.
- **R2-31** a stop 1.4 mm clear of its pad, a stop of zero or negative width. FAIL `R2b stop not attached`, `R2b stop is not a solid`. Codex 4, Fable S4.
- **R2-32** a contact found only with the planner's window (Panda A4 centred 138.00225, half 147.5). PASSES with and without the window. Codex 5.
- **R2-33** an index record that is no notch (`{'made_up': True}`, `'yes'`, a kind 'none'), a notch beside a stop that misses (PASS), a notch on another rotor or a refused part. Codex 6, Fable W3.
- **R2-34** the last module relabelled A1 borrows A1's stop; a link without frame_a relabelled onto A1. FAIL `R2b no zero reference`. Codex 7, Fable S2.
- **R2-35** a sheared frame, a z column 1 / cos long, a reflected frame. FAIL `R2a module frame is not a rotation`. Codex 8, Fable W2.
- **R2-36** axis_sign 1.5; module record stator_r "NaN", pad_t 999. FAIL `R2a axis sign against the frame`, `R2 module is not the documented module`. Codex 8.
- **R2-37** a module naming a joint the URDF lacks; a short `end_mount.t`. No exception: `R2a module names another joint`; the claim stated. Fable W4, Codex should-fix.
- **R2-38** the last module deleted. FAIL 2a and 2b on 6 corpus joints (5 references). Codex 7.
- **R2-39** a block down through its own module. FAIL `R2c mount runs into its module`. Fable S3.
- **R2-40** mutation survivors (Codex 13 of 21, Fable 20 of 71): each tolerance either side of its edge, a posed-only fault (joints out of order), the probe's radius, length and offset, a fifth hole, clocking, the pattern's centre, the flange below the face, an absolute import of another rule.
- **R2-41** no plan geometry (another URDF, no modules, unreadable modules) is NOT CHECKED (`R2 not checked: no plan`; scorer-3 failed it as `R2 no plan`), as in rules 3 and 4; rule 1 fails a missing plan. A plan missing a module still FAILS. Coordinator, 2026-12-01. Verdict.test_no_plan_is_not_checked.
- **R2-42** gen-v0 YAM judged against its URDF with joint4's `<limit>` removed (EXO-733): 2b reads the shared row's `stop_state` (the stop measured whatever the limits), so A4's zero is its stop contact; with link_45's block removed it FAILS `R2b no zero reference`. Was NOT CHECKED (`R2b joint not judged`, removed). test_encoder_zero.Checklist.test_R2_42_a_joint_without_urdf_limits_is_zeroed_by_its_stop.
- **R2-43** the drilled gen-v3 Panda end link drawn in another of the rotor's four positions (frame_a turned 90, 180, 270 deg, its own coordinates turned back): placed on the last rotor (common.model.pad_place), measured in its own frame (Model.record_frame), 2c passes with the same numbers; turned 45 deg it FAILS `R2c end link not on the last rotor`. EndLink.test_R2_43_end_link_drawn_in_another_rotor_position.
- **R2-44** the locating pin from the maker drawings (EXO-822, EXO-842): gen-v3 UR5e and Panda drill it 22.5 deg off their own guessed axis, 41.573 and 9.755 mm from the corpus place: FAIL `R2c pin hole not at its place`; the pin hole moved to its place over the planned channel: FAIL `R2c flange hole not in material`; drilled right (pin at its place, a solid block): PASS. Pattern.test_R2_44_*.
- **R2-45** the iiwa 14 flange has 7 x M6 at 45 deg steps from the pin (EXO-841): gen-v3 iiwa 14 (4 holes, pin 49 mm off) FAILS `R2c flange holes not at the pattern` and the pin; seven holes and the pin at their places PASS; the four diagonal holes alone FAIL. Pattern.test_R2_45_the_iiwa_has_seven_holes_and_its_pin.
- **R2-46** the pin hole at its edges: 0.09 mm off passes, 0.12 fails; 6.0 and 6.2 mm across pass, 5.9 and 6.3 fail `R2c pin hole not the pin's size`; no pin hole FAILS (missing); a pin hole whose edge is past the block FAILS `R2c flange hole not in material`. Pattern.test_R2_46_the_pin_hole_at_its_edges.
- **R2-47** the pin's place is the tool interface's (EXO-965; it was placed from `flange_pin_direction`): without that ISO field the same pin passes; a pin of low confidence is NOT CHECKED; an ISO direction that contradicts the interface is `R2c corpus records disagree`. Pattern.test_R2_47_the_pin_is_the_tool_interfaces.
- **R2-48** the holes are the corpus's, not the designation's (A50 read as 4 holes was wrong for the iiwa); since EXO-965 the tool interface's own holes: a record of three makes the fourth drilled hole one the robot does not have (FAIL), its ISO count 4 then disagreeing (NOT CHECKED); every corpus arm's ISO fields agree with its interface. Pattern.test_R2_48_the_hole_count_comes_from_the_corpus.
- **R2-49** (Codex EXO-877 item 1) the threaded holes' size: the round 4 iiwa 14 with its seven M6 bores drilled right passes; the same bores 0.02 mm across FAIL `R2c flange hole not the thread's size` (before: all five rules passed); 7.91 and 8.29 mm pass, 7.89 and 8.31 fail; an ISO thread that contradicts the interface is NOT CHECKED. Pattern.test_R2_49_the_threaded_holes_take_their_inserts.
- **R2-50** (Codex EXO-877 item 2, fixed in 5c3e1c3) the count from the corpus, on Codex's reproduction: the round 4 iiwa 14 mount with all seven maker holes (st_good.py) PASSES rule 2, its stored four holes FAIL `R2c flange holes not at the pattern`; the designation text is never parsed (an ISO record without a pitch circle disagrees with the interface: NOT CHECKED). Pattern.test_R2_50_codex_seven_hole_iiwa_mount.
- **R2-51** (Codex EXO-877 item 3) a joint stop inside the bearing seat (round 4 iiwa A2 at r 19.5 to 21.04, its link stop r 20 to 21.04, engaging 1.04 mm): it stands on no stator material (common.module: the top face's ring from DOC_SEAT_R 21.05 to r 27, at least 1 mm2), so it is no stop: FAIL `R2b stop is not a solid` (was PASS). StopMeasured.test_R2_51_a_joint_stop_in_the_bearing_seat_is_no_stop.
- **R2-52** (Codex EXO-877 item 6) the same joint stop with its centre written 360 deg round: the same block (angles compared modulo a turn), A2 zeroed by its stop as before (was `R2b stop is not a solid`). StopMeasured.test_R2_52_a_joint_stop_centre_a_turn_round.
- **R2-53** (Codex EXO-877 item 6, st_stops.py) gen-v2 YAM link_12 without its stop and an index of kind "no notch on the pad rim is cut" PASSED 2b (the kind only had to hold the words). Must: the kind begins with INDEX_FEATURE "a notch on the pad rim" (the generator's wording): FAIL `R2b no zero reference`; the generator's full sentence passes. Notch.test_R2_53_words_that_hold_the_name_are_no_notch.
- **R2-54** (EXO-845 W4, probe index_label) Kinova Gen3 gen-v0, link_12 without its stop and an index record of kind and angle alone: 2b took it as A1's zero. Must: the notch drawn as geometry (NOTCH_FIELDS: angle, r_in, r_out, width, z in the part's pad frame) that cuts the pad's rim, else FAIL `R2b no zero reference` ("no drawn notch"); a notch inside the rim, of no width or above the pad fails. No generator draws one yet (none stored). Notch.test_R2_54_a_notch_is_drawn_geometry_not_a_label.

- **R2-55** (EXO-917, EXO-965) the gripper bolts on the robot's tool interface, which on WidowX, ViperX and Z1 is 43, 42.8 and 44 mm from the flange link's origin; 2c judged the face at the flange link. Must: the face holds the corpus `tool_interface` face frame (the flange only where the corpus records none): gen-v5 ViperX and Z1 hold it; the same ViperX judged at ee_arm_link is 42.825 mm off (`R2c flange off the mount face`). ToolInterface.test_R2_55_the_face_is_the_interfaces_not_the_flange_links.
- **R2-56** (owner, EXO-965) a part of the interface the corpus gives at low confidence (ViperX's horn hub register) must not pass silently: `R2c tool interface part not known` (NOT CHECKED); judged at medium it fails (no boss drawn). ToolInterface.test_R2_56_a_part_of_low_confidence_is_not_checked.
- **R2-57** (owner, EXO-965) an interface the corpus cannot give (Jaco2: holes, register, pin and face unknown) is NOT CHECKED part by part, never a pass. ToolInterface.test_R2_57_an_interface_the_corpus_cannot_give_is_not_checked.
- **R2-58** (EXO-948, EXO-965) YAM's six radial screws into its hex hub: generator v5 builds none; a face without them is blank (`R2c flange pattern not drilled`); drilled radial holes (axis 'radial', z) at their places pass, one missing fails `R2c radial hole not drilled`; no thread recorded: their size stated. ToolInterface.test_R2_58_radial_holes_into_a_hub.
- **R2-59** (EXO-951, EXO-965) Gen3's four M5 on a 54 x 32 rectangle (each hole by its own place, no pattern rule): generator v5 passes, one hole 0.2 mm off fails. ToolInterface.test_R2_59_holes_on_a_rectangle.
- **R2-60** (EXO-950, EXO-965) holes on two circles (xArm: four M6 on 50, two on 63): a face drilling only the inner four fails ("2 missing"); all six pass. ToolInterface.test_R2_60_holes_on_two_circles.
- **R2-61** (EXO-912, EXO-965) the 31.5 H7 locating recess, bored through a generator v5 mount: 31.5 mm passes; 31.2 mm fails `R2c register not reproduced`; a recess the corpus wants 9 mm deep in an 8 mm bore fails. ToolInterface.test_R2_61_the_recess_bored_through.
- **R2-62** (EXO-951, EXO-965) Gen3's 71.05 recess 2.9 deep, a pocket cut by the mount's register record: off its centre, 70 mm across, 2 mm deep or not declared fail. ToolInterface.test_R2_62_the_recess_as_a_pocket.
- **R2-63** (EXO-955, EXO-965) Z1's 56 mm boss 7 high proud of its shoulder face, drawn by the register record (and by the model as printed material): 50 mm, 6 high, hex, 1 mm off centre or not drawn fail; the tool side probe does not count it. ToolInterface.test_R2_63_a_boss_proud_of_the_face.
- **R2-64** (EXO-947, EXO-948, EXO-965) a boss that is the robot's face (SO-101's 19.95 horn, YAM's 35.54 hex hub): generator v5's 52 mm discs fail; a 19.95 disc and a hexagon of the hub's size, any turn, pass. ToolInterface.test_R2_64_a_boss_that_is_the_face.
- **R2-65** (EXO-965) the face diameter: Gen3's 75 mm face; generator v5's block reaches 37.40 mm across its channels and fails `R2c face smaller than the robot's`; a 76 mm disc passes. ToolInterface.test_R2_65_the_face_diameter.
- **R2-66** (EXO-965) holes and the pin hole no shallower than the robot's (iiwa: M6 6 deep, pin 7): a 5 mm bore and a 6 mm pin hole fail. ToolInterface.test_R2_66_holes_and_the_pin_as_deep_as_the_robots.
- **R2-67** (EXO-916 4, EXO-965) a cup (second body) is attached when seated on its pad and its screws reach their inserts: SO-101's 68 mm cup's M3 x 30 end 34.2 mm above the pad (`R2c mount not attached to its pad`); ViperX's passes; lifted 1 mm it shares no face. ToolInterface.test_R2_67_a_cup_is_held_by_its_screws.
- **R2-68** (owner, EXO-965) blank gen-v4 faces where the corpus records an interface now fail (stored gen-v4 YAM and SO-101). ToolInterface.test_R2_68_blank_gen_v4_faces_now_fail.
- **R2-69** (EXO-965) the ISO 9409-1 fields kept consistent with tool_interface: a pin direction, count, thread or pitch circle that disagrees is `R2c corpus records disagree` (NOT CHECKED); every corpus arm agrees; the thread table holds M2, M3, M4, M5, M6 (CNC Kitchen's standard inserts) and the ISO pin table sizes 40 and 50. Pattern.test_R2_47_the_pin_is_the_tool_interfaces, test_R2_48_the_hole_count_comes_from_the_corpus, test_R2_49_the_threaded_holes_take_their_inserts, test_R2_49_M2_M3_M5_holes_take_their_inserts, test_R2_26_a_thread_or_size_the_checker_does_not_know.
- **R2-70** (EXO-916 3, EXO-965) generator v5's index notches carry the stator mark they read against: a mark off the notch's angle, or a notch where its pad's chord took the rim, is no zero reference. Notch.test_R2_70_the_notch_and_its_stator_mark.
- **R2-71** (EXO-966 2, EXO-983) a register boss cut back round the holes it would cover (`register.scallops`, generator v5 at c179ffa): Z1's boss cut r 4.1 round its eight M3 bores (8 cuts of 14.7 deg, two thirds of its rim left) passes 2c; a cut-out round no hole, one that cuts nothing off the boss and one taking the whole rim (over REGISTER_CUT_ARC_MAX_DEG) fail `R2c register not reproduced`.

## Open (owner or builder decision)

- Decided by the owner on 2026-12-01 (EXO-637): R2-13 (a notch on the planned part), R2-26
  (holes and pin at the pattern's places), and a refused end link fails 2c here and rule 1 by
  its own check.
- Decided on 2026-12-01 (fix round): a blank face where the corpus names a pattern FAILS; the
  pin is not judged until the corpus carries its direction per arm; OpenMANIPULATOR-X's 2c
  orientation is NOT CHECKED without hiding other failures.
- Still open: the tool side probe against every body at home or the last body's own parts only
  (Fable EXO-699); a tool axis per arm in the corpus (OpenMANIPULATOR-X).
- EXO-965, for the owner: the face diameter is measured on the block's convex hull, so a
  channel through the rim counts as cut (Gen3 short by 0.1 mm); PRINT_ALLOWANCE_MM 0.2 on fits;
  the ISO 9409-1 pin table holds sizes 40 and 50 only (the standard was not read).

- **R2-72** (owner 2026-12-02, EXO-988) the mount generated on ISO 9409-1 flanges only: UR5e's card says `generated (ISO 9409-1)` and its face left blank fails; Gen3 (a maker flange) left blank passes, `manual adapter`, its interface reported (`would_not_match`, the proposed MANUAL_FACE_MIN_MM2); Gen3's face 5 mm off its place or 10 deg tilted fails. The full checks R2-49 to R2-71 run on non-ISO arms with their corpus kind planted as ISO.
- **R2-73** (Codex EXO-993, EXO-1001) a missing depth on an ISO flange hole does not pass by absence: UR5e's four M6 bores with their depths deleted are NOT CHECKED, `R2c hole depth not given`.
- **R2-74** (Codex EXO-993, EXO-1001) a notch needs its stator mark: Gen3's notches with their marks deleted fail `R2b no zero reference` (the record draws no stator mark).