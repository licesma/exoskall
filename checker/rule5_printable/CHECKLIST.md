# Rule 5 checklist: every audit finding this rule must cover

One line per finding or planted fault: what it is, what rule 5 must do, its source issue, the
reproduction (temporary folders; copies in `tests/fixtures/audit_scripts/`), the input fixture
in `tests/fixtures/` (`*.patch.json`, rebuilt exactly by `checker.common.testing.patched_dump`),
and the scorer-3 test that encodes it today (tools/test_score_arm.py). Each line has its test,
`tests/test_check.py` test_R5_NN_... (EXO-640); what the builder found or decided is under the
line as "Checker:".

Folders: C579 = /tmp/codex_exo/scratch_scorer, F580 = /tmp/exo580/work,
C596 = /tmp/codex_exo/scratch_review3.

## Web

- **R5-01** link_23's plate outline scaled 0.99, 0.985, 0.98: web 2.4 to 2.7 mm (Fable E1). FAIL `R5 web under 3.0`. EXO-590. F580/fp_run3.py. `fable_E1_0990.patch.json`, `fable_E1_0985.patch.json`, `fable_E1_0980.patch.json`. PlantedFaults.test_web_under_3 (0.97).
- **R5-02** PiPER link_23's plate rim moved 0.5001 mm in: web 2.50002 mm (Codex). FAIL. EXO-581. C579/collide/print_probes.py. `codex_web_2_5.patch.json`. analogue.
- **R5-03** a thin web while the dump claims a 1 mm smaller actuator opening (Fable E2). FAIL by the checker's own opening (rule 1 fails the claim). EXO-590. `fable_E2.patch.json`. FableAudit.test_module_dimensions_that_lie_fail_rule1.
- **R5-04** the plate polygon shrunk 3 percent while the exact outline segments are not (Fable E3), and the reverse (E3b). OPEN: measure one geometry consistently, or flag the disagreement. EXO-590, EXO-588. `fable_E3.patch.json`, `fable_E3b.patch.json`. none.
  Checker (fix round, EXO-651/652): one solid per part. The model's polygon (common.boundary.outline_polygon) is what is measured and collided with; its distance to the exact segments (outline_deviation_mm, every edge and arc walked) over 0.05 mm makes the part NOT CHECKED `R5 outlines disagree`, measured on neither (E3, E3b).
- **R5-05** xArm6's last link relabelled face to edge, geometry unchanged: scorer-2's web went from 2.999881 to 10.999881 and the verdict flipped (Codex). Numbers unchanged: labels are never read. EXO-579. C579/baseline_evidence.py. `codex_xarm6_label_only.patch.json`. CodexAudit.test_label_does_not_move_a_measurement.
- **R5-06** YAM webs validated against the solids: 3.0006, 3.0002, 3.0001, 9.2995, 13.0655 against 3.001, 3.0002, 3.0001, 9.300, 13.061 (Fable EXO-588). The webs of 3.0001 pass (MEAS_TOL_MM).

## Screw rings

- **R5-07** link_45's plate scaled 0.8 toward the inserts. FAIL `R5 screw ring under 2.0`; a dump whose module record moves the inserts changes nothing (the checker's own module). EXO-535. recipe in the test. PlantedFaults.test_ring_under_2.
- **R5-08** PiPER link_23's rotor pad r 15 with no outline: about 0.9 mm round the r 11 holes (Codex). FAIL. EXO-581. `codex_ring_pad_r15.patch.json`. analogue.
  Checker: scorer-3 PASSED it (2.4 mm from the hole's edge, which still passes the 2.0 ring). Decided (coordinator, EXO-640 fix round): the counterbore wall has its own minimum, 1.0 mm, the module's design value to the centre bore; r 15 leaves 0.9: FAIL `R5 counterbore wall under 1.0`.
- **R5-09** gen-v2's end link: its mount block's slots leave 3.5 - 1.6 = 1.90 mm on all four rotor holes (Codex EXO-596 #6). FAIL "screw ring 1.900 mm ... bounded by the mount block (4 holes under 2.0)". The stored gen-v2 YAM v1 card fails rule 5 on this alone. C596/end_review.py, end_adversarial.py, yam-claim-end-final.log. `checker/common/tests/fixtures/dumps_gen_v2/` (YAM, SO-101, Panda as planned); synthetic: EndLink.make(hub_half=7.5). EndLink.test_flat_ring_to_the_mount_block.
- **R5-10** route mutations the planner's checker missed: pad r 5 (ring), width 0.2 (section) (Codex EXO-596). C596/previous/mutations.py, mut.log (route dicts, not dumps).

## Bends and section

- **R5-11** link_45 width 54: inside wall 5.0 becomes 4.0. FAIL `R5 bend radius`. EXO-535. recipe in the test. PlantedFaults.test_bend_radius.
- **R5-12** every ribbon 52 x 1 mm (Fable E5) and 6 x 2 mm (E6). FAIL `R5 section under the smallest printed link`. EXO-590, EXO-595. `fable_E5.patch.json`, `fable_E6.patch.json`. FableAudit.test_section_under_the_smallest_printed_link.
  Checker: decided, the owner set no section: scorer-3's 25 x 7.8 is not enforced; a side under the 3 mm wall fails `R5 section side under 3.0` (E5, E6 still fail; 52 x 7.79 and 24.9 x 8 pass, Fable EXO-683).
- **R5-13** link_45's bend replaced by a sharp corner (Fable B4, counted here by Fable). scorer-3 fails it under rule 1 ("sharp corner"); decide whether rule 5 reports it too (a radius-0 bend). EXO-590. `fable_B4.patch.json`. FableAudit.test_sharp_corner_fails_rule1.
  Checker: rule 1's only; rule 5 measures arcs, B4's codes are the base's.

## Nothing on a screw head

- **R5-14** YAM as planned by gen-v0: link_12's plate over the 90 and 180 deg rotor screws (the solids agree, EXO-535). FAIL with exactly those two. Base.test_base.
- **R5-15** a short ribbon piece standing on link_23's pad over the 0 deg hole. FAIL "M3 at 0 deg". EXO-535. recipe in the test. PlantedFaults.test_screw_head_covered.
- **R5-16** a wall standing on link_34's pad over the 90 deg rotor screw (Fable E7). FAIL. EXO-590. F580/fp_run5.py. `fable_E7.patch.json`. none (scorer-3 also fails rule 1 on it).
- **R5-17** PiPER link_23's plate point moved onto module A1's rotor head at (11, 0, 8.5) (Codex). FAIL. EXO-581. `codex_plate_on_exposed_head.patch.json`. none.
- **R5-18** a foreign plate tongue 2 mm into A5's 0 deg rotor head, seated z 6 to 9, below the pad face (Codex; scorer-2 checked only z 8.01 to 9). FAIL "link_56: rotor pad M3 at 0 deg under link_23.plate". EXO-579. C579/collide/foreign_plate_buried.py. `codex_buried_head_foreign_plate.patch.json`. CodexAudit.test_buried_screw_head.
- **R5-19** link_23's own plate grown round A2's 0 deg head at z 7 (Codex). FAIL. EXO-579. C579/collide/plate_buried.py. `codex_buried_head_own_plate.patch.json`. none.
  Checker: decided (coordinator, after Codex and Fable EXO-651/652): NOT a fault. The builder joins the plate before it cuts the counterbores (BuildArmGen.build_link), so the material inside the pad slab is cut as the ribbon's is: the link's own printed parts (ribbon, plate, stop, mount) count only above the pad face; the same plate raised 1 mm over the head fails.
- **R5-20** a 0.5 x 0.5 mm strip at A1 module z 7 (inside the head) and z 8.5 (over it) (Codex). FAIL both. EXO-579. C579/collide/embedded_head.py. `codex_strip_in_head_z7.patch.json`, `codex_strip_over_head_z8_5.patch.json`. none.
- **R5-21** PiPER unchanged (Codex control). The stored PiPER card's rule 5 result. EXO-581. `codex_piper_control.patch.json`.
  Checker: both stored PiPER cards are scorer failures; scorer-3's rule5 on this dump passes, and so does the checker, with the numbers of the stored dump.
- **R5-22** a solid 44 x 44 mm end block over the rotor screws (synthetic gen-v2 end link on gen-v0 Panda). FAIL: four screws covered by end_A7.mount, and a ring. EndLink.test_solid_block_over_the_rotor_screws.
- **R5-23** a slab 2 mm ABOVE link_34's rotor screw heads (Fable E8). Driver access only: NOT a rule 5 fault (owner: screwdriver access is not a rule). scorer-3 fails it under rule 1. EXO-590. `fable_E8.patch.json`.
  Checker: E8 as built is no slab. Its first segment is vertical, so the transported 52 x 8 section stands 52 mm tall along the planted straights (on the 90 deg head) and the return straight lies on the 270 deg head: rule 5 fails it rightly (rule 1 R1-44 says the same of its corners). The slab Fable meant is tested as a box 2 mm above the heads: no head fails, the 90 deg driver path is reported.
- **R5-24** the end link's driver path: scorer-3 tests a cylinder from the head seat up to the mount face. Keep the head part (seat to head top) only, per the owner's decision; confirm with the parity run (on the stored gen-v2 YAM card the end link's screw test finds nothing either way).
  Checker: the head only, as for every link; the straight driver path over EVERY screw (r 3.5, 30 mm from the seat face, the planner's report-only path) is information. Tested with a solid above an end link screw.
- **R5-25** gen-v3's end link carries the tool's flange bolt holes and a dowel pin on its mount face (EXO-608 1, b94b593; in the dump since df7949b): their rings to the block outline and to each other, the same 2.0 mm rule (scorer-3 df7949b). No stored gen-v3 dump yet (scores/gen-v3__criteria-v0__scorer-3 was still planning on 2026-12-01).
  Checker: tested on the end link gen-v3 planned for the Panda (`gen_v3_panda_end_link.json`: ISO 50-4-M6, the moved pin; refused there by the planner's tool box), put on gen-v0 Panda's last rotor: valid as planned, a hole at the block's edge fails.
- **R5-26** plate material outside the planner's own proxy: a point 0.999 mm inside the plate, 0.237 mm outside every gate wedge (Codex EXO-596). The checker's proxies must hold all plate material (outline simplified to 0.05 mm only). C596/plate_gap.py, plate_gap.log.
  Checker: every gen-v2 YAM plate point more than 0.06 mm inside the outline and outside the opening, on a 2 mm grid, and Codex's point (link_A56, 1.000 mm inside), lie in a plate proxy.

## Information only

- **R5-27** bed fit: UR5e, UR10e and Jaco2 links are longer than any bed (Fable EXO-590): reported, never a failure (owner). Printers: Bambu P1S 256 x 256, Bambu H2S 340 x 320 x 340.
- **R5-28** plate 1 mm thick (Fable E4): no rule 5 threshold; rule 1 catches the plate off the stator. `fable_E4.patch.json`.
  Checker: decided, plate and pad thickness are rule 1's (the documented 8 mm); NOT_COVERED says so. Fable EXO-682 #4: PiPER link_12 at 1.0 mm passes rule 1 today: rule 1's to fix.

## Fix round: the Codex and Fable checks (EXO-651, EXO-652 and its children)

C651 = fixtures/audit_scripts/codex_exo651 (reproduce_rule5.py, rule5_out.md), F652 =
fixtures/audit_scripts/fable_exo652 (c*.py, mutate.py).

- **R5-29** every rotor counterbore is 1.0 mm from the centre bore (11 - 3.1 - 6.9) by the module's design (Codex EXO-651 #1). The counterbore wall minimum, 1.0 mm: stock arms pass. C651.
- **R5-30** a ribbon entering the free face square to it, between scorer-3's sections: PiPER A4 onward moved 5.9 mm along link_34's plate y, web 1.99974 mm passed (Codex #2). FAIL `R5 web under 3.0`: the swept volume is sliced. C651 shift_downstream.
- **R5-31** collision and measurement on different solids: YAM link_12 without `outline_xy` lost its two heads; gen-v2 YAM's mount without `outline_xy` went from 1.90 to 7.4 (Codex #3, Fable EXO-682 #1). Both still FAIL; a mount outline widened with its pieces left is NOT CHECKED. C651, F652/c1.py.
- **R5-32** an 8 mm shortcut through an exact arc read as 0.0005 mm (Codex #4, Fable #7). NOT CHECKED `R5 outlines disagree`. C651.
- **R5-33** a dowel pin on a flange hole's centre passed; a hole with no bound was dropped (Codex #5, Fable EXO-682 #2, #3). FAIL; features compared by index, a hole off the block held by nothing. C651, F652/c2.py.
- **R5-34** names changed verdicts: a link without frame_a placed by its label (A3 PASS, A1 FAIL); an end link renamed link_12 hid eight heads (Codex #6). NOT CHECKED whatever the label; FAIL whatever the name. C651.
- **R5-35** a head hit reported with 0.15 mm of air: the counterbore's r 3.1 used for contact (Codex #7). Contact at the head's r 2.75; the counterbore clearance is information. C651.
- **R5-36** equivalent records: 52 x 8 written 8 x 52 failed the section; an arc's declared r overrode its three points (Codex #8, Fable #8). The same solid gives the same verdict. C651.
- **R5-37** no printed part was a PASS (Fable EXO-682 #6). NOT CHECKED `R5 no printed part`.
- **R5-38** a wrong module joint label raised (Fable EXO-683 #5). Module i is corpus joint i. F652.
- **R5-39** an unplaced link 0.2 mm wide hid behind NOT CHECKED (Codex, should fix). The part's own record is judged before its placement: FAIL `R5 section side under 3.0`.
- **R5-40** Lite 6, xArm 6 and 7 failed on webs 0.00012 mm short (Fable EXO-683 #1). Decided: MEAS_TOL_MM 1e-3 on lengths, never angles: they pass; 2.95 fails.
- **R5-41** a web fault on one face only, each face (mutation survivors, Codex, Fable EXO-712): Panda link_45's ribbon 0.1 mm off (free face, 2.900), PiPER link_23's plate turned -0.8 deg and brought in (mating face).
- **R5-42** each ring bound alone (Fable EXO-712): the own stop block (r_in 13, 0.4 mm), the ribbon leaving the pad face (pad 6.5 thick), the inserts on one plate face at a time (plate turned +-0.8 deg).
- **R5-43** a pad with a chord, untested (Fable EXO-683 #4, EXO-712): x 16 passes (wall 1.9, ring 3.4), x 14 fails both.
- **R5-44** the planner's 135 deg bend cap (Codex, Fable EXO-703 #5). Decided: information only.
- **R5-45** the bend radius at its threshold (Fable EXO-712: r 10 survived): an arc drawn at 14.98 fails, at 15.0 passes.
- **R5-46** FANUC and Unitree Z1 failed only on a head covered by ANOTHER body at the reference pose, free 20 deg away (Fable EXO-683 #2). Decided: such a head fails only when no sampled angle of the joints between the bodies frees it; else information with the freeing angle. A ring on the stator side over link_34's heads fails.
- **R5-47** (EXO-733, EXO-762) the gen-v3 Panda end link drawn in another of the rotor's four positions (frame_a turned 90 deg, its coordinates turned back): the same part, measured in its own frame (`common.model.Model.record_frame`): the same verdict and numbers.
- **R5-48** (EXO-736) a module's own joint stop grown to r 33 (a strong stop): drawn as a solid of the model, its stator volume in the mass (0.21 g more); the verdict unchanged. A minimum printed chord for a stop block is not a rule (the owner's to set).
- **R5-49** (Codex EXO-877 item 9, mat_heads.py) Unitree Z1's insert head on link_45 under link_23's ribbon, freed by turning joint3 to -9.5 deg; with the stops of joints 3 and 4 narrowed to a 0.0001 deg travel round the reference pose it PASSED, freed at -9.5 deg, an angle the device cannot reach: `common.joint_ranges.sweep_interval` swapped in the whole URDF range when the device's travel was under 1 deg. Must: the device's own travel (its middle when narrower than the margins): FAIL `R5 plate or wall on a screw head`. FixRoundExo880.test_R5_49_a_head_freed_only_inside_the_devices_own_travel.
- **R5-50** (Codex EXO-877, EXO-879; EXO-845, EXO-889; owner via EXO-880) the printed stators are parts (each module's own stop block, `<module>.stator`), and both blocks of a stop have a root chord 2 r_in sin(arc / 2) of at least STOP_ROOT_CHORD_MIN_MM 3.0 mm, the owner's wall (1.8 mm, the planner's floor, considered): round 4 iiwa PASSES (stators 5.495 and 21.05 mm, links 5.221 and 20.0 mm); its link_A12 stop at 8.5 deg (2.964 mm) FAILS `R5 stop root chord under 3.0`, 8.7 deg passes; A1's joint stop at 8.1 deg (2.973 mm) FAILS on `A1.stator`, 8.2 deg passes. No gen-v0 to gen-v3 plan is under it; gen-v4 UR5e (A3, A5, A6), ViperX and WidowX (A1) are (5 deg blocks: 1.80 mm link, 1.84 mm stator). FixRoundExo880.test_R5_50_stators_are_parts_and_stop_roots_have_a_floor.
- **R5-51** (EXO-845 W1, make_blade_dump.py) stored gen-v3 YAM with every stator block a 0.5 deg blade (0.18 mm) and each link stop widened by what it lost (the same travel) was REPRODUCED, rule 4 at 1.000. Must: FAIL `R5 stop root chord under 3.0` on every blade. FixRoundExo880.test_R5_51_a_blade_is_no_stop.
- **R5-52** (EXO-963, EXO-965) generator v5's bored one-piece mount: 24 convex ring sectors, `outline_xy` the outer loop only, `bore` the inner one: read as two descriptions 16.683 mm apart, the whole end link NOT CHECKED (`R5 outlines disagree`) on iiwa 14 and 7, Panda, UR5e, UR3e. Must: one outline with its inner loop; the bore record moved 1 mm, 0.75 mm smaller or its circle bent is NOT CHECKED. GenV5Mounts.test_R5_52_a_bored_mount_is_one_outline_with_its_inner_loop.
- **R5-53** (EXO-965) rings round every bore: an insert bore's ring to the mount's inner bore (the bore grown to r 20 leaves under 1 mm). GenV5Mounts.test_R5_53_rings_round_every_bore.
- **R5-54** (EXO-965) an insert bore as deep as its insert (M6 12.7 mm long: a 10 mm bore fails) and inside its part (16.5 mm under a face 16 mm over the pad's bottom breaks through). GenV5Mounts.test_R5_54_an_insert_bore_as_deep_as_its_insert_inside_its_part.
- **R5-55** (EXO-965) an insert walled as its maker asks (M6 3.3 mm: a block 0.4 mm smaller leaves 2.97, over the 2 mm rule, under the insert's) and as its record declares (4.0 declared, 3.3 drawn). GenV5Mounts.test_R5_55_an_insert_walled_as_its_maker_asks_and_as_declared.
- **R5-56** (EXO-963, EXO-965) generator v5's cup read as one body over the rotor heads (SO-101, ViperX failed rule 5). Must: the pad and the cup two printed parts; the rotor screws judged before the cup goes on; SO-101's own cup screws end 34.2 mm short of their inserts (`R5 screw does not hold`). GenV5Mounts.test_R5_56_a_cup_is_its_own_printed_part.
- **R5-57** (EXO-965) a cup screw engages its pad insert at least an ISO 4032 nut's height (M3 2.4 mm) and ends before the bore's bottom: ViperX's M3 x 8 (4.0 mm) pass, x 6 (2.0) and x 14 (below the bore) fail. GenV5Mounts.test_R5_57_a_cup_screw_engages_its_insert.
- **R5-58** (EXO-965) a cup without a pocket over a rotor head presses on it: `R5 plate or wall on a screw head`. GenV5Mounts.test_R5_58_the_cup_does_not_press_on_a_rotor_head.
- **R5-59** (EXO-965) the pad's cup inserts and dowel keep their rings (a pad insert beside a rotor counterbore fails). GenV5Mounts.test_R5_59_the_pads_inserts_and_dowel_under_a_cup.
- **R5-60** (EXO-916 2, EXO-965) a stop's buttress and pad ear are parts of their stator and link, their roots held to the 3 mm wall like the block's (5 deg at r 27 and r 26 fail). GenV5Mounts.test_R5_60_a_stop_supports_root.
- **R5-61** (EXO-955, EXO-965) holes beside a register boss: Z1's M3 insert bores on 59.5 under its 56 mm boss (0.25 mm covered; the robot's boss has scallops): FAIL `R5 screw ring under 2.0`; a 50 mm boss leaves them. GenV5Mounts.test_R5_61_holes_beside_a_register_boss.
- **R5-62** (EXO-951, EXO-965) holes in a recess pocket: Gen3's M5 open in the pocket's floor (no bound); one across the pocket's edge fails. GenV5Mounts.test_R5_62_holes_in_a_recess_pocket.
- **R5-63** (EXO-983) holes beside a cut boss: Z1's boss cut r 4.1 round each M3 bore (`register.scallops`) leaves them clear and passes; cut-outs of r 1.5 (cutting nothing), a bore left uncut and cut-outs too small (r 1.0, 1.25 mm inside each bore) leave the boss over the bores: rings of -0.25 and -0.04 mm.
