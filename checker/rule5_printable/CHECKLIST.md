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
  Checker: both. The exact segments are measured (distance and inside test); polygon and segments more than 0.05 mm apart fail `R5 outlines disagree` (E3 and E3b: 1.446 mm); E3b's web on its shrunk segments also fails.
- **R5-05** xArm6's last link relabelled face to edge, geometry unchanged: scorer-2's web went from 2.999881 to 10.999881 and the verdict flipped (Codex). Numbers unchanged: labels are never read. EXO-579. C579/baseline_evidence.py. `codex_xarm6_label_only.patch.json`. CodexAudit.test_label_does_not_move_a_measurement.
- **R5-06** YAM webs validated against the solids: 3.0006, 3.0002, 3.0001, 9.2995, 13.0655 against 3.001, 3.0002, 3.0001, 9.300, 13.061 (Fable EXO-588). The webs of 3.0001 pass (MEAS_TOL_MM).

## Screw rings

- **R5-07** link_45's plate scaled 0.8 toward the inserts. FAIL `R5 screw ring under 2.0`; a dump whose module record moves the inserts changes nothing (the checker's own module). EXO-535. recipe in the test. PlantedFaults.test_ring_under_2.
- **R5-08** PiPER link_23's rotor pad r 15 with no outline: about 0.9 mm round the r 11 holes (Codex). FAIL. EXO-581. `codex_ring_pad_r15.patch.json`. analogue.
  Checker: scorer-3 PASSED it (2.4 mm, rim to the hole's edge). On the outer face the counterbore (r 3.1) is the screw's opening: its wall to the pad's edge is 0.9 mm, FAIL.
- **R5-09** gen-v2's end link: its mount block's slots leave 3.5 - 1.6 = 1.90 mm on all four rotor holes (Codex EXO-596 #6). FAIL "screw ring 1.900 mm ... bounded by the mount block (4 holes under 2.0)". The stored gen-v2 YAM v1 card fails rule 5 on this alone. C596/end_review.py, end_adversarial.py, yam-claim-end-final.log. `checker/common/tests/fixtures/dumps_gen_v2/` (YAM, SO-101, Panda as planned); synthetic: EndLink.make(hub_half=7.5). EndLink.test_flat_ring_to_the_mount_block.
- **R5-10** route mutations the planner's checker missed: pad r 5 (ring), width 0.2 (section) (Codex EXO-596). C596/previous/mutations.py, mut.log (route dicts, not dumps).

## Bends and section

- **R5-11** link_45 width 54: inside wall 5.0 becomes 4.0. FAIL `R5 bend radius`. EXO-535. recipe in the test. PlantedFaults.test_bend_radius.
- **R5-12** every ribbon 52 x 1 mm (Fable E5) and 6 x 2 mm (E6). FAIL `R5 section under the smallest printed link`. EXO-590, EXO-595. `fable_E5.patch.json`, `fable_E6.patch.json`. FableAudit.test_section_under_the_smallest_printed_link.
- **R5-13** link_45's bend replaced by a sharp corner (Fable B4, counted here by Fable). scorer-3 fails it under rule 1 ("sharp corner"); decide whether rule 5 reports it too (a radius-0 bend). EXO-590. `fable_B4.patch.json`. FableAudit.test_sharp_corner_fails_rule1.
  Checker: rule 1's only; rule 5 measures arcs, B4's codes are the base's.

## Nothing on a screw head

- **R5-14** YAM as planned by gen-v0: link_12's plate over the 90 and 180 deg rotor screws (the solids agree, EXO-535). FAIL with exactly those two. Base.test_base.
- **R5-15** a short ribbon piece standing on link_23's pad over the 0 deg hole. FAIL "M3 at 0 deg". EXO-535. recipe in the test. PlantedFaults.test_screw_head_covered.
- **R5-16** a wall standing on link_34's pad over the 90 deg rotor screw (Fable E7). FAIL. EXO-590. F580/fp_run5.py. `fable_E7.patch.json`. none (scorer-3 also fails rule 1 on it).
- **R5-17** PiPER link_23's plate point moved onto module A1's rotor head at (11, 0, 8.5) (Codex). FAIL. EXO-581. `codex_plate_on_exposed_head.patch.json`. none.
- **R5-18** a foreign plate tongue 2 mm into A5's 0 deg rotor head, seated z 6 to 9, below the pad face (Codex; scorer-2 checked only z 8.01 to 9). FAIL "link_56: rotor pad M3 at 0 deg under link_23.plate". EXO-579. C579/collide/foreign_plate_buried.py. `codex_buried_head_foreign_plate.patch.json`. CodexAudit.test_buried_screw_head.
- **R5-19** link_23's own plate grown round A2's 0 deg head at z 7 (Codex). FAIL. EXO-579. C579/collide/plate_buried.py. `codex_buried_head_own_plate.patch.json`. none.
  Checker: scorer-3 PASSED it (the link's own plate tested only above the pad face). The own plate, stop and insert heads now count over the whole head; only the own ribbon (joined into the pad slab, where the counterbore is cut through it) counts above the face alone.
- **R5-20** a 0.5 x 0.5 mm strip at A1 module z 7 (inside the head) and z 8.5 (over it) (Codex). FAIL both. EXO-579. C579/collide/embedded_head.py. `codex_strip_in_head_z7.patch.json`, `codex_strip_over_head_z8_5.patch.json`. none.
- **R5-21** PiPER unchanged (Codex control). The stored PiPER card's rule 5 result. EXO-581. `codex_piper_control.patch.json`.
  Checker: both stored PiPER cards are scorer failures; scorer-3's rule5 on this dump passes, and so does the checker, with the numbers of the stored dump.
- **R5-22** a solid 44 x 44 mm end block over the rotor screws (synthetic gen-v2 end link on gen-v0 Panda). FAIL: four screws covered by end_A7.mount, and a ring. EndLink.test_solid_block_over_the_rotor_screws.
- **R5-23** a slab 2 mm ABOVE link_34's rotor screw heads (Fable E8). Driver access only: NOT a rule 5 fault (owner: screwdriver access is not a rule). scorer-3 fails it under rule 1. EXO-590. `fable_E8.patch.json`.
  Checker: E8 as built is no slab. Its first segment is vertical, so the transported 52 x 8 section stands 52 mm tall along the planted straights (on the 90 deg head) and the return straight lies on the 270 deg head: rule 5 fails it rightly (rule 1 R1-44 says the same of its corners). The slab Fable meant is tested as a box 2 mm above the heads: no head fails, the 90 deg driver path is reported.
- **R5-24** the end link's driver path: scorer-3 tests a cylinder from the head seat up to the mount face. Keep the head part (seat to head top) only, per the owner's decision; confirm with the parity run (on the stored gen-v2 YAM card the end link's screw test finds nothing either way).
  Checker: the head only, as for every link; the straight driver path over EVERY screw (r 3.5, 30 mm from the seat face, the planner's report-only path) is information. Tested with a solid above an end link screw.
- **R5-25** gen-v3's end link carries the tool's flange bolt holes and a dowel pin on its mount face (EXO-608 1, b94b593; in the dump since df7949b): their rings to the block outline and to each other, the same 2.0 mm rule (scorer-3 df7949b). No stored gen-v3 dump yet (scores/gen-v3__criteria-v0__scorer-3 was still planning on 2026-12-01).
  Checker: tested on gen-v2 YAM's end link with gen-v3's channels (3.7 mm from each rotor screw) and a 31.5 mm flange pattern: valid, a hole moved out to the rim, a pin on a hole.
- **R5-26** plate material outside the planner's own proxy: a point 0.999 mm inside the plate, 0.237 mm outside every gate wedge (Codex EXO-596). The checker's proxies must hold all plate material (outline simplified to 0.05 mm only). C596/plate_gap.py, plate_gap.log.
  Checker: every gen-v2 YAM plate point more than 0.06 mm inside the outline and outside the opening, on a 2 mm grid, and Codex's point (link_A56, 1.000 mm inside), lie in a plate proxy.

## Information only

- **R5-27** bed fit: UR5e, UR10e and Jaco2 links are longer than any bed (Fable EXO-590): reported, never a failure (owner). Printers: Bambu P1S 256 x 256, Bambu H2S 340 x 320 x 340.
- **R5-28** plate 1 mm thick (Fable E4): no rule 5 threshold; rule 1 catches the plate off the stator. `fable_E4.patch.json`.

## Decided (EXO-640)

- R5-04: one geometry measured, a disagreement fails. R5-13: rule 1's. R5-24: information.
  R5-08 and R5-19: scorer-3 misses, now caught. R5-23: the fixture is not what it says.
