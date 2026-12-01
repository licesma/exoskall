# Rule 1 checklist: every audit finding this rule must cover

One line per finding or planted fault: what it is, what rule 1 must do, its source issue, the
reproduction (temporary folders; copies in `tests/fixtures/audit_scripts/`), the input fixture
in `tests/fixtures/` (`*.patch.json`: a committed gen-v0 dump plus the fields the audit changed,
rebuilt exactly by `checker.common.testing.patched_dump`), and the scorer-3 test that encodes
it today (tools/test_score_arm.py). Each fixture also records what scorer-3 says of it today
(`scorer3_today`, Fable's) or the edited file it reproduces (Codex's). Each line has one test in
`tests/test_check.py` named after its id (`test_R1_NN_...`); `Checklist.test_every_line_has_a_test`
keeps them in step. "Rule 1 finds" notes where the reason measured differs from the audit's note.

Folders: C579 = /tmp/codex_exo/scratch_scorer, F580 = /tmp/exo580/work,
C596 = /tmp/codex_exo/scratch_review3, F597 = /tmp/exo597_review/scratch.

## Planted faults

- **R1-01** link_56 ends 10 mm short of its plate (Fable B1). FAIL: no material joins pad and plate. EXO-590. F580/fp_run1.py. `fable_B1.patch.json`. PlantedFaults.test_link_cut_short_face_entry.
- **R1-02** link_56 ends 2 mm short (Fable B1b, control). PASS: the pieces still overlap by more than CONNECT_OVERLAP_MM (scorer-3 passes). EXO-590. F580/fp_run1.py. `fable_B1b.patch.json`. none.
- **R1-03** link_23 starts 40 mm along its first straight, off its pad (Fable B2). FAIL. EXO-590. F580/fp_run1.py. `fable_B2.patch.json`. none.
- **R1-04** link_45's bend deleted, a gap in the centre line. FAIL "centre line breaks". EXO-590 (repo test). recipe: delete `centre_line[1]` of link_45 on gen-v0 YAM. PlantedFaults.test_link_with_a_gap.
- **R1-05** link_23 cut 60 mm short at an edge entry. FAIL. EXO-535. recipe in the test. PlantedFaults.test_link_cut_short_edge_entry.
- **R1-06** module A2 slid 30 mm along its own axis, links untouched (Fable A5). FAIL: plate off its stator (rule 2a passes: a slide is legal). EXO-590. F580/fp_run1.py. `fable_A5.patch.json`. none.
- **R1-07** module A4 spun 20 deg about its axis, links untouched (Fable A6). FAIL: the plate no longer sits on the module. EXO-590. F580/fp_run1.py. `fable_A6.patch.json`. none.
- **R1-08** link_34 absent from the dump, no failure recorded (Fable G1). FAIL `R1 link missing` (the scorer at 59fabb6 passed at 4 of 5). EXO-590. F580/fp_run7.py. `fable_G1.patch.json`. CodexAudit.test_missing_and_extra_links.
- **R1-09** links[1] deleted (Codex). FAIL `R1 link missing`. EXO-581. C579/geom/probes.py. `codex_missing_link.patch.json`. CodexAudit.test_missing_and_extra_links.
- **R1-10** every link removed (Codex). FAIL, links_planned 0. EXO-581. C579/geom/probes.py. `codex_no_links.patch.json`. CodexAudit.test_missing_and_extra_links.
- **R1-11** a copy of the last link named ghost on A6 to A6 plus a declared mount frame (Codex). FAIL `R1 extra link`. EXO-579. C579/geom/probes.py. `codex_ghost_link_and_frame_mount.patch.json`. CodexAudit.test_missing_and_extra_links.
- **R1-12** counterfeit PiPER: failure list emptied, an extra A6-to-A6 link, a declared mount, a stop 6.05 mm short of its partner; scorer-2 said REPRODUCED. FAIL `R1 extra link` or `R1 link not between consecutive modules`, NOT by the budget record; provenance 'native, stopped by budget'. EXO-579, EXO-581. C579/false_verdict.py (log). `codex_counterfeit_piper.patch.json`. CodexAudit.test_counterfeit_piper_fails.
- **R1-13** link_56's last straight 10 mm short (Codex). FAIL. EXO-581. C579/geom/probes.py. `codex_short_ribbon.patch.json`. PlantedFaults.test_link_cut_short_face_entry.
- **R1-14** link_23's centre line ends 2.41 mm outside the plate outline while its material overlaps the plate (Codex). PASS (scorer-2 failed it: a false fail). EXO-579. C579/geom/probes.py. `codex_connected_off_centre.patch.json`. CodexAudit.test_connected_off_centre_ribbon_passes.
- **R1-15** link_23's first straight: end normal turned 90 deg, no roll recorded (Codex). FAIL "turns 90.00 deg with no recorded roll". EXO-581. C579/geom/probes.py. `codex_twist_exported_flat.patch.json`. CodexAudit.test_twist_exported_flat.
- **R1-16** planner section rolled 30 deg at the plate, swept flat (Fable F1). FAIL: swept section off the planned one. EXO-590. F580/fp_run4.py. `fable_F1.patch.json`. FableAudit.test_planned_section_rolled_against_the_swept_one.
- **R1-17** link_23's swept section rolled 30 deg (Fable F2). FAIL. EXO-590. F580/fp_run4.py. `fable_F2.patch.json`. none. Rule 1 finds: planner and builder agree on the rolled section (both normals turned), so the section check is silent; the tilted ribbon runs into A3's stator and actuator below the plate.
- **R1-18** the same rolled 90 deg (Fable F3). FAIL. EXO-590. F580/fp_run4.py. `fable_F3.patch.json`. none. Rule 1 finds: as R1-17.
- **R1-19** link_56 run through its own landing module A6 (rotor seat, stator, actuator), three variants (Fable B3b). FAIL "link_56.ribbon runs into A6.stator" (a link and the module it lands on are one rigid body: never posed against each other, so tested at home). EXO-590. F580/fp_run4.py, fp_run5.py, fp_run6.py. `fable_B3b_fp_run4.patch.json`, `fable_B3b_fp_run5.patch.json` (the test's), `fable_B3b_fp_run6.patch.json`. FableAudit.test_link_through_its_own_landing_module.
- **R1-20** link_56 rerouted onto A6's actuator opening (Fable B3c). FAIL: the ribbon runs into the actuator below the plate. EXO-590. F580/fp_run5.py. `fable_B3c.patch.json`. none.
- **R1-21** link_56 lands from the stator side at y 40, cutting the stator rim (Fable B3d). FAIL. EXO-590. F580/fp_run5.py. `fable_B3d.patch.json`. none.
- **R1-22** link_23 runs 40 mm further, across A3's actuator opening (Fable B3a). PASS: the builder cuts the opening through all link material in the plate slab (EXO-595); material below the plate would fail. EXO-590, EXO-595. F580/fp_run4.py. `fable_B3a.patch.json`. none.
- **R1-23** link_45's bend replaced by the sharp corner of its two straights (Fable B4; counted under rule 5 by Fable). FAIL "sharp corner" (TANGENT_TOL_DEG). EXO-590. F580/fp_run3.py. `fable_B4.patch.json`. FableAudit.test_sharp_corner_fails_rule1.
- **R1-24** the dump claims a joint stop r_in 26.5 (Fable C5). FAIL `R1 module dimensions differ from the doc`. EXO-590. F580/fp_run2.py. `fable_C5.patch.json`. none.
- **R1-25** the dump claims a 25 deg joint stop, the link stop 10 deg narrower (Fable C6). FAIL `R1 module dimensions differ from the doc` (and rule 3a fails on true dimensions). EXO-590. F580/fp_run2.py. `fable_C6.patch.json`. FableAudit.test_module_dimensions_that_lie_fail_rule1.
- **R1-26** thin web while the dump claims a smaller actuator opening (Fable E2). FAIL `R1 module dimensions differ from the doc` (and rule 5 by the checker's own opening). EXO-590. F580/fp_run3.py. `fable_E2.patch.json`. FableAudit.test_module_dimensions_that_lie_fail_rule1.
- **R1-27** plate 1 mm thick (Fable E4). scorer-3 FAILS rule 1 (mating face off the stator underside); rule 5 has no thickness threshold. EXO-590. F580/fp_run3.py. `fable_E4.patch.json`. none. Rule 1 finds: the mating face stays on the stator (the plate was thinned from below); with a 1 mm plate link_23's ribbon crosses A3's actuator opening BELOW the plate, where the builder's opening cut severs it (`link_23.ribbon runs into A3.actuator below the plate`).
- **R1-28** the dump's urdf_sha256 is not the URDF's. FAIL `R1 plan made for another URDF`, the plan judged as no plan (`arm.urdf_mismatch`). EXO-588, EXO-592. recipe: urdf_sha256 = 64 zeros. FableAudit.test_urdf_hash_mismatch_is_no_plan.
- **R1-29** Panda with its failure records removed and status set to complete (Fable G2b). Still FAILS on the seed record: the failure list is a claim. EXO-590. F580/fp_run7.py. `fable_G2b.patch.json`. OwnerRule1.test_rescued_plan_still_fails.
- **R1-30** link_34 refused, failures emptied, a seed crash planted. FAIL `R1 link refused` and `R1 crash: first-joint seed (first_hint, EXO-524)`. EXO-581. recipe in the test. PlantedFaults.test_refusal_and_crash_fail_rule1.
- **R1-31** a complete plan whose search was stopped by the budget (4 of 32). PASS (owner, 2026-12-01); provenance 'native, stopped by budget', counts in the headline. OwnerRule1.test_stopped_by_budget_passes_with_a_complete_plan.
- **R1-32** an end link refused. FAIL `R1 end link refused`. OwnerRule1.test_end_link_refused_or_off_its_pad_fails.
- **R1-33** an end link's mount block 1 mm above its pad. FAIL `R1 link not one connected body`. same test.
- **R1-34** a plan rescued by the adapter seed, otherwise valid. FAIL, not in the headline. OwnerRule1.test_rescued_plan_still_fails.

## Findings the rule must hold to

- **R1-35** The scorer trusted the dump's failure list, module record and link list (Codex EXO-579 #1, #4, #7; Fable EXO-588 "Independence", EXO-592 fix 3). Rule 1 reads status, seed, solve and geometry; the failure list only to quote a crash message.
- **R1-36** No link count was enforced: YAM passed with 0 of 5 links (Codex EXO-579 #4, EXO-581 table). Exactly one link per consecutive module pair, placed by measured geometry.
- **R1-37** Refused links called complete at small budgets (Fable EXO-597 caveat 1, EXO-599, EXO-605; Codex EXO-601 budget table). A refused link fails rule 1 whatever `status` says. Real case: gen-v2 SO-101, link_A45 refused (`checker/common/tests/fixtures/dumps_gen_v2/so101.plan.json.gz`; its stored v1 card fails rule 1). C596/bench_runner.py and its logs.
- **R1-38** An end link refused while the planner's own coverage reads 100 percent (Codex EXO-596 #4). FAIL `R1 end link refused`; the planner's coverage is never read. C596/no_complete.py, no_complete.log.
- **R1-39** A section normal jumps 60 deg on a vertical riser (Codex EXO-596 #6). Must be caught as a swept section off the planned one when a dump carries it. C596/sections.py, inspect_normal.py, actual-section.log (planner input only: no dump reproduces it yet). Planted on gen-v2 Panda link_A23's riser (segment 3).
- **R1-40** The planner's own checker caught 3 of 7 route mutations (Codex EXO-596): a reflected plate (R_t x column negated) and an 80 deg roll jump belong here; pad r 5 and width 0.2 are rule 5's. C596/previous/mutations.py, mut.log (route dicts, not dumps). Rule 1 finds: scorer-3 passed a reflected plate frame on every YAM link (the material still joins and the face still seats); sub-check e (plate frame a rotation, FRAME_TOL) now fails it. The 80 deg jump is caught as a section off the swept one.
- **R1-41** Provenance (native or rescued, finished or stopped by budget) shown, never a verdict (Codex EXO-581 table; Fable EXO-592 "split generator runs from links valid").
- **R1-42** Rule 1's crash test must not count the first-module seed record twice: a rescue is `R1 crash: first-joint seed (first_hint, EXO-524)` only (scorer-3 `provenance`).

- **R1-43** gen-v3 dumps (df7949b): `status` keeps the adapter's meaning (complete = the search finished, every sign combination solved in full); the planner's own plan status, refusals and joints without a stop are recorded as `planner_plan_status`, `planner_refused`, `planner_joints_without_stop`: claims. Rule 1 finds refusals and missing links from the links themselves.

## Open (owner or builder decision)

- **R1-44** Fable E8 (a slab 2 mm above link_34's rotor screw heads): scorer-3 fails it under rule 1 (not one connected body); as a rule 5 question it is driver access, which is not a rule. Confirm the rule 1 reason is a real disconnection, not a side effect. EXO-590. F580/fp_run5.py. `fable_E8.patch.json` (copied from rule 5's fixtures). Rule 1 finds: the planted route is straights joined at right angles (sharp corners, 90 deg), its planner section turned 90 deg against the swept one, and that ribbon runs into A4: real rule 1 faults of how the fault was built; the slab's height over the screws is not judged by rule 1.
- **R1-45** A dump without `frame_a` (old) is placed by its label, with a model note (checker.common.model): keep, or fail? Kept (no stored dump lacks it); the note is in `information.model_notes`. Owner to decide.
