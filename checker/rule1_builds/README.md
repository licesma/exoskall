# Rule 1: Builds

## The rule, in the owner's words

"Builds: every link gets built." (Esteban, criteria v1, EXO-528: "Every link builds; no
refusal.")

## Decisions already taken (owner, 2026-12-01)

- Plan level: "built" means planned and valid in the plan dump; no CAD is made (see
  `checker/README.md`, "Plan level").
- A plan the generator returns complete within the common budget passes rule 1 even if its
  search was stopped by the budget. The search status (sign combinations solved in full,
  stopped by budget) is information.
- The generator is judged as shipped: a crash fails rule 1, and a plan that exists only because
  the adapter seeded the first module (gen-v0 `first_hint`, EXO-524) fails it too. Such a plan is
  still loaded, so the other rules report numbers.
- The end link is judged under rule 2 (2c), unless the version plans one that is refused or
  invalid: then rule 1 fails as well. A version that plans no end link fails only rule 2c (and
  2b and 3a for the last joint's missing stop).

## Exact definition

Rule 1 PASSES when the plan the unmodified generator returned is complete and valid: every one
of the steps below holds. `check(arm)` in `check.py` calls one function per step, in this
order; each failed item is a named reason with its numbers.

1. `plan_for_this_urdf`: the dump holds a plan, status `complete` or `partial` with modules
   and a link list (`R1 no plan`), made for the URDF judged: its `urdf_sha256` is the file's
   (`R1 plan made for another URDF`; `arm.urdf_mismatch`, `arm.model` is None).
2. `generator_ran_unmodified`: no plan rescued by the adapter's seed, read from the dump's
   `seed` record (`R1 crash: first-joint seed (first_hint, EXO-524)`); no crash: status `crash`,
   a crashed sign combination (`solve.crashes`) or a crash record other than the seed's own
   (`R1 crash`); not killed at the hard limit (`R1 timeout`, `arm.timeout_s`).
3. `documented_module`: the module record the plan was made for agrees with the checker's own
   (`checker.common.module.module_differences`, within its MODULE_MATCH_TOL); a dump with
   modules but no module record fails too (`R1 module dimensions differ from the doc`).

Steps 4 to 8 measure the plan's geometry and run when there is a plan for this URDF
(`arm.model`; otherwise step 1 has failed).

4. `one_module_per_arm_joint`: one module per arm joint of the CORPUS entry
   (`R1 modules do not match the arm joints`).
5. `links_on_consecutive_modules`: every planned link's pad sits on a module's rotor (its
   `frame_a` is that module's frame) and its plate under the next arm joint's stator (plate
   origin and axis on that module's), measured by `checker.common.model.Model.locate`; the
   labels a, b are not read (`R1 link not between consecutive modules`).
6. `one_link_per_joint_pair`: every pair of consecutive arm joints (i, i + 1), counted from the
   corpus entry, is joined by exactly one of those links. None: `R1 link refused` when the dump
   refused a link, else `R1 link missing`; two or more: `R1 extra link`.
7. `each_link_one_body`: each link placed in step 5 is one connected body reaching both its
   interfaces (`R1 link not one connected body`, one reason per link naming every problem):
   - a. `centre_line_continuous`: consecutive segments meet, and every arc point lies on its
     radius, within CONNECT_TOL_MM;
   - b. `no_sharp_corner`: the tangent turns at most TANGENT_TOL_DEG where segments meet (a
     bend must be an arc);
   - c. `section_as_planned`: the swept section (`checker.common.ribbon.transported`, the
     first normal carried along the path) stands within SECTION_TOL_DEG of the planner's own
     at both ends of every segment, and a straight turns it only by a recorded roll;
   - d. `material_joins_pad_to_plate`: pad, ribbon (whole) and plate (whole outline) share
     material, each join overlapping by CONNECT_OVERLAP_MM, so that pad and plate are one
     component;
   - e. `plate_frame_is_a_rotation`: the plate frame is orthonormal with det +1 within
     FRAME_TOL (a reflected frame builds the mirror of the outline that was checked);
   - f. `plate_seats_on_stator`: the plate's mating face (its z nearer the stator) lies on the
     stator underside within PLATE_SEAT_TOL_MM at the three inserts;
   - g. `pad_on_rotor_face`: the pad's underside is on the rotor face (z 0 within
     CONNECT_TOL_MM);
   - h. `clear_of_landing_module`: the link does not run into the module it lands on: every
     part of it against that module's stator and joint stop, and every part but the plate
     against the actuator where it stands below the plate (the builder cuts the opening
     through all link material there), at home, nothing exempt, overlaps under
     `checker.common.collision.COLLISION_TOL_MM` not counted.
8. `planned_end_link_valid`: an end link the version plans is not refused
   (`R1 end link refused`); sits on the last arm joint's rotor
   (`R1 link not between consecutive modules`); is one body: its pad on the rotor face (g) and
   its mount block standing on its pad, lowest face at the pad top and every vertex within the
   pad radius, within CONNECT_TOL_MM (`R1 link not one connected body`).

Measurements are in `link_body.py` (numbers only, no tolerance), the run records in
`provenance.py`.

## Tolerances

| Constant | Value | Why |
|---|---|---|
| CONNECT_TOL_MM | 1e-3 mm | numerical: segments the planner joins share an end point exactly; arcs are exact; the pads stand on their faces exactly |
| TANGENT_TOL_DEG | 0.5 deg | the builder sweeps a section along a path; a kink is a bend of radius 0 (Fable B4) |
| SECTION_TOL_DEG | 0.1 deg | the planner checked one section, the builder makes another (Fable: 6 links, 14.2 to 56.1 deg) |
| CONNECT_OVERLAP_MM | 0.5 mm | proxies touching at a face are not one body; half a millimetre of shared material is |
| FRAME_TOL | 1e-6 | numerical: a rotation written to 16 digits; a reflection is off by 2 in its determinant |
| PLATE_SEAT_TOL_MM | 0.1 mm | the plate is screwed to the inserts; a gap or overlap above this is a misplaced plate |

Placement of a link on a module uses `checker.common.model.LOCATE_TOL_MM` (1e-3 mm) and
`PLATE_AXIS_TOL_DEG` (1 deg); module records are compared within
`checker.common.module.MODULE_MATCH_TOL` (1e-3): shared, in common. Named values that are not
tolerances: END_LINK_NONE, END_LINK_INVALID, END_LINK_VALID (the `end_link` number), NOT_COVERED
(the result's `not_checked`), and in `provenance.py` PLAN_STATUSES (`complete`, `partial`) and
SEED_CRASH_WHERE (the seed's own crash record).

## Failure reasons

The codes are the keys of `REASONS` in `check.py` (the same codes as scorer-3):
`R1 no plan`, `R1 plan made for another URDF`, `R1 crash`,
`R1 crash: first-joint seed (first_hint, EXO-524)`, `R1 timeout`,
`R1 module dimensions differ from the doc`, `R1 modules do not match the arm joints`,
`R1 link refused`, `R1 link missing`, `R1 extra link`,
`R1 link not between consecutive modules`, `R1 link not one connected body`,
`R1 end link refused`.

Each reason carries its numbers: for a link not one body, the worst value of every problem
found and its tolerance (`centre_line_gap_mm`, `arc_radius_error_mm`, `corner_turn_deg`,
`section_off_deg`, the three `*_join` booleans, `plate_frame_det`, `plate_seat_offset_mm`,
`pad_underside_z_mm`, `landing_module_hits`, `mount_gap_mm`, `mount_overhang_mm`) and its
modules (1-based); for a pair, `pair` and `refused_links` or `links`.

## Numbers reported

`links_planned` (pairs of consecutive arm joints joined by exactly one link placed there, valid
or not), `links_needed` (arm joints minus one), `end_link` ('none planned (rule 2c)', 'invalid',
'planned and valid').

## Information only (never the verdict)

- `provenance`: native or rescued by the adapter's seed; search finished or stopped by the
  budget; sign combinations solved in full of the total; CPU seconds and budget; whether the
  plan counts in the headline (scorer-3 `provenance`, same keys).
- `links`: one row per link record in dump order: status, measured modules (0-based),
  connected, the problems found; a refused link's reason.
- `model_notes`: a link placed by its label in an old dump, a plate whose opening could not be
  cut.

## What a PASS does not cover

- No CAD and no print: a link "builds" when its planned geometry is one connected body on its
  two modules. The Fusion path does not draw the end link yet (Codex EXO-596).
- Proxies, not solids: fillets, labels, counterbores are not modelled (checker README).
- The end link's pose against the robot's flange (rule 2c); the end link is not tested against
  any module (it lands on none).
- The planner's own claims (failure list beyond crash records, `planner_refused`,
  `planner_plan_status`, `planner_coverage`, labels a / b, `attach`) are never read for the
  verdict. The failure list's crash records are written by the adapter (tools/plan_dump.py)
  and each one also shows in `status` or `solve.crashes`: emptying the list hides no crash.

## Inputs

`arm.dump` (status, seed, solve, failures for crash records, cpu_s, module, modules, links,
end_link), `arm.urdf_mismatch`, `arm.urdf_sha256`, `arm.timeout_s`,
`arm.entry['arm_joints']`, `arm.model` (link_module, link_parts, parts, frames, mods, M,
end_link, end_attach, notes). Shared code: checker.common.dump (planned_links, refused_links,
end_link), module (module_differences), model (Model._part_hit), ribbon (transported,
seg_tangent, ribbon_pieces), proxies (Part, OUTLINE_TOL_MM), geometry2d (simplify_ring,
ensure_ccw, convex_pieces), collision (Prim, share_material with CONNECT_OVERLAP_MM),
transforms.

## Source in scorer-3

tools/score_arm.py at df7949b: `provenance` (1508), `rule1` (1535), `end_link_problem` (1632),
`link_material` (1749), `connectivity` (1795), `own_module_hits` (1890). Tests ported from
tools/test_score_arm.py: `Base`, the `PlantedFaults` link tests, the `CodexAudit` and
`FableAudit` rule 1 tests, `OwnerRule1`.

## Tests

`tests/test_check.py`: one test per CHECKLIST line (`test_R1_NN_...`, 45 lines, kept in step by
`Checklist.test_every_line_has_a_test`), valid stored plans that must pass, the interface, the
fixes below, sub-checks no audit isolates, the run records. A mutation run (every sub-check
disabled in turn) fails at least one test for each.

## Parity with scorer-3

`scorer3.py` maps the result onto a stored card: verdict `rules.1.pass` of the criteria v1
card, numbers `links_planned`, `links_needed`, `end_link`, codes `rules.1.codes`.
`python3 -I checker/parity.py --rules 1 --details`: 31 of 31 arms the same (gen-v0 29 less
Piper, whose stored card is a scorer failure, and the 3 gen-v2 plans). Beyond parity.py,
scorer-3's own `rule1` was run beside `check` on 124 inputs (32 stored dumps, 9 older gen-v1
dumps from /tmp, the 83 patch fixtures of all five rules): verdict, codes, numbers, provenance,
per-link rows and problem texts identical (texts say "judged" for "scored").

Differences on purpose, each a fix (no stored dump reaches them; each has a test in
`FixesOfScorer3` or `Findings`):

- A plate frame that is a reflection (CHECKLIST R1-40): scorer-3 passed it; sub-check e fails it.
- Modules and status but no link list: scorer-3 passed with 0 links; here `R1 no plan`.
- A link onto a module beyond the corpus arm joints: scorer-3 raised `KeyError`; here
  `R1 link not between consecutive modules` (beside `R1 modules do not match the arm joints`).
- The end link must sit on the last CORPUS arm joint's rotor (scorer-3: the last module) and
  its pad must stand on the rotor face (g; scorer-3 checked only the mount block).
