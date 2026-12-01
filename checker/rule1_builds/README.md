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

Rule 1 PASSES when every one of these holds; each failed item is a named reason.

1. The dump holds a plan for this URDF: status `complete` or `partial` with modules
   (`R1 no plan`), and its `urdf_sha256` is the judged URDF's (`R1 plan made for another URDF`;
   `arm.urdf_mismatch`, `arm.model` is None).
2. The unmodified generator ran: no crash record outside the first-module seed, status not
   `crash` (`R1 crash`); no adapter seed rescue, read from the dump's `seed` record, never from
   the failure list (`R1 crash: first-joint seed (first_hint, EXO-524)`); not killed at the hard
   limit (`R1 timeout`, `arm.timeout_s`).
3. The module the plan was made for is the documented module:
   `checker.common.module.module_differences(dump['module'])` is empty
   (`R1 module dimensions differ from the doc`). A dump without a module record fails too.
4. One module per corpus arm joint (`R1 modules do not match the arm joints`).
5. Every pair of consecutive modules (i, i + 1) is joined by exactly one planned link. Links are
   placed by MEASURED geometry (`arm.model.link_module(L)`: pad on the rotor whose frame its
   frame_a is, plate under the stator whose origin and axis its plate frame is); the labels a, b
   are not read. Missing: `R1 link refused` when a link was refused, else `R1 link missing`;
   two or more: `R1 extra link`; a link on no rotor, no stator or non-consecutive modules:
   `R1 link not between consecutive modules`.
6. Each planned link is one connected body reaching both its interfaces
   (`R1 link not one connected body`, the text names which):
   - its centre line is continuous: consecutive segments meet within CONNECT_TOL_MM, every arc
     point lies on its radius within CONNECT_TOL_MM;
   - no sharp corner: the tangent turns at most TANGENT_TOL_DEG where segments meet;
   - the swept section (checker.common.ribbon.transported) stands within SECTION_TOL_DEG of the
     planner's own section at every segment end, and a straight's section turns only by a
     recorded roll;
   - pad, ribbon and plate share material: pieces overlap by at least CONNECT_OVERLAP_MM so
     that pad and plate are one component;
   - the plate's mating face lies on the stator underside within PLATE_SEAT_TOL_MM at the three
     inserts; the rotor pad's underside is on the rotor face (z 0 within CONNECT_TOL_MM);
   - the link does not run into the module it lands on: every part of the link against that
     module's stator and joint stop, and every part but the plate against the actuator where it
     stands below the plate, at home, with no exemption.
7. An end link, when the version plans one: not refused (`R1 end link refused`); on the last
   module's rotor (`R1 link not between consecutive modules`); its mount block stands on its pad
   (mount z starts at the pad top within CONNECT_TOL_MM and every mount vertex is within the pad
   radius: `R1 link not one connected body`).

## Tolerances

| Constant | Value | Why |
|---|---|---|
| CONNECT_TOL_MM | 1e-3 mm | numerical: segments the planner joins share an end point exactly; arcs are exact |
| TANGENT_TOL_DEG | 0.5 deg | the builder sweeps a section along a path; a kink is a bend of radius 0 (Fable B4) |
| SECTION_TOL_DEG | 0.1 deg | the planner checked one section, the builder makes another (Fable: 6 links, 14.2 to 56.1 deg) |
| CONNECT_OVERLAP_MM | 0.5 mm | proxies touching at a face are not one body; half a millimetre of shared material is |
| PLATE_SEAT_TOL_MM | 0.1 mm | the plate is screwed to the inserts; a gap or overlap above this is a misplaced plate |

Placement of a link on a module uses `checker.common.model.LOCATE_TOL_MM` (1e-3 mm) and
`PLATE_AXIS_TOL_DEG` (1 deg): shared, in common.

## Failure reasons

The codes are the keys of `REASONS` in `check.py` (the same codes as scorer-3):
`R1 no plan`, `R1 plan made for another URDF`, `R1 crash`,
`R1 crash: first-joint seed (first_hint, EXO-524)`, `R1 timeout`,
`R1 module dimensions differ from the doc`, `R1 modules do not match the arm joints`,
`R1 link refused`, `R1 link missing`, `R1 extra link`,
`R1 link not between consecutive modules`, `R1 link not one connected body`,
`R1 end link refused`.

## Numbers reported

`links_planned` (pairs of consecutive modules joined by exactly one valid placement),
`links_needed` (arm joints minus one), `end_link` ('none planned (rule 2c)', 'invalid',
'planned and valid').

## Information only (never the verdict)

- Provenance: native or rescued by the adapter's seed; search finished or stopped by the
  budget; sign combinations solved in full of the total; CPU seconds and budget; whether the
  plan counts in the headline (scorer-3 `provenance`).
- Per link: its measured modules and the problems found.
- Model notes (a link placed by its label in an old dump, a plate whose opening could not be
  cut).

## Not checked

- No CAD and no print: a link "builds" when its planned geometry is one connected body on its
  two modules. The Fusion path does not draw the end link yet (Codex EXO-596).
- Proxies, not solids: fillets, labels, counterbores are not modelled (checker README).
- The planner's own claims (failure list, `planner_reported`, labels a / b, `attach`) are never
  read for the verdict.

## Inputs

`arm.dump` (status, seed, solve, failures only to name a crash message, module, modules, links,
end_link), `arm.urdf_mismatch`, `arm.timeout_s`, `arm.entry['arm_joints']`, `arm.model`
(link placement, link parts, `M` dimensions, frames). Shared code: checker.common.module
(module_differences), model (Model.locate, link_module, link_parts, _part_hit), ribbon
(transported, seg_tangent, ribbon_pieces), proxies (annulus_pieces, Part), geometry2d
(simplify_ring, ensure_ccw, clip_halfplane, convex_pieces), collision (Prim, share_material
with CONNECT_OVERLAP_MM).

## Source in scorer-3 (port these here)

tools/score_arm.py at df7949b: `provenance` (line 1508), `rule1` (1535), `RULE1_TEXT` (1622),
`end_link_problem` (1632), `link_material` (1749), `connectivity` (1795), `own_module_hits`
(1890); the rule 1 part of `rederive_rule1` (1673) and of `score` (4291). Already in common:
`_share_material` (as collision.share_material, the overlap a parameter), `seg_tangent`,
`check_module_dims` (as module.module_differences), the urdf_sha256 test (checker.common.arm). Tests to port: tools/test_score_arm.py
(`Base`, `PlantedFaults` link tests, `CodexAudit` and `FableAudit` rule 1 tests, `OwnerRule1`).

## Parity with scorer-3

`scorer3.py` maps the result onto a stored card: verdict `rules.1.pass` of the criteria v1
card, numbers `links_planned`, `links_needed`, `end_link`, codes `rules.1.codes`. Known
differences: none expected.
