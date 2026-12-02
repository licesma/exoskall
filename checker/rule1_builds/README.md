# Rule 1: Builds

## The rule, in the owner's words

"Builds: every link gets built." (Esteban, criteria v1, EXO-528: "Every link builds; no
refusal.")

## Decisions taken (owner, 2026-12-01)

- Plan level: "built" means planned and valid in the plan dump; no CAD is made (see
  `checker/README.md`, "Plan level").
- The generator is judged as shipped: a crash fails rule 1, and a plan that exists only because
  the adapter seeded the first module (gen-v0 `first_hint`, EXO-524) fails it too. Crash
  evidence is `status` and `solve.crashes`; the rescue is the `seed` record; the failure list
  is explanation only.
- Rule 1 does not judge a clock. It fails when the judged plan is not the one the generator
  returned as its result: the run was killed, or the dump is a candidate written while a run
  that died was searching. A complete plan from a run that ended on its own passes, its search
  stopped by the budget or not; the budget, the work units and the real CPU are information.
  Owner (EXO-644): "generation time is not a concern now": a plan that exceeds its planning
  budget does not fail rule 1; the budget, the clock it was counted on and the real CPU used are
  reported (`provenance.search`); a plan incomplete because the planner stopped (a link
  missing or refused, an interim dump, a dead process) still fails on that ground.
- A dump that does not show what it is cannot pass: a missing or different URDF hash, or the
  run records the adapter always writes (`seed`, `solve`) missing, is NOT CHECKED, never
  "native" and never "no plan".
- Nothing is placed by a label: a link without `frame_a` fails.
- A refused record fails rule 1 even beside a complete chain ("none refused").
- Plate and pad thickness are documented dimensions, judged here (rule 5 has no threshold).
- The end link is judged under rule 2 (its mount's pose, face, holes), except that a version
  that plans one must plan it built: not refused, on the last corpus joint's rotor, one body
  with its pad and mount, not through its own module. A version that plans none fails only
  rule 2c (and 2b and 3a for the last joint's missing stop).

## Exact definition

`check(arm)` in `check.py` runs these steps in this order; each finding is a named reason. The
verdict is FAIL on any failure; else NOT CHECKED when step 2 or 3 found the dump does not show
what it is (NOT_CHECKED_CODES); else PASS. A FAIL lists those not-checked reasons in
`not_checked`.

1. `dump_holds_a_plan`: status `complete` or `partial`, modules and a link list
   (`run_records.holds_a_plan`, the one definition) (`R1 no plan`).
2. `made_for_this_urdf`: the dump's `urdf_sha256` is the judged URDF's
   (`checker.common.arm` `urdf_identity`) (`R1 URDF not verified`, NOT CHECKED).
3. `run_records_present`: the `seed` and `solve` records exist, the seed record with both its
   fields (`run_records.SEED_FIELDS`: an emptied record says nothing, EXO-880)
   (`R1 run record missing`, NOT CHECKED).
4. `generator_ran_as_shipped`: no seed rescue, either field of the seed record
   (`R1 rescued by the adapter seed`); no crash, `status` crash or `solve.crashes`
   (`R1 crash`); the plan is the run's returned result: no kill recorded (`arm.timeout_s`)
   and no exit status other than 0 in the run record (`arm.returncode`, from
   `<arm>.run.json`; `run_records.died`), and the solve record says how the search ended
   (`stopped_by_budget` present: the adapters write it only after the search, every stored
   final dump has it) (`R1 plan not returned`).
5. `plan_records_valid`: every module frame, frame_a and plate frame a proper rotation, every
   axis sign +1 or -1, every module's own joint stop a block standing on its stator's
   material, outside the bearing seat, its angles compared modulo a turn and all agreeing,
   plain, and present on every module once one carries it
   (`checker.common.module.module_joint_stops`), every record readable
   (`LoadedArm.plan_problems()`), except problems another step owns (`owned_elsewhere`, by
   the problem's fields: a missing top-level field, or a missing frame_a, label, joint name or
   link end, OWNED_FIELDS) (`R1 plan record invalid`).
6. `documented_dimensions`: the module record agrees with the checker's own
   (`checker.common.module.module_differences`; no record fails)
   (`R1 module dimensions differ from the doc`); every planned pad is z 0 to `rotor_pad_t` and
   every plate z is `plate_z`, the end link's pad too, within DIMENSION_TOL_MM
   (`R1 part dimensions differ from the doc`).
7. `module_count_matches`: one module per CORPUS arm joint
   (`R1 modules do not match the arm joints`).
8. `no_link_refused`: no link record refused, one reason per record (`R1 link refused`).

Steps 9 to 12 measure the geometry and run when there is a model (`arm.model`); without one,
step 1, 2 or 5 has said why.

9. `links_on_consecutive_modules`: every planned link's pad sits on a module's rotor (its
   frame_a is that frame) and its plate under the next arm joint's stator, measured by
   `checker.common.model` (placement states; a label never places)
   (`R1 link not between consecutive modules`). A link the model could not place for a
   record problem is named by step 5 only.
10. `one_link_per_joint_pair`: every pair (i, i + 1) of corpus arm joints has exactly one link
    placed on it (`R1 link missing`, `R1 extra link`).
11. `each_link_one_body`: each link placed on a pair passes, one code each:
    - a. `centre_line_continuous`: segments meet within CONNECT_TOL_MM; every arc is the arc
      through its three points (`checker.common.ribbon.arc_defects`: declared end, centre,
      radius within CONNECT_TOL_MM; degenerate only when its points span more than
      CONNECT_TOL_MM) (`R1 centre line broken`);
    - b. `no_sharp_corner`: the tangent turns at most TANGENT_TOL_DEG from a segment to the
      next one that has a tangent (`ribbon.path_turns_deg`) (`R1 sharp corner`);
    - c. `section_as_swept`: the swept section (`ribbon.transported`) within SECTION_TOL_DEG of
      the planner's at both ends of every segment; a straight turns it only by a recorded roll
      (`R1 section not the one swept`);
    - d. `one_body`: the printed pieces after the cuts (pad, top, stop, ribbon, plate) are one
      body sharing CONNECT_OVERLAP_MM, every interface with material
      (`checker.common.material.one_connected_body`) (`R1 link not one connected body`);
    - e. `plate_seated`: the plate's mating face on the stator underside within
      PLATE_SEAT_TOL_MM at the three inserts (`R1 plate not seated`);
    - f. `clear_of_landing_module`: no part of the link in the module it lands on (stator,
      joint stop; the actuator only below the plate), at home, nothing exempt
      (`R1 link runs into its own module`);
    - g. `clear_of_its_rotor_module`: no part of the link in the module it turns on (stator,
      actuator, joint stop), at home, the pairs meant to touch excepted (its fused top in the
      module, its stop against the joint stop) (`R1 link runs into its own module`; EXO-845).
12. `planned_end_link_valid`: an end link the version plans is not refused
    (`R1 end link refused`); sits on the last corpus joint's rotor
    (`R1 link not between consecutive modules`); is one body with pad, stop and mount (d); does
    not run into the module it turns on, the pairs meant to touch excepted
    (`R1 link runs into its own module`). A mount printed as a second body (generator v5's
    cup, `checker.common.mount`, EXO-965): the end link is one body without it, the cup one
    body of its own (`R1 link not one connected body`) standing on its pad over a shared face
    of at least CONTACT_MIN_MM2 (`R1 second body not seated`); its record against what it draws
    is step 5's (`mount.cup_problems`: its radius and z the pieces', each screw over a pad
    insert of its thread and through its material, the inserts and the dowel in the pad).

Generator v5's stop supports (EXO-965): a block standing out past the stator's r 27 is carried
by its module record's `buttress`, past its pad's radius by the stop block's `pad_ear` (both
annular sectors on the block's centre, `checker.common.module.support_sector`): each must cover
the block's arc and overhang, start on its part's edge (within FLUSH_TOL_MM), the buttress on
the stator wall under the block's foot, the ear in the pad's z range; a block overhanging with
no support, a support under no overhang and a `lane_r_out` that is not the block's r_out are
step 5's (`R1 plan record invalid`). The ear is printed with its link: one body with the pad
(two roles cut from one outline, `material.ONE_OUTLINE_ROLES`, join where they touch) and an
interface the link must hold (d); the buttress is the stator's, tested in f and g with the
module's other parts. The block's root still stands on its part: its attachment is measured on
the pad alone (`common.stops.stop_attachment`).

Measurements: `link_body.py` (numbers, no tolerance); run records: `run_records.py`.

## Implementation choices and their effects

Rule 1's own (constants in `check.py`):

| Choice | Value | Effect |
|---|---|---|
| CONNECT_TOL_MM | 1e-3 mm | segments the planner joins share an end point exactly; a 1.1 um gap fails, 0.9 um passes; an arc whose declared end moves 0.6 um fails |
| degenerate arc | span over CONNECT_TOL_MM | a 0.0001 mm stored bend (mycobot_280 link_45, sawyer link_67) is a point and passes; an arc with pm on p1 fails |
| TANGENT_TOL_DEG | 0.5 deg | a kink is a bend of radius 0 (Fable B4); 0.55 deg fails, 0.45 passes; checked per joint, not per length (199 straights of 0.45 deg pass, Fable) |
| SECTION_TOL_DEG | 0.1 deg | the planner checked one section, the builder makes another (stored: 14.2 to 56.1 deg); compared at segment ends only |
| opposite normals | one section | a W x T section turned over is the same solid: every normal negated passes |
| recorded roll | believed for every version | gen-v0's builder cannot twist; no stored link records a roll |
| CONNECT_OVERLAP_MM | 1.0 mm (scorer-3 0.5) | a join must share 1 mm of material: Fable's 0.69 mm sliver fails, every stored join holds to 1.86 mm or more; a section thinner than 1 mm cannot join (rule 5's 52 x 1 fixture now fails here too) |
| PLATE_SEAT_TOL_MM | 0.1 mm | the plate is screwed to the inserts; a plate tilted 0.33 deg fails |
| DIMENSION_TOL_MM | MODULE_MATCH_TOL, 1e-3 mm | pad and plate z are the documented ones; a 1 mm plate, a pad below the face fail |
| landing test | at home, nothing exempt | a link and its landing module are one rigid body; the actuator counts only below the plate (the builder cuts the opening through the slab, EXO-595) |
| end link own module | the model's exempt pairs | its fused top and its stop against the joint stop are meant to touch |
| interim plan | no `solve.stopped_by_budget` | a provisional gen-v1 SO-101 dump of a stopped run fails |
| killed run | fails even if the dump looks final | owner; Codex had asked to pass a plan saved before a later kill |
| dead process | a returncode other than 0 in `<arm>.run.json` fails | the adapter exits 0 after every planner exception, so another status is a process that did not finish; no run record says nothing (EXO-761) |
| refusals | per record | a refused record beside a full chain fails; an empty pair is `missing` |
| OWNED_FIELDS | frame_a, label, joint, name, a, b | a missing top-level field, a missing frame_a, labels, joint names and link ends are judged by their own steps or not at all; selected on the problem's `kind`, `record` and `field` (checker.common.validate.Problem), never its sentence (the regex before EXO-762) |
| join width | `common.material.join_width_mm`, bisected to 0.01 mm | a link that is not one body says how thin its thinnest join is (Fable's sliver: 0.69 mm); a number, the verdict stays CONNECT_OVERLAP_MM's |

Shared (checker.common), on which rule 1's verdict depends:

| Choice | Value | Effect |
|---|---|---|
| placement, LOCATE_TOL_MM | 1e-3 mm, frame_a columns within dot 1 - 1e-9 | a pad off its frame by more is on no rotor |
| PLATE_AXIS_TOL_RAD | 1 deg in rad (common.validate PLACED_ON_TOL_RAD) | a plate tilted more is under no stator (stored plates lie within 2.04e-4 rad; the seat test sees smaller tilts); a frame_a is on a rotor within SAME_DIRECTION_TOL_RAD 1e-6 rad |
| ROTATION_TOL | 1e-6 | a frame scaled by 1 percent, sheared or reflected is invalid |
| MODULE_MATCH_TOL | 1e-3 | the module record's numbers; NaN, strings, bools never match |
| COLLISION_TOL_MM | 0.1 mm | landing and own-module overlaps shallower than this are not counted |
| one body joins | between roles: cores (erosion overlap / 2) overlap, or a stacked face over CONTACT_MIN_MM2 1 mm2 within FLUSH_TOL_MM 0.01 mm, the pad's face after its screw holes (counterbores r 3.1 on top, through holes r 1.6 below) and summed over every piece two groups share (`common.material.face_contact_mm2`, `components`); one role: touching within TOUCH_TOL_MM 0.01 mm | a stop under its pad joins by its face; a ribbon's core is eroded across the section and at its free ends only, so splitting a straight changes nothing; a mount over an empty counterbore fails, one face split across proxy pieces joins (R1-67, EXO-880) |
| what is cut | the pad's bore and chord, the plate's actuator opening, the ribbon over the bore | the opening cut through a ribbon in the slab, holes and counterbores are not modelled |
| proxies | straights in 40 mm boxes, arcs in 3 deg, stops in 10 deg sectors, pads in 15 deg, outlines simplified to 0.05 mm; GJK undecided after 80 steps counts as touching | approximations of the solids; no sampling anywhere in rule 1 |
| ARC_AGREE_MM, ARC_DEGENERATE_MM | 1e-6 mm, 1e-9 | an arc is drawn from its three points unless its declared c, r agree |
| supports (EXO-965) | a buttress and a pad ear drawn from their records, SUPPORT_AGREE_MM 1e-6 mm on the numbers they repeat | an overhang carried by nothing, a support off its part or narrower than its block, a lane that is not the block's radius fail step 5; no stored or gen-v4 plan has an overhang (their blocks end at r 27 and the pad's r 26) |
| second body (EXO-965) | a cup judged as its own body, seated by a shared face of 1 mm2 | generator v5 SO-101 and ViperX pass; lifted 1 mm a cup fails |

## Failure reasons

The codes are the keys of `REASONS` in `check.py`; `scorer3.CODE_MAP` maps them onto scorer-3's:
`R1 no plan`, `R1 URDF not verified`, `R1 run record missing`,
`R1 rescued by the adapter seed`, `R1 crash`, `R1 plan not returned`,
`R1 plan record invalid`, `R1 module dimensions differ from the doc`,
`R1 part dimensions differ from the doc`, `R1 modules do not match the arm joints`,
`R1 link refused`, `R1 link not between consecutive modules`, `R1 link missing`,
`R1 extra link`, `R1 centre line broken`, `R1 sharp corner`, `R1 section not the one swept`,
`R1 link not one connected body`, `R1 plate not seated`, `R1 link runs into its own module`,
`R1 end link refused`, `R1 second body not seated` (EXO-965). NOT_CHECKED_CODES are the two NOT CHECKED ones. Every reason carries its
numbers (measured value, tolerance) and, for a link, `record` (its index in the dump's link
list, END_RECORD for the end link).

## Numbers reported

`links_planned` (pairs of consecutive arm joints with exactly one link placed on them, valid or
not), `links_needed` (arm joints minus one), `end_link`: END_LINK_NONE ('none planned (rule
2c)'), END_LINK_NOT_MEASURED (no model), END_LINK_INVALID, END_LINK_VALID.

## Information only (never the verdict)

- `provenance` (`run_records.provenance`): 'native', 'rescued' or 'seed unknown' and the search
  state ('finished', 'stopped by budget', 'unknown'), interim, killed_at_s, the search record:
  combinations solved in full of the total, real CPU against the budget and by how much it went
  over (gen-v3 YAM: 3,946 s against 1,800), gen-v3's work units.
- `urdf_identity`; `links`: one row per link record (status, placement, modules 0-based, the
  codes it failed, a refusal's reason); `model_notes`.

## What a PASS does not cover

NOT_COVERED, in every result: no CAD and no print (the Fusion path does not draw the end link
yet, Codex EXO-596); proxies, not solids; the end link's mount pose and holes are rule 2's and
the budget is not judged. The planner's own claims (refusal list, plan status, coverage,
labels) are never read.

## Inputs

`arm.dump` (status, seed, solve, failures for messages, cpu_s, module, modules, links,
end_link), `arm.urdf_verified`, `arm.urdf_identity_why`, `arm.timeout_s`,
`arm.plan_problems()`, `arm.entry['arm_joints']`, `arm.model` (link_module, placement_of,
link_parts, module_parts, is_exempt, mod_names, frames, M, end_link, end_attach, notes).
Shared: checker.common.material (one_connected_body), ribbon (path_turns_deg, arc_defects,
transported), module (module_differences, DOC_MODULE), validate (finite), collision
(prims_overlap), dump (end_link).

## Source in scorer-3

tools/score_arm.py at df7949b: `provenance` (1508), `rule1` (1535), `end_link_problem` (1632),
`link_material` (1749), `connectivity` (1795), `own_module_hits` (1890). Ported tests:
tools/test_score_arm.py `Base`, `PlantedFaults` link tests, `CodexAudit` and `FableAudit` rule
1 tests, `OwnerRule1`.

## Tests

`tests/test_check.py`, 100 tests (about 36 s): one per CHECKLIST line (63 lines: the audits
R1-01 to R1-45, the checks of this rule R1-46 to R1-63, each reviewer's reproduction), valid
stored plans, every tolerance from both sides with the agreed values written out
(`ToleranceEdges`), each run record field alone, placement, the end link, numbers and
information. Mutations: the reviewers' 103 (Fable EXO-680, Codex EXO-645) ported to this code
are 90 (the rest moved to checker.common or removed by a decision); all 90 are caught
(`tests/fixtures/audit_scripts/builder_exo636/`).

## Parity with scorer-3

`python3 -I checker/parity.py --rules 1 --details`: 36 stored cards (gen-v0 28, Piper's being a
scorer failure; gen-v2 3; gen-v3 5): verdicts 36 the same, numbers the same, codes 35 the same.
The one difference, a fix: gen-v2 SO-101 now reads `R1 link refused` (the refused record) and
`R1 link missing` (its empty pair), where scorer-3 gave the pair one code.

Beside scorer-3's own `rule1` on 128 inputs (stored dumps, 9 older gen-v1 dumps, the patch
fixtures of all five rules): 3 verdicts differ, each a fix: a provisional gen-v1 SO-101 dump is
an interim candidate (`R1 plan not returned`); rule 5's pad of r 15 leaves link_23's stop block
(r 20 to 26) detached (not one body); rule 5's 52 x 1 mm section cannot share 1 mm of material.
Codes differ elsewhere only where one link fails several sub-checks (one code each now).

Differences from scorer-3 by design (each with a test): one code per sub-check; refusals per
record; connectivity after the cuts with every printed piece (EXO-653) and a 1.0 mm join;
corners through zero-length segments and arcs from their three points; frames validated (a
reflected plate fails); no frame_a fails; a missing or different URDF hash or run record is
NOT CHECKED; crashes from status and solve only; a killed or interim plan fails, the budget is
information; pad and plate thickness; the end link as one body on the last corpus joint, clear
of its own module, its overhang not judged; a link list missing is no plan; a module beyond
the arm joints is reported (scorer-3 raised KeyError).
