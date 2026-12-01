# Rule 3: Reaches nothing the robot cannot

## The rule, in the owner's words

"Reaches nothing the robot cannot: mechanically, no joint can pass the robot's limit (the stops
guarantee it); in software, the recorder rejects poses where the robot would hit itself
(reported, not a mechanical requirement; links shaped differently from the robot's are expected
and encouraged)." (Esteban, criteria v1, EXO-528.) And (EXO-567): "Most importantly the
exoskeleton should not have a position the robot cannot reach, because that can cause an error
when moving from the exoskeleton to the robot." It comes before coverage.

## Decisions taken

- Rule 3's verdict is the MECHANICAL half (3a). The software half (3b) is reported, never a
  verdict: a device pose the robot cannot take because its own links collide is expected (the
  recorder filters it), so 3b never fails an arm (owner, 2026-11-30 and 2026-12-01).
- Limits come from the ORIGINAL URDF through the checker's own parser, never from the planner.
- A joint with finite limits is limited whatever its range: a +-360 deg UR joint or Sawyer's
  540 deg wrist needs a stop (Codex EXO-579: scorer-1 treated 360 deg or more as unlimited). A
  continuous joint (no limits) has no limit to pass.
- A capped joint (range over the module's 330 deg, `checker.common.module.CAP_DEG`) whose
  stops lie inside its limits passes: it loses range (rule 4's business), it reaches nothing
  the robot cannot.

## The rule as code

`check(arm)` in check.py. For every joint, in module order, `joint_fault` returns the first
failure of these sub-checks, or None:

| sub-check | catches | reason |
|---|---|---|
| `is_continuous` | a joint with no URDF limits: nothing to pass, it holds | |
| `no_stop` | no stop block on the joint's rotor | `R3a no stop: the device passes a URDF limit` (the last joint with nothing on its rotor: `R3a no stop: the device passes a URDF limit (last joint)`) |
| `stop_does_not_engage` | the blocks overlap less than STOP_ENGAGE_MIN_MM radially or axially | `R3a stop does not engage` |
| `no_travel` | the blocks overlap at every reference: no contact angles | `R3a stop travel undefined` |
| `past_a_limit` | a contact beyond a limit by more than OVERTRAVEL_TOL_DEG | `R3a overtravel past a URDF limit` |

Rule 3 PASSES when every joint holds. Then, reported only: `robot_also_reaches` (3b) and
`joint_information` (per joint: class, range lost, dead wedge). A plan without a model fails
first (`no_plan`).

## Exact definition

**3a (the verdict).** The stops are the shared measurement `arm.stops()`
(checker.common.stops.joint_stops, one row per module): the link stop block on the module's
rotor, found by measured geometry (`stop_of`: the planned link or end link whose pad sits on
that rotor, else a refused link labelled for it); its engagement with the checker's own joint
stop (15 deg sector, r 21.05 to 27, z -4 to -0.4, checker.common.module; the dump's module
record is never read); and the two contact angles, in UNWRAPPED URDF degrees, where the link
stop meets the joint stop going down and up from a reference angle: the planner's stated stop
window midpoint when the window lies inside the URDF limits (gen-v3 places a capped joint's
dead wedge off the midpoint; the window only picks the turn, the contacts are measured), else
the URDF mid-range, else zero; the first reference at which the blocks do not overlap.

A joint with URDF limits [lower, upper] (deg, `math.degrees` of the URDF values) holds when:
it has a stop block; the block engages (radial and axial overlap both at least
STOP_ENGAGE_MIN_MM = 1.0 mm, `checker.common.stops.engages`); the contacts [down, up] are
defined; and `max(0, lower - down) <= OVERTRAVEL_TOL_DEG` and `max(0, up - upper) <=
OVERTRAVEL_TOL_DEG`. A continuous joint holds whatever its stop.

**3b (information).** R3B_SAMPLES device configurations drawn from the seeded stream R3B_SEED
(checker.common.sampling), each joint uniformly in its URDF interval (-180 to 180 for a
continuous joint) narrowed to its stop travel (the travel itself for a joint of 360 deg or
more; the URDF interval when the joint has no stop). Of those free of the device's own
collisions (checker.common.model.collides), the share the robot also takes without hitting
itself (`arm.robot_collision()`: the robot's meshes when the arm is loaded with a mesh
directory, else the URDF's primitive collision geometry, else "not computed, needs robot
meshes", never a pass), with up to R3B_WITNESSES poses where it does not.

YAM's meshes are vendored in `checker/common/robot_models/yam/` (I2RT, MIT; SOURCE.md):

    python3 -I checker/run.py --dump D --robot-meshes yam=checker/common/robot_models/yam

## Constants

| Constant | Value | Why |
|---|---|---|
| OVERTRAVEL_TOL_DEG | 1e-6 deg | numerical only. The planner puts first contact exactly on the limit; the largest rounding on the stored dumps is 8.5e-14 deg (gen-v0 Gen3 joint_4). 1e-6 deg is 4e-7 mm of arc at the stop's radius (r about 24 mm): nothing physical, so any planned overtravel fails (Fable's 0.009 deg does, R3-03) |
| STOP_ENGAGE_MIN_MM (common.stops) | 1.0 mm | shared with rule 2: a block ending at r 20.5 misses the joint stop at r 21.05 (Codex EXO-516); a 0.3 mm tall block rides over it (Fable C4) |
| R3B_SAMPLES | 1000 | 3b, information: scorer-3's count, so the shares compare; tests pass fewer (`check(arm, r3b_samples=n)`) |
| R3B_SEED | 5353 | 3b: scorer-3's seed (checker.common.sampling.SCORER3_SEEDS 'robot_self_collision') |
| R3B_WITNESSES | 5 | 3b: poses kept where the robot hits itself (scorer-3's count) |
| PAD_EDGE_TOL_MM | 1e-3 mm | information: a stop block corner this close to the pad outline is on it (scorer-3's inline value for "stop block cut by the pad chord") |

Not here: criteria v0's STOP_TOL_DEG (0.01 deg, "the stop is AT the limit") and
HYPOTHETICAL_CAPS (340, 350 deg, "would a wider cap give the full range"). Both judge criteria
v0's "full range with a stop at each limit", which v1 dropped; a capped joint passes 3a whatever
the cap, and the range it loses is reported (`urdf_range_lost_deg`). The planner window
tolerance (0.01 deg) is `checker.common.stops.WINDOW_TOL_DEG`.

## Failure reasons

The keys of `REASONS` in check.py (scorer-3's v1 codes, unchanged), each with its constant:

| constant | code | numbers |
|---|---|---|
| NO_PLAN | `R3a no plan` | (the sentence says why: no geometry, or a plan for another URDF) |
| NO_STOP | `R3a no stop: the device passes a URDF limit` | urdf_lower_deg, urdf_upper_deg |
| NO_STOP_LAST | `R3a no stop: the device passes a URDF limit (last joint)` | the same; the last joint with nothing on its rotor (no end link) |
| NOT_ENGAGED | `R3a stop does not engage` | radial_mm, axial_mm, need_mm and the limits |
| NO_TRAVEL | `R3a stop travel undefined` | measured_from_deg (the last reference tried) and the limits |
| OVERTRAVEL | `R3a overtravel past a URDF limit` | contact_lower_deg, contact_upper_deg, past_lower_deg, past_upper_deg, tolerance_deg and the limits |

One reason per failing joint; its sentence names the module and joint and says why (no stop:
nothing on the rotor, a refused carrier, or a link without a stop block).

## Numbers reported

`joints_passing`, `joints_total`, `overtravel_deg` (per joint: 0.0 for a continuous joint,
past lower plus past upper when an engaging stop leaves a travel, else None),
`robot_also_reaches_share` (3b; None when not computed or no device pose is free).

## Information only (never the verdict)

`information['joints']`, per joint: the 3a outcome (`passes`, `code`, `overtravel_deg`), the
URDF class (`class`, `class_name`: within the 330 deg cap; over the cap and under 360; 360 deg
or more, or continuous: checker.common.joint_ranges.urdf_class), `urdf_limits_deg`,
`urdf_range_deg`, the stop (`carrier`, `carrier_status`, `engagement_mm`, `engaged`,
`contacts_deg`, `contacts_measured_from_deg`, `planner_window_deg`, `planner_window_matches`),
the range lost (`travel_deg`, `urdf_angles_lost_deg`: the URDF angles outside the travel,
`urdf_range_lost_deg`: their total; 0 for a joint that turns freely), the dead wedge (EXO-556:
`dead_wedge_deg`, the arc the two blocks occupy from the upper contact round to the lower one,
and `dead_wedge_centre_deg`, wrapped to [-180, 180)), and `stop_block_cut_by_pad_chord`.
`information['3b']`: computed or why not, the model, samples, seed, the sampling box, device
collision free, robot also free, the share, the witnesses.

## What a PASS does not cover

`NOT_COVERED`, on every result's `not_checked`, plus one line for 3b:
- the plan, not a print: the planner puts first contact exactly on the limit, so a printed
  block 0.1 mm off at r 24 mm lets the joint pass it by about 0.24 deg (no margin is asked);
- the turn the recorder reads: contacts are measured on the turn of the shared reference; that
  the encoder is read on that turn is rule 2's encoder zero. A FAIL may over-call here: an arc
  that fits inside the limits on another turn (a +-360 deg joint whose dead wedge sits on its
  mid-range with no planner window; a planner window inside the limits that is not the stops'
  own) fails as `R3a stop travel undefined` or as overtravel on the stated turn (R3-19 tests);
- a stop block cut by the pad chord: the contacts are measured on the whole block (reported);
- multi-turn stops or turn counting: a joint of 360 deg or more needs a single-turn stop;
- 3b: a sample of device poses, the robot's self-collision only (no table, no environment), no
  recorder run; or "not computed" without a robot collision model.

## Inputs

`arm.stops()`, `arm.urdf`, `arm.model` (3b device collisions, the pad outline),
`arm.robot_collision()`, `arm.urdf_mismatch`. Shared code: checker.common.stops (rows,
STOP_ENGAGE_MIN_MM, stop_of), joint_ranges (urdf_class, CLASS_NAMES), model (collides),
sampling (rng, uniform_vector), proxies (sector_pieces), geometry2d (point_in_poly,
poly_boundary_dist), transforms (wrap180), robot_models (the vendored meshes, tests).

## Parity with scorer-3

`python3 -I checker/parity.py --rules 3 --details` on every stored scorer-3 card pair
(2026-12-01): 31 arms compared (gen-v0 28, Piper's stored card is a scorer failure; gen-v2 3).
Verdicts: 31 the same. Numbers: 31 the same (joints passing and total, overtravel per joint,
and the 3b share where computed: Sawyer 0.93617 by URDF primitives, YAM gen-v0 0.95660 and
gen-v2 0.95507 by meshes). Codes: 19 the same, 12 differ, all for one reason, a fix:

- abb_irb120, arx_l5, dobot_cr5, doosan_m1013, fanuc_lrmate200id, koch_v11, lite6, sawyer,
  ur10e, ur5e, xarm6, xarm7: the last joint has nothing on its rotor (gen-v0 plans no end
  link) and a URDF range of 360 deg or more (+-360; Sawyer 540, ABB 800, ARX 1146, Koch 360 deg).
  The checker says `R3a no stop: the device passes a URDF limit (last joint)`; scorer-3 said
  the plain `R3a no stop: the device passes a URDF limit`, because its rule3a took "(last
  joint)" from the criteria v0 problem text, which its class logic wrote only for joints under
  360 deg. Same verdict, same joint; the checker names the last joint by what is on its rotor,
  whatever its range.

3b with the vendored meshes (`checker/common/robot_models/yam`, byte for byte the files of the
stored runs' /tmp/exo535_yam_meshes_dl) gives the stored shares and witnesses exactly
(checked 2026-12-01; parity.py itself reads the mesh directory from the stored card).

## Source in scorer-3

tools/score_arm.py at df7949b: `rule3a` (3886) is `joint_fault` and its sub-checks; `rule3b`
(4124) is `robot_also_reaches` and `sample_interval`; the information of `rule3` (2301: class,
range lost, dead wedge, the pad chord) is `joint_information`; its measurement lines are
checker.common.stops.joint_stops. Not ported: rule3's criteria v0 problems and
`would_pass_at_cap` (see Constants), `drawn_pose_outside_range`.

## Tests

`tests/test_check.py`: one test per CHECKLIST line (test_R3_NN_...), planted faults asserted by
reason code and valid arms; 3b sampled small. `checker/common/robot_models/tests/`: the
vendored files against SOURCE.md.
