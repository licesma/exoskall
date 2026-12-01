# Rule 3: Reaches nothing the robot cannot

## The rule, in the owner's words

"Reaches nothing the robot cannot: mechanically, no joint can pass the robot's limit (the stops
guarantee it); in software, the recorder rejects poses where the robot would hit itself
(reported, not a mechanical requirement; links shaped differently from the robot's are expected
and encouraged)." (Esteban, criteria v1, EXO-528. His reason: a pose the robot cannot take causes
an error when moving from the exoskeleton to the robot. It comes before coverage.)

## Decisions already taken

- Rule 3's verdict is the MECHANICAL half (3a). The software half (3b) is reported, never a
  verdict (owner, 2026-11-30 and 2026-12-01).
- Limits come from the ORIGINAL URDF through the checker's own parser, never from the planner.
- A joint with finite limits is limited whatever its range: a +-360 deg UR joint or Sawyer's
  540 deg wrist needs a stop (Codex EXO-579: scorer-1 treated 360 deg or more as unlimited).
  A continuous joint (no limits) has no limit to pass.

## Exact definition

**3a (the verdict).** Rule 3 PASSES when every module's joint passes, from
`arm.stops()` (checker.common.stops.joint_stops: the measured stop of each joint):
- continuous in the URDF (no limits): passes, stop or not;
- finite limits [lower, upper] (deg): it needs a stop block on its rotor (`R3a no stop...`; the
  last joint is named), that engages (`row['engaged']`, both overlaps at least
  STOP_ENGAGE_MIN_MM: `R3a stop does not engage`), whose blocks leave a travel
  (`R3a stop travel undefined` when they overlap at every reference), and whose two contact
  angles both lie inside [lower, upper] within OVERTRAVEL_TOL_DEG
  (`R3a overtravel past a URDF limit`, with the degrees past each limit). The contacts are
  unwrapped angles measured by `checker.common.stops.joint_stops` from the first reference
  where the blocks do not overlap: the planner's stated stop window when it lies inside the URDF
  limits (gen-v3 places a capped joint's dead wedge off the midpoint; the window only picks the
  branch), else mid-range, else zero (scorer-3 at df7949b).
A plan without a model fails (`R3a no plan`).

**3b (information).** Of R3B_SAMPLES device configurations drawn (seed R3B_SEED) uniformly in
each joint's URDF interval narrowed to its stop interval (the stop interval itself for a joint of
360 deg or more), those free of device collisions (`checker.common.model.collides`), the share
the robot can also take without hitting itself (`arm.robot_collision()`: the robot's meshes when
given, else its URDF primitives; "not computed, needs robot meshes" otherwise, never a pass).

## Tolerances

| Constant | Value | Why |
|---|---|---|
| OVERTRAVEL_TOL_DEG | 1e-6 deg | numerical: the planner puts first contact exactly on the limit (YAM: 1e-13 deg, EXO-588) |
| STOP_ENGAGE_MIN_MM (common.stops) | 1.0 mm | shared with rule 2: a block ending at r 20.5 misses the joint stop at r 21.05 (Codex EXO-516); a 0.3 mm tall block rides over it (Fable C4) |
| R3B_SAMPLES | 1000 | 3b, information |
| R3B_SEED | 5353 | 3b, scorer-3's seed |
| STOP_TOL_DEG | 0.01 deg | information (criteria v0's full range) |
| HYPOTHETICAL_CAPS | 340, 350 deg | information: would a wider single-turn cap rescue the joint |

The module's single-turn cap, 330 deg, is `checker.common.module.CAP_DEG`; joint classes
(stop / over_cap / turns) are `checker.common.joint_ranges.urdf_class`.

## Failure reasons

The keys of `REASONS` in `check.py` (scorer-3's v1 codes): `R3a no plan`,
`R3a no stop: the device passes a URDF limit`,
`R3a no stop: the device passes a URDF limit (last joint)`, `R3a stop does not engage`,
`R3a stop travel undefined`, `R3a overtravel past a URDF limit`.

## Numbers reported

`joints_passing`, `joints_total`, `overtravel_deg` (per joint, None where undefined).

## Information only (never the verdict)

- 3b: the share of device poses the robot also reaches, the model used, up to 5 witness poses
  where the robot hits itself.
- Criteria v0's "full range with a stop at each limit": per joint its class (`urdf_class`), stop
  contacts, degrees of URDF range lost, the dead wedge (EXO-556: which URDF angles the stops
  exclude), whether it would pass at a 340 or 350 deg cap.

## Not checked

- The recorder itself: 3b estimates what a recorder check would reject; no recorder is run.
- A table or the environment: 3b is robot self-collision only.
- Multi-turn stops or turn counting for joints over 360 deg: no version plans them; such a joint
  fails 3a by having no stop.

## Inputs

`arm.stops()` (rows: joint, URDF limits, stop block, engagement, engaged, contacts, device
interval, device_free), `arm.urdf`, `arm.model` (3b: device collisions),
`arm.robot_collision()`. Shared code: checker.common.stops, joint_ranges (urdf_class,
CLASS_NAMES), model (collides), sampling (rng, uniform_vector), proxies (sector_pieces) and
geometry2d (point_in_poly, poly_boundary_dist) for the "stop block cut by the pad chord" check.

## Source in scorer-3 (port these here)

tools/score_arm.py at df7949b: `rule3` (line 2301; its measurement lines are now
checker.common.stops.joint_stops, the class, problems, coverage, dead wedge and hypothetical
caps are this rule's information), `rule3a` (3886), `rule3b` (4124), the constants at 3880 to
3882, the rule 3 part of `card_v1` (4171). Already in common: urdf_class, CLASS_NAMES,
stop_contacts, stop_of, stop_engagement, RobotModel, RobotMeshModel, robot_model,
`Workspace.collides` (as model.collides). Tests to port: tools/test_score_arm.py
`PlantedFaults` stop tests and `test_rule3a_overtravel_v1`, `CodexAudit.test_finite_limits_are_finite`,
`FableAudit` stop tests.

## Parity with scorer-3

`scorer3.py`: verdict `rules.3.pass` of the v1 card (= 3a); numbers from `rules.3.3a.joints`
and `rules.3.3b`; codes `rules.3.3a.codes`. 3b needs the same robot model as the stored run:
YAM was scored with its meshes (`--robot-meshes yam=/tmp/exo535_yam_meshes_dl`; parity.py reads
the mesh directory from the stored card). Known differences: none expected.
