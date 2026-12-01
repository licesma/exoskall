# Rule 2: Matches the robot

## The rule, in the owner's words

"Matches the robot: every joint axis, the encoder zero and the gripper mount match the robot's
URDF." (Esteban, criteria v1, EXO-528: "Every joint axis, encoder zero and the end mount match
the URDF.")

## Decisions already taken (owner, 2026-12-01)

- The end link is judged here (2c), unless the version plans one that is refused or invalid:
  then rule 1 fails as well (scorer-3 also fails 2c for it). A version that plans no end link
  fails 2c, and the last joint then has no stop, so 2b fails for it too.
- The flange is one definition for every rule and version: `checker.common.flange.flange_link`
  (the corpus `flange_link`; null means the tip link).
- Plan level: the mount is judged on the plan's end link geometry; the Fusion path does not draw
  the end link yet (Codex EXO-596).

## Exact definition

Rule 2 PASSES when its three parts pass.

**2a, axes.** For every module i (in corpus order):
- it sits on the corpus joint `arm_joints[i]` (the dump's `joint` field);
- at home, its z axis is parallel to the URDF joint axis within AXIS_ANG_TOL_RAD and its origin
  lies on the URDF axis line within AXIS_POS_TOL_MM (sliding along the axis is free);
- its dumped `axis_sign` agrees with the sign measured from its frame;
- at FK_CHECK_POSES random poses (seed FK_CHECK_SEED, each joint uniform in
  `checker.common.joint_ranges.sweep_interval` of its URDF joint), the device's posed axes
  (its own product of exponentials, `arm.model.body_T`) stay on the robot's posed axes within
  FK_TOL_FACTOR times the home tolerances.

**2b, encoder zero.** Every joint has a physical zero reference: a stop on its rotor
(`checker.common.stops.stop_of`, measured placement) that engages the joint stop
(`checker.common.stops.engages`: at least STOP_ENGAGE_MIN_MM = 1.0 mm radially and axially) and
meets it at a known URDF angle (`stop_contacts` searched from 0, else from mid-range; no contact
because the blocks overlap inside the range fails). The sign used is the one MEASURED from the
module frame. An index notch on the planned END LINK of this joint (gen-v3 `end_link.index`,
scorer-3 at df7949b) is also a physical zero reference, with no stop needed (rule 3a still
fails a limited joint without a stop).

**2c, end mount.** With the robot flange F = the URDF frame of `flange_link` at q = 0:
- gen-v2 on (`end_link` in the dump): the end link is planned (not refused), sits on the LAST
  module's rotor, and has a mount block; F's origin lies on the block's top face plane within
  END_FACE_TOL_MM and inside its outline; the face's outward normal (module +z) is along the
  robot's tool direction (`checker.common.flange.tool_direction`) within END_MOUNT_TOL_RAD (a
  face turned back into the arm fails); a TOOL_PROBE_R_MM x TOOL_PROBE_MM cylinder from
  TOOL_PROBE_OFFSET_MM off the face along the tool direction meets no device part at home. The
  clocking about the axis is free (the face is blank in gen-v2). The planner's own claim
  (`end_mount`) is recorded, never trusted.
- legacy `end_mount` body record (no version writes one today; the audits planted it): a pad on
  the last rotor, its ribbon joining the pad (shared material, 0.5 mm), its flange frame on its
  material within END_MOUNT_MATERIAL_MM and within END_MOUNT_TOL_MM / END_MOUNT_TOL_RAD of F.
- neither: fails. A declared frame is not a mount.

## Tolerances

| Constant | Value | Why |
|---|---|---|
| AXIS_ANG_TOL_RAD | 1e-6 rad | numerical: the planner puts each module on its URDF axis exactly |
| AXIS_POS_TOL_MM | 1e-3 mm | numerical, same reason |
| FK_CHECK_POSES | 25 | random poses where a wrong chain would show (EXO-535) |
| FK_CHECK_SEED | 536 | scorer-3's seed, so its numbers are reproduced |
| FK_TOL_FACTOR | 10 | posing adds rounding through the chain |
| END_FACE_TOL_MM | 0.1 mm | the gripper is bolted to the face: a 0.1 mm stand-off or step is below print accuracy |
| END_MOUNT_TOL_RAD | 1e-3 rad | the face must point along the tool; a face turned back holds the tool inside its own block (Codex EXO-596) |
| TOOL_PROBE_R_MM | 20 mm | a tool needs room on its side of the face (Codex EXO-596) |
| TOOL_PROBE_MM | 20 mm | same |
| TOOL_PROBE_OFFSET_MM | 0.1 mm | the probe starts off the face so the face itself is not a hit |
| END_MOUNT_TOL_MM | 0.1 mm | legacy record: frame position against the robot flange |
| END_MOUNT_MATERIAL_MM | 1.0 mm | legacy record: the frame must be on material, not in the air |
| STOP_ENGAGE_MIN_MM (common.stops) | 1.0 mm | shared with rule 3: a block ending at r 20.5 misses the joint stop at r 21.05 (Codex EXO-516) |

## Failure reasons

The codes are the keys of `REASONS` in `check.py` (scorer-3's codes; the text names the
sub-case):
- `R2 no plan`
- `R2 axis off the URDF axis` (2a)
- `R2 encoder zero undefined (joint without a stop)` (2b)
- `R2 no end mount` (2c)

A builder who splits a code keeps `scorer3.py`'s CODE_MAP in step.

## Numbers reported

`axes_pass`, `encoder_pass`, `end_mount_pass`; `axes_worst_angle_rad`,
`axes_worst_off_line_mm` (home), `fk_worst_angle_rad`, `fk_worst_off_line_mm` (posed);
`end_mount_face_off_mm`, `end_mount_face_to_tool_direction_deg` (when an end link is judged).

## Information only (never the verdict)

- `pass_without_end_mount` (2a and 2b): what the arm would score were the end mount not judged
  (every gen-v0 and gen-v1 plan fails 2c by construction).
- Per module: angle, off-line distance, slide along the axis, axis sign; per joint: engagement,
  the zero reference; for the end link: the flange in the module frame, the tool direction, the
  flange's distance beyond the previous joint, the planner's claimed frame and its offset.
- The flange link and where it came from (`checker.common.flange.flange_source`).

## Not checked

- The flange bolt pattern, dowel pin and clocking against the robot's ISO 9409 flange (the
  corpus `flange_pattern`): gen-v3 dumps carry them (`end_link.mount` holes, pin, pattern,
  clocking_deg), scorer-3's 2c does not compare them (their rings are rule 5's).
- The real encoder offset: 2b asks for a physical reference, not a calibration.
- No CAD: the end link is a plan; the Fusion path does not draw it (Codex EXO-596).

## Inputs

`arm.model` (frames, measured axes, body_T, parts, end_link, end_attach), `arm.urdf`,
`arm.entry`, `arm.dump` (modules' joint and axis_sign, end_link, end_mount). Shared code:
checker.common.stops (stop_of, stop_engagement, stop_contacts, engages), flange (flange_link,
flange_source, tool_direction), joint_ranges (sweep_interval), model (envelope_hits, locate),
transforms (frame_along), geometry2d (point_in_poly), collision (Prim, Placed, gjk,
share_material), proxies (annulus_pieces), ribbon (ribbon_pieces), sampling (rng).

## Source in scorer-3 (port these here)

tools/score_arm.py at df7949b: `rule2` (line 1927), `FLANGE_NAMES` and the end mount constants
(2090), `end_mount_check` (2132), the 2c constants (2186 to 2191), `end_link_mount` (2220); the
rule 2 parts of `card_v1` (4171: `pass_without_end_mount`, the codes) and `rederive_rule1`
(1673). Already in common: stop_contacts, stop_of, stop_engagement, flange_source, flange_link,
tool_direction, frame_along, envelope_hits, `_share_material` (as share_material). Tests to
port: tools/test_score_arm.py `Base` (2a passes, 2b and 2c fail on gen-v0), `PlantedFaults`
axis and end mount tests, `CodexAudit.test_flange_pinned`, `FableAudit` encoder test,
`EndLink` (face on the flange, off it, refused, turned back).

## Parity with scorer-3

`scorer3.py`: verdict `rules.2.pass` of the v1 card; numbers from `rules.2.axes`, `encoder`,
`end_mount`; codes from the card's `reason_code_counts` (R2). Known differences: none expected.
