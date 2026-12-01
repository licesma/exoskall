# Rule 2: Matches the robot

## The rule, in the owner's words

"Matches the robot: every joint axis, the encoder zero and the gripper mount match the robot's
URDF." (Esteban, criteria v1, EXO-528: "Every joint axis, encoder zero and the end mount match
the URDF.")

## Decisions already taken (owner, 2026-12-01)

- 2a: every module's signed axis line coincides with the URDF joint axis, by the checker's own
  forward kinematics, at home and at sampled poses; a slide along the axis is legal; a flipped
  sign must agree with the declared encoder direction.
- 2b: every joint has a PHYSICAL zero reference: a stop that engages its partner (measured from
  geometry, not read from a declaration) or an index notch on the planned part for a joint with
  no stop. A stop record that does not engage does not count. That the link goes on the rotor
  in four positions 90 deg apart is information: the zero is confirmed on the built arm.
- 2c: a real body on the last joint's rotor (not a declared frame) whose mount face is at the
  robot's tool flange (corpus `flange_link`, the tip link where it is null; one definition for
  robot and device and every generator version): position, orientation, the face pointing out
  of the arm along the tool, the tool side free; where the plan drills holes and a pin for a
  corpus `flange_pattern`, they are at the pattern's places.
- A version that plans no end link fails 2c (and 2b on the last joint) here. A planned end link
  that is refused fails 2c here and rule 1 by its own check.
- A dump whose module dimensions disagree with the checker's constants fails.
- Plan level: the end link is judged as planned; the Fusion path does not draw it (Codex
  EXO-596).

## Exact definition

`check(arm)` in `check.py` reads as the rule:

```
check(arm)                     no plan geometry for this URDF: FAIL, R2 no plan
  documented_module(arm)       the plan was made for the documented module
  axes(arm)               2a   every module turns about its URDF joint's axis
  encoder_zero(arm)       2b   every joint has a physical zero reference
  gripper_mount(arm)      2c   a real body on the last rotor holds the robot's tool flange
```

Each part returns a `Finding` (its failures, what it could not judge, numbers, information).
The rule FAILS when a part fails; it is NOT CHECKED when none fails and a part could not be
judged; otherwise it PASSES.

**Documented module.** `checker.common.module.module_differences(dump['module'])` is empty: the
stops, pad and rotor face measured here are those of `.knuth/docs/exo-joint.md`.

**2a, axes.** For every corpus joint i (`arm_joints[i]`):
- module i exists and its `joint` is that joint (no module without a joint);
- the URDF joint turns (TURNING_JOINTS: revolute or continuous);
- at home, the module's z axis is parallel to the URDF joint axis within AXIS_ANG_TOL_RAD and
  its origin lies on the joint's axis line within AXIS_POS_TOL_MM; the slide along the axis is
  free and reported;
- its declared `axis_sign` (the encoder direction) is the sign measured from its frame (+1 when
  module z points along the URDF axis);
- at FK_CHECK_POSES random poses (seed FK_CHECK_SEED, each joint uniform in
  `checker.common.joint_ranges.sweep_interval` of its URDF joint), the device's axes posed by its
  own product of exponentials (`arm.model.body_T`) stay on the robot's posed by the URDF within
  FK_TOL_FACTOR times the home tolerances.

**2b, encoder zero.** For every module, from the shared stop rows (`arm.stops()`,
`checker.common.stops.joint_stops`, the same rows rule 3 reads):
- with a stop on its rotor (the link or end link whose pad is MEASURED on that rotor): the stop
  engages the joint stop (both overlaps at least `checker.common.stops.STOP_ENGAGE_MIN_MM`, 1.0
  mm, radially and axially) and the two blocks meet at a URDF angle (stop contacts exist from
  the planner's window, the mid-range or zero; blocks that overlap at every reference never
  meet). The zero reference is that contact;
- without a stop: the planned part on its rotor carries an index notch (gen-v3 `index`); the
  owner's "the planned part": an end link or a link.
The rows turn the link stop by the declared sign; 2a fails a declared sign that is not the
measured one, so a PASS never rests on a wrong sign (CHECKLIST R2-14).

**2c, gripper mount.** With F the robot's flange at home (`checker.common.flange.flange_link`;
the corpus `flange_from_tip` gives the same frame on all 29 arms, tested):
- the plan has an end link (`end_link`), planned, whose pad is measured on the LAST module's
  rotor, with a mount block (`mount.pieces_xy`). `end_mount` is the planner's claim (a claim
  field, `checker.common.dump.CLAIM_FIELDS`): recorded, never judged; a declared frame is not a
  mount;
- position: F's origin lies on the block's top face plane (z = max of `mount.z` in the module
  frame) within FLANGE_ON_FACE_TOL_MM, and inside its outline (`outline_xy`, else the pieces);
- orientation: the face's outward normal (module +z) is along the robot's tool direction
  (`checker.common.flange.tool_direction`: from the previous joint out to the flange along the
  last axis) within FACE_ALONG_TOOL_TOL_RAD; a face turned back into the arm fails;
- tool side: a TOOL_PROBE_R_MM x TOOL_PROBE_MM cylinder from F along the tool direction,
  starting TOOL_PROBE_OFFSET_MM off the face, meets no device part at home;
- flange pattern: where the plan drills holes or a pin (gen-v3 `mount.holes`, `mount.pin`) and
  the corpus names a `flange_pattern`, each of the pattern's threaded holes has a drilled hole
  within FLANGE_PATTERN_TOL_MM of its place, as many holes as the pattern, and the dowel pin
  hole within FLANGE_PATTERN_TOL_MM of its place. The places (`iso9409.py`): the pitch circle
  round F's origin on the face, the pin on the flange's ISO x axis, the holes 180 / n deg off it
  and 360 / n apart. The flange's ISO x axis: of F's axes, the one most nearly along the tool is
  the tool axis, the next in cyclic order is x (z then x, x then y, y then z); on the UR arms
  this is their `tool0` x (tested). A blank face is not judged on its clocking (stated);
  holes where the corpus names no pattern are information.

## Tolerances and constants

| Constant | Value | Why |
|---|---|---|
| AXIS_ANG_TOL_RAD | 1e-6 rad | numerical: the planner places each module on its URDF axis by forward kinematics in double precision (stored plans: at most 2.1e-8 rad, the acos floor); 1e-6 rad moves a point 1 m out by 1 micrometre |
| AXIS_POS_TOL_MM | 1e-3 mm | numerical, same reason (stored plans: at most 8e-14 mm); 1 micrometre is far under print accuracy, so anything over it is a planner or dump error, not rounding (R2-02: 0.0009 mm passes) |
| FK_CHECK_POSES | 25 | random poses where a wrong chain (joint order, a joint off the chain) would show; with the home axes on the URDF's, the posed check confirms the device's own kinematics (scorer-3, EXO-535) |
| FK_CHECK_SEED | 536 | scorer-3's seed (`checker.common.sampling.SCORER3_SEEDS['axes_fk_poses']`), so its numbers reproduce |
| FK_TOL_FACTOR | 10 | posing chains up to seven transforms: rounding grows (stored plans: 3e-8 rad, 4e-13 mm) |
| TURNING_JOINTS | revolute, continuous | the module turns: a prismatic joint has no module that matches it |
| FLANGE_ON_FACE_TOL_MM | 0.1 mm | the gripper is bolted to the face: a 0.1 mm stand-off or step is under print accuracy (scorer-3 END_FACE_TOL_MM) |
| FACE_ALONG_TOOL_TOL_RAD | 1e-3 rad | the face must point along the tool; 1e-3 rad tilts a 100 mm gripper by 0.1 mm at its tip, the face tolerance; a face turned back holds the tool inside its own block (Codex EXO-596; scorer-3 END_MOUNT_TOL_RAD) |
| TOOL_PROBE_R_MM | 20 mm | a tool needs room on its side of the face; scorer-3's size (Codex EXO-596), enough to catch a face turned back into its own block (R2-23) |
| TOOL_PROBE_MM | 20 mm | same, 20 mm out of the face |
| TOOL_PROBE_OFFSET_MM | 0.1 mm | the probe starts off the face so the face itself is not a hit |
| FLANGE_PATTERN_TOL_MM | 0.1 mm | the plan places holes exactly; 0.1 mm is the face tolerance, under the clearance of an M6 bolt; a pin moved to clear a rotor screw (22.5 deg, 9.8 mm on a 50 mm circle) is far over it |
| NOT_COVERED | sentences | what every PASS leaves out (see Not checked) |
| FOUR_POSITIONS | sentence | the information line of 2b (exo-joint.md, EXO-370) |
| STOP_ENGAGE_MIN_MM (common.stops) | 1.0 mm | shared with rule 3: a block ending at r 20.5 misses the joint stop at r 21.05 (Codex EXO-516) |
| TOOL_DIRECTION_MIN_MM (common.flange) | 1.0 mm | the flange must lie this far along the last axis from the previous joint for the tool direction to be read |
| ISO9409_1_SIZES (iso9409.py) | 50: 4 x M6, pin 6 mm | the one size the corpus names (UR e-Series 50-4-M6; Franka, KUKA iiwa A50); another size is reported as unknown, not guessed |

## Failure reasons

The codes are the keys of `REASONS` in `check.py`; `scorer3.py`'s CODE_MAP names the scorer-3
code each one was counted under.
- `R2 no plan`: no plan geometry, or a plan made for another URDF.
- `R2 module is not the documented module`: the dump's module record differs (field count).
- 2a: `R2a module not on its corpus joint`, `R2a joint does not turn`,
  `R2a axis not parallel to the URDF axis` (angle_rad, tol_rad),
  `R2a axis off the URDF axis line` (off_line_mm, tol_mm), `R2a axis sign against the frame`,
  `R2a posed axes leave the robot's` (angle_rad, off_line_mm, tol_rad, tol_mm).
- 2b, one per joint: `R2b no zero reference`, `R2b stop does not engage` (radial_mm,
  axial_mm, need_mm), `R2b stop has no contact angle`.
- 2c: `R2c no end link`, `R2c end link refused`, `R2c end link not on the last rotor`,
  `R2c no mount block`, `R2c flange off the mount face` (off_mm, tol_mm),
  `R2c flange outside the mount face` (off_axis_mm), `R2c mount face not along the tool`
  (angle_deg, tol_deg), `R2c tool side not free` (parts), `R2c flange holes not at the pattern`
  (holes, need, worst_off_mm, tol_mm), `R2c dowel pin not at the pattern` (off_mm, tol_mm).
- Not judged (verdict NOT CHECKED unless another part fails): `R2c tool direction unknown`
  (OpenMANIPULATOR-X: its flange lies in the previous joint's plane),
  `R2c flange pattern unknown` (a corpus pattern of a size not in ISO9409_1_SIZES).

## Numbers reported

`documented_module_pass`, `axes_pass`, `encoder_zero_pass`, `gripper_mount_pass`;
`axes_worst_angle_rad`, `axes_worst_off_line_mm` (home), `fk_poses`, `fk_worst_angle_rad`,
`fk_worst_off_line_mm` (posed); `joints_with_zero_reference` of `joints`; when an end link is
judged `mount_face_off_mm` (flange above the face: positive) and `mount_face_to_tool_deg`;
when the plan drills a pattern `flange_hole_worst_off_mm` and `dowel_pin_off_mm` (None:
missing).

## Information only (never the verdict)

- `pass_without_gripper_mount`: the module, 2a and 2b pass (every gen-v0 and gen-v1 plan fails
  2c by construction).
- 2a per module: angle, off-line distance, slide along the axis, measured sign.
- 2b per joint: the zero reference (the stop contact angle, or the index notch) or why there is
  none, the engagement, the sign used; `four_rotor_positions`: the link goes on the rotor in any
  of four positions 90 deg apart, so the zero must also be confirmed on the built arm.
- 2c: the flange link and where it came from (`flange_source`); the flange in the module frame,
  its distance off the last axis, the face height; the tool direction and the flange's distance
  beyond the previous joint; the parts the tool probe met; the planner's claim (`end_mount`
  link, its offset from the robot's flange, the end link's `mount_link`); drilled holes where
  the corpus names no pattern.

## Not checked (what a PASS does not cover)

- Plan level: the end link is judged as planned; the Fusion path does not draw it yet.
- The encoder offset itself: 2b asks for a physical reference; the offset is read against it on
  the built arm.
- A blank face's clocking about the last axis; where the corpus names a pattern and the plan
  drills none (gen-v2), the card says so.
- Hole sizes, the dowel pin's fit and the material round them (rule 5 measures the rings).
- The posed axes are a sample of 25 poses (with the home axes exact, a confirmation).
- The posed axes when the plan's module count is not the joint count (2a already fails it).

## Inputs

`arm.model` (frames, measured axes, body_T, parts, end_link, end_attach), `arm.stops()`,
`arm.urdf`, `arm.entry` (arm_joints, flange_link, flange_pattern), `arm.dump` (module,
modules' joint and axis_sign, end_link, end_mount as a claim). Shared code: checker.common.stops
(stop_of, the stop rows), flange (flange_link, flange_source, tool_direction), joint_ranges
(sweep_interval), model (envelope_hits), module (module_differences), collision (Prim),
geometry2d (point_in_poly), sampling (rng, uniform_vector), transforms. Nothing from another
rule.

## Source in scorer-3

tools/score_arm.py at df7949b: `rule2` (1927: 2a and 2b), `end_mount_check` and
`end_link_mount` (2132, 2220: 2c), the codes of `card_v1` (4171). Ported as they are: the home
axis measurement, the posed comparison (same seed and draws), the engagement and contact
conditions, the end link's face position, inside test, orientation and tool probe.
Changed (see Parity): one named code per fault; the module record judged here; the legacy
`end_mount` body branch removed; a notch counts on any planned part on the rotor; a tool
direction that cannot be read is NOT CHECKED (scorer-3 skipped the orientation); the flange
pattern is compared with the corpus.

## Parity with scorer-3

`python3 -I checker/parity.py --rules 2 --details` (2026-12-01): 31 arms (28 gen-v0, 3
gen-v2), every one `same`: verdict, numbers (`axes_pass`, `encoder_zero_pass`,
`gripper_mount_pass`, home and posed worst axes, `joints`, `joints_with_zero_reference`,
`mount_face_off_mm`, `mount_face_to_tool_deg`) and codes through CODE_MAP. Piper's stored card
is a scorer failure (not compared). Differences by design, none hit by a stored card:
- one code per fault: a module both tilted and off its line counts two codes (scorer-3 one);
- `R2 module is not the documented module`: scorer-3 failed only rule 1;
- the legacy `end_mount` body record (pad, ribbon, flange frame) is a claim: no version writes
  one, scorer-3 could pass it (R2-18);
- an index notch counts on a link as well as on the end link (the owner's "planned part");
- a tool direction that cannot be read: NOT CHECKED (`R2c tool direction unknown`), scorer-3
  judged only the position and probed along the module axis;
- 2b's stop contacts come from the shared rows (planner window, mid-range, zero; declared sign)
  where scorer-3 searched from zero then mid-range with the measured sign: the same on every
  stored plan (no gen-v3 window stored; signs agree wherever 2a passes);
- the flange pattern is compared (scorer-3 did not; no stored plan drills one);
- a joint without a module, or a module without a joint, fails 2a (scorer-3 skipped or raised).
