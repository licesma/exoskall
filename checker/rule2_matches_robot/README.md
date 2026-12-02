# Rule 2: Matches the robot

## The rule, in the owner's words

"Matches the robot: every joint axis, the encoder zero and the gripper mount match the robot's
URDF." (Esteban, criteria v1, EXO-528: "Every joint axis, encoder zero and the end mount match
the URDF.")

## Decisions taken by the owner (2026-12-01)

- 2a: every module's signed axis line coincides with the URDF joint axis, by the checker's own
  forward kinematics, at home and at sampled poses; a slide along the axis is legal; a flipped
  sign must agree with the declared encoder direction.
- 2b: every joint has a PHYSICAL zero reference: a stop that engages its partner (measured, not
  declared) or an index notch on the planned part for a joint with no stop. A stop record that
  does not engage does not count. The four rotor positions 90 deg apart are information.
- 2c: a real body on the last joint's rotor (not a declared frame) whose mount face is at the
  robot's tool flange (corpus `flange_link`, the tip link where it is null; one definition for
  robot and device and every generator version): position, orientation, out of the arm, the
  tool side free.
- A blank mount face where the corpus names a `flange_pattern` FAILS (`R2c flange pattern not
  drilled`): the mount exists so the robot's real gripper bolts on. Where the corpus names no
  pattern a blank face passes, stated under "not checked".
- The locating pin is judged where the corpus gives its direction (`flange_pin_direction`, read
  from the maker drawings on all seven patterned arms since e3496e2, EXO-822, EXO-842): a pin
  hole at the flange origin plus 25 mm along it, 6.0 to 6.2 mm across, in material; the bolt
  holes are counted from `flange_bolt_count` and placed from the pin. Where the corpus direction
  is null, the pin is stated under "not checked".
- OpenMANIPULATOR-X (its outward sense cannot be read): 2c orientation is NOT CHECKED, and no
  independent failure is hidden by it.
- A version that plans no end link fails 2c (and 2b on the last joint). A planned end link that
  is refused fails 2c here and rule 1 by its own check. A dump whose module dimensions disagree
  with the checker's fails. Rules 2 and 3 both read the shared stop rows (intended).
- Plan level: the end link is judged as planned; whether the Fusion path builds it is not
  verified.

## The rule as code

`check.py`:

```
check(arm)                      no plan geometry: NOT CHECKED (R2 not checked: no plan)
    same_urdf(arm)              the plan was made for this URDF (else NOT CHECKED)
    documented_module(arm)      ... and for the documented module
    axes(arm)               2a  axes.py           every module turns about its URDF joint's axis
    encoder_zero(arm)       2b  encoder_zero.py   every joint has a physical zero reference
    gripper_mount(arm)      2c  gripper_mount.py  a real body on the last rotor holds the flange
```

Each part returns a `Finding` (finding.py): failures, what it could not judge, numbers,
information, what its pass leaves out. The rule FAILS when a part fails, is NOT CHECKED when
none fails and one could not be judged, and PASSES otherwise. Each part's module opens with its
own sub-steps and tolerances; `geometry.py` holds the angle, distance and hull it shares;
`iso9409.py` reads the flange pattern.

## Exact definition

**Preconditions.** A model of the plan exists (else `R2 not checked: no plan`, NOT CHECKED: no
modules, a plan made for another URDF, modules that cannot be read; rule 1 is the one rule that
fails a missing plan, rules 3 and 4 do the same).
A plan that exists but lacks a module still FAILS (2a, 2b). The dump's URDF hash matches the URDF judged
(`checker.common.arm.urdf_identity`; else `R2 URDF not verified`, NOT CHECKED). The dump's
module record is the documented module (`checker.common.module.module_differences` empty: every
field finite and within 1e-3 of exo-joint.md, `pad_t` included).

**2a, axes** (axes.py). For every corpus joint i (`arm_joints[i]`):
- module i exists (`R2a joint without a module`), no module stands beyond the corpus joints
  (`R2a module without a corpus joint`), module i names joint i (`R2a module names another
  joint`), and the URDF joint turns (revolute, continuous, revolute without limits; `R2a URDF
  joint does not turn`);
- module i's frame is a proper rotation (`checker.common.validate.frame_problem`: orthonormal
  and det +1 within 1e-6; `R2a module frame is not a rotation`, and the module is not measured);
- at home its z axis is parallel to the URDF joint axis within AXIS_ANG_TOL_RAD and its origin
  on the joint's axis line within AXIS_POS_TOL_MM; the slide along the line is free, reported;
- its declared `axis_sign` (the encoder direction) is exactly the sign measured from its frame
  (`R2a axis sign against the frame`; 1.5 is not a sign);
- at FK_CHECK_POSES random poses (seed FK_CHECK_SEED, each joint uniform in
  `checker.common.joint_ranges.sweep_interval`), the device's axes posed by its own product of
  exponentials stay on the robot's posed by the URDF within FK_TOL_FACTOR times the home
  tolerances; the worst joint and pose are reported.
Angles are atan2(|a x b|, a . b) of unit vectors: no cosine is clipped.

**2b, encoder zero** (encoder_zero.py). For every corpus joint i, from its shared stop row
(`arm.stops()`, `checker.common.stops.joint_stops`), the first that holds of:
- its stop HOLDS the joint (`travel_state` HELD): the carrier is the part placed on rotor i by
  its measured frame (module INDEX, never a label), the block is a solid (`stop_block_problem`),
  attached to its pad (a stacked face within 0.01 mm over at least 1 mm2), engaging the joint
  stop by at least 1.0 mm radially and axially, and the two blocks leave a free arc (closed
  form from the blocks, on the turn holding the URDF mid-range; no planner window decides it).
  The zero is the lower contact, the sign MEASURED;
- the planned part on rotor i carries a valid index notch: a record whose `kind` begins with
  INDEX_FEATURE ("a notch on the pad rim", gen-v3's wording; words that merely hold it, "no
  notch on the pad rim is cut", are no notch: EXO-880), DRAWN as geometry (NOTCH_FIELDS:
  `angle_deg`, `r_in`, `r_out`, `width` mm across, `z` in the part's pad frame) that cuts its
  pad's rim (r_in < pad r <= r_out, a width over 0, depth shared with the pad's z range): a
  record of kind and angle alone is a label, no reference (EXO-845 W4). No generator draws one
  yet.
One valid reference is enough: a valid notch beside a stop that does not hold fixes the zero.
Otherwise the joint fails, named by what its stop lacks: `R2b no zero reference` (no stop, no
module), `R2b stop is not a solid`, `R2b stop not attached`, `R2b stop does not engage`,
`R2b stop has no contact angle`. A revolute joint without URDF limits is judged by its stop
like any other (the row's `stop_state`, EXO-733): a stop contact is a zero whatever the limits.
The joint stop each link stop meets is the module's own (its `joint_stop` record, any arc and
radii, EXO-736), the documented 15 deg block when it has none; a record that is no block, or
stands on no stator material (its foot on the top face's ring outside the bearing seat, r 21.05
to 27, at least 1 mm2: `checker.common.module.module_joint_stop`), is no stop (`R2b stop is not a
solid`); its angles are compared modulo a turn, every angular number present must agree, a
shape other than plain is refused (its tapered flanks are not in the dump), and once one module
carries a record every module must (EXO-845).

**2c, gripper mount** (gripper_mount.py). With F the robot's flange at home from the URDF
(`checker.common.flange.flange_frame`; the corpus `flange_from_tip` gives the same frame on all
29 arms, tested; its normal `flange_normal`: the flange frame axis most nearly along the last
joint axis, turned from the previous joint out to the flange):
- the plan's `end_link` exists, is planned, is readable, is placed by its measured frame on the
  LAST corpus joint's rotor and has a mount block of solid pieces (`pieces_xy`,
  `checker.common.boundary.mount_pieces`). `end_mount` and `mount_link` are claims: recorded,
  never judged; a declared frame is not a mount;
- the block is one body with the end link's pad (`checker.common.material.one_connected_body`
  with MOUNT_JOIN_OVERLAP_MM: every component holding mount material holds the pad) and does not
  enter the stator, actuator or joint stop of the module it turns on;
- position: F's origin lies on the top face's plane (z = max of `mount.z` in the module frame)
  within FLANGE_ON_FACE_TOL_MM, either side, and within the face's material (the convex hull of
  its pieces: a central opening is allowed);
- orientation: the face's outward normal (module +z) is the robot's outward flange normal within
  FACE_ALONG_FLANGE_TOL_RAD (askew or back into the arm fails). Where the outward sense cannot
  be read, the line is still judged and the sense is NOT CHECKED;
- tool side: a TOOL_PROBE_R_MM x TOOL_PROBE_MM cylinder from F along its outward normal,
  starting TOOL_PROBE_OFFSET_MM off the face, meets no device part at home;
- pattern: where the corpus names a `flange_pattern` (`iso9409.corpus_pattern`: pitch circle
  `flange_bolt_circle_mm`, hole count `flange_bolt_count`, pin direction `flange_pin_direction`
  in the flange link's frame), the plan drills it: a blank face fails; exactly
  `flange_bolt_count` threaded holes, each place within FLANGE_PATTERN_TOL_MM of a hole; the
  places on the pitch circle round F's origin on the face, measured from the pin as the maker
  drawings are (HOLE_ANGLES_FROM_PIN_DEG: 4 holes at 45 and 135 deg either side, UR and Franka;
  7 holes every 45 deg with the pin in the eighth place, KUKA iiwa); every threaded hole the
  bore the heat-set insert of the corpus `flange_thread` needs (THREAD_HOLE_D_MM, M6 8.1 mm)
  within THREAD_HOLE_TOL_MM; the pin hole at the pin's
  place within FLANGE_PATTERN_TOL_MM, its diameter from the pin's (PIN_D_MM, 6 mm) to
  PIN_HOLE_CLEARANCE_MM over it; every hole, the pin hole included, wholly in the face's
  material (centre in a piece, at least its radius from the union's boundary). The pitch
  circle, count and thread are the corpus numbers alone; the designation text is a label,
  never parsed (a pattern without them is NOT CHECKED). Where the corpus
  gives no pin direction, 4 holes are placed from a flange axis in the face's plane (the same
  four places for any of them) and the pin is stated; other counts are NOT CHECKED. Where the
  corpus names no pattern, holes are stated, not judged.
  The plan fields read: `end_link.mount.holes` [{x, y, r}] and `end_link.mount.pin` {x, y, r}
  (mm, r the radius, in the frame the mount is drawn in: its `pieces_xy` frame, the end link's
  frame_a), on the face `max(end_link.mount.z)`.

## Constants (every module of the rule)

| Constant | Module | Value | Why |
|---|---|---|---|
| AXIS_ANG_TOL_RAD | axes | 1e-6 rad (common.validate SAME_DIRECTION_TOL_RAD) | numerical: the planner places each module on its URDF axis by forward kinematics in double precision (stored plans: under 1e-15 rad measured by atan2); 1e-6 rad moves a point 1 m out by 1 micrometre |
| AXIS_POS_TOL_MM | axes | 1e-3 mm | numerical (stored plans: at most 8e-14 mm); a micrometre is far under print accuracy, so more is a planner or dump error (R2-02: 0.0009 mm passes, 0.0012 fails) |
| FK_CHECK_POSES | axes | 25 | random poses where a wrong chain shows (joints out of order: test_chain_order_only_the_posed_check_sees) |
| FK_CHECK_SEED | axes | 536 | scorer-3's seed (`checker.common.sampling.SCORER3_SEEDS['axes_fk_poses']`): its poses reproduce |
| FK_TOL_FACTOR | axes | 10 | posing chains up to seven transforms; stored plans: 6e-16 rad, 4e-13 mm |
| TURNS | axes | revolute, continuous, revolute without limits | the URDF motions a module can match (`checker.common.urdf.joint_motion`) |
| INDEX_FEATURE | encoder_zero | "a notch on the pad rim" | the one index feature a plan carries (gen-v3 end link `index.kind` begins with it); any other record is no feature |
| NOTCH_FIELDS | encoder_zero | angle_deg, r_in, r_out, width, z | the notch as drawn; a record without them is a label (EXO-845 W4) |
| FOUR_POSITIONS | encoder_zero | sentence | the information line of 2b (exo-joint.md, EXO-370) |
| MOUNT_JOIN_OVERLAP_MM | gripper_mount | 0.5 mm | the block and its pad share this much material, or a stacked face (rule 1's CONNECT_OVERLAP_MM; EXO-616 overlap 0.5 mm) |
| FLANGE_ON_FACE_TOL_MM | gripper_mount | 0.1 mm | the gripper is bolted to the face: a 0.1 mm stand-off or step is under print accuracy (scorer-3 END_FACE_TOL_MM) |
| FACE_ALONG_FLANGE_TOL_RAD | gripper_mount | 1e-6 rad (common.validate SAME_DIRECTION_TOL_RAD; was 1e-3, EXO-845: one judged direction) | stored faces lie within 4e-15 rad; before, 1e-3 rad: a 100 mm gripper tilts 0.1 mm at its tip, the face tolerance; the planner places the face along the flange exactly (stored: under 1e-12 deg) |
| TOOL_PROBE_R_MM | gripper_mount | 20 mm | a tool needs room on its side of the face; scorer-3's size (Codex EXO-596), catches a face turned back into its own block (R2-23) |
| TOOL_PROBE_MM | gripper_mount | 20 mm | same, out of the face |
| TOOL_PROBE_OFFSET_MM | gripper_mount | 0.1 mm | the probe starts off the face so the face itself is no hit |
| FLANGE_PATTERN_TOL_MM | gripper_mount | 0.1 mm | the plan places holes exactly (gen-v3: 0.0 mm); the makers hold 0.04 to 0.1 mm (EXO-842); 0.1 mm is the face tolerance, under an M6 clearance |
| PIN_HOLE_CLEARANCE_MM | gripper_mount | 0.2 mm | the pin hole is 6.0 to 6.2 mm across: it takes the robot's 6 mm pin (H7 on the robot); the fit is rule 5's (EXO-842) |
| THREAD_HOLE_TOL_MM | gripper_mount | 0.2 mm | a threaded hole's bore within this of THREAD_HOLE_D_MM, either side: the pin hole's band; provisional with the bore (EXO-880: 0.02 mm bores passed all five rules) |
| HOLE_ANGLES_FROM_PIN_DEG | iso9409 | 4: 45, 135, 225, 315; 7: 45 to 315 every 45 | the maker drawings: UR manual 9.2 and Franka handbook p. 45 (45 deg from the pin, 90 between holes), KUKA Fig. 4-1 (7 x M6 at 45 deg steps, the pin in the eighth place) (EXO-839 to EXO-841) |
| PIN_D_MM | iso9409 | 50: 6 mm | the locating pin of every 50 mm flange in the corpus (6 H7 on all three makers' drawings); another pitch circle is unknown, never guessed |
| THREAD_HOLE_D_MM | iso9409 | M6: 8.1 mm | the bore of the heat-set insert the gripper's bolt screws into, by corpus `flange_thread`: the bore the generators drill for an M6 insert (gen-v3 and round 4: r 4.05); provisional until a printed test piece; another thread is unknown, never guessed |
| NOT_COVERED | check | sentences | what every PASS leaves out |
| NO_PLAN | check | `R2 not checked: no plan` | the code of a dump with no plan geometry (NOT CHECKED) |
| ACOS_RESOLUTION_RAD | scorer3 | 1e-7 rad | parity only: scorer-3's stored angles under this are its acos floor (1.49e-8 to 3.94e-8 rad), compared as 0 |

Shared constants it relies on: `checker.common.stops` STOP_ENGAGE_MIN_MM 1.0 mm (ENGAGE_TOL_MM
1e-9), `checker.common.material` FLUSH_TOL_MM 0.01 mm and CONTACT_MIN_MM2 1 mm2,
`checker.common.validate` ROTATION_TOL 1e-6, `checker.common.flange` TOOL_DIRECTION_MIN_MM
1.0 mm, `checker.common.model` LOCATE_TOL_MM 1e-3 mm, `checker.common.collision`
COLLISION_TOL_MM 0.1 mm, `checker.common.module` MODULE_MATCH_TOL 1e-3.

## Implementation choices and their effect

| Area | Choice | Effect |
|---|---|---|
| No plan | no plan geometry is NOT CHECKED (`R2 not checked: no plan`), read as scorer-3's `R2 no plan` (coordinator, 2026-12-01: rule 1 fails a missing plan) | no stored card has no plan; a plan missing a module still fails |
| URDF | the dump's hash must match the URDF judged, else NOT CHECKED (common.arm's contract) | all 38 stored dumps match; a test URDF must be stamped (`testing.judged_against`) |
| Module | every documented field finite and within 1e-3; a disagreement FAILS rule 2 too | NaN, strings and `pad_t` 999 fail; no stored dump differs |
| 2a order | module i is corpus joint i; its `joint` label must match; extra or missing modules fail | a deleted last module fails 2a and 2b (6 joints, 5 references) |
| 2a frames | a frame must be a proper rotation (1e-6) before any angle is read | a stretched z column, a shear or a reflection fails by name |
| 2a angles | atan2 of unit vectors, never acos of a clipped cosine | exact near zero; scorer-3's stored 1.5e-8 to 3.9e-8 rad were its acos floor |
| 2a sign | measured from the frame against the URDF axis; the declared sign must equal it exactly | a flipped or fractional sign fails 2a; 2b turns the stop by the measured sign |
| 2a posed | 25 poses, seed 536, uniform in each joint's URDF range less 0.5 deg (a full turn over +-180), 10 times the home tolerances; not run when a frame or the module count is wrong (stated) | catches a chain out of order; with exact home axes it confirms |
| 2b carrier | the part placed on rotor i by its measured frame_a, by module index | a duplicated label borrows nothing; a record without frame_a carries nothing |
| 2b stop | HELD: a solid, attached (flush 0.01 mm, 1 mm2), engaging 1.0 mm both ways, with a free arc in closed form on the turn holding the URDF mid-range | a floating or zero-width stop fails; a planner window changes nothing |
| 2b zero | the lower contact, reported (information) | the URDF limits are rule 3's |
| 2b notch | a dict whose `kind` begins with INDEX_FEATURE, drawn (NOTCH_FIELDS) across its pad's rim, on the planned part on that rotor; one valid reference suffices | `{'made_up': True}`, `'yes'`, "no notch on the pad rim is cut", a notch on another rotor or a refused part fail; a notch beside a missing stop passes |
| 2b no limits | a revolute joint without URDF limits: NOT CHECKED | none in the corpus |
| 2c record | only `end_link`; `end_mount`, `mount_link` recorded as claims, a malformed claim stated | a declared frame or a legacy body record under `end_mount` fails `R2c no end link` |
| 2c placement | the end link's frame_a must coincide with the last corpus joint's module frame (1e-3 mm, 1e-9 per axis), turned about its z by one of the rotor's four positions (0, 90, 180, 270 deg; `common.model.pad_place`) | an end link drawn in another of the four rotor positions sits on its rotor, its mount measured in its own frame (`Model.record_frame`, EXO-733); a frame turned 45 deg is on no rotor |
| 2c material | the pieces (`pieces_xy`) are the solid; `outline_xy` is not read (rule 5 measures the two against each other) | a declared outline cannot stand in for material |
| 2c attached | every component holding mount material holds the pad (0.5 mm shared or a stacked face, the pad's face measured after its screw holes and summed across pieces: `common.material`) | a 12 mm air gap fails; a block over an empty counterbore fails (EXO-880); other loose pieces are rule 1's |
| 2c module | the block against its own module's stator, actuator and joint stop at home (0.1 mm tolerance) | a block down through the module fails |
| 2c position | the flange origin within 0.1 mm of the top face's plane either side, and within the convex hull of the pieces | a central opening passes; material off to one side fails; a C-shaped face whose mouth holds the flange would pass |
| 2c orientation | the face normal against the ROBOT's outward flange normal (URDF: the flange axis most along the last joint, signed from the previous joint) | a flange turned 30 deg fails; OpenMANIPULATOR-X: the line judged, the sense NOT CHECKED |
| 2c tool side | a 20 x 20 mm cylinder from 0.1 mm off the flange along its outward normal, at HOME, against every part of every body | a face turned back fails; Fable proposes the last body's own parts only (open) |
| 2c pattern | named pattern and blank face FAIL; count from `flange_bolt_count` (not from the designation: A50 is 4 holes on Franka, 7 on the iiwa); each place within 0.1 mm; places measured from the corpus pin direction (HOLE_ANGLES_FROM_PIN_DEG); each hole wholly in material | five holes, three, a 40 mm circle, a 10 deg clocking, bores in air fail; the gen-v3 iiwa 14's four holes fail (seven needed) |
| 2c pin | where the corpus gives `flange_pin_direction`: a pin hole at the flange origin + 25 mm along it, within 0.1 mm, 6.0 to 6.2 mm across, in material (owner via the coordinator, EXO-842); where it is null: stated, not judged | gen-v3 drilled the pin 22.5 deg off its own guessed axis: 9.755 mm off on Panda, 41.573 mm on UR5e and 49.039 mm on the iiwa 14, all FAIL; the pin's true place lies in a planned channel over a rotor screw (in air) |
| 2c sizes | only the 50 mm pitch circle is known (pin 6 mm) and the M6 insert bore (8.1 mm, within 0.2 mm); the corpus numbers only, the designation text never parsed | another size, thread, or a count other than 4 and 7, is NOT CHECKED; 0.02 mm bores at the right places FAIL (EXO-880); the material round each bore is rule 5's |

## Failure reasons

The keys of `REASONS` in check.py; `scorer3.py`'s CODE_MAP names the scorer-3 code each was
counted under.
- Preconditions: `R2 not checked: no plan` (NOT CHECKED), `R2 URDF not verified` (NOT CHECKED),
  `R2 module is not the documented module` (fields).
- 2a: `R2a joint without a module`, `R2a module without a corpus joint`,
  `R2a module names another joint`, `R2a URDF joint does not turn`,
  `R2a module frame is not a rotation`, `R2a axis not parallel to the URDF axis` (angle_rad,
  tol_rad), `R2a axis off the URDF axis line` (off_line_mm, tol_mm),
  `R2a axis sign against the frame`, `R2a posed axes leave the robot's` (angle_rad,
  off_line_mm, tol_rad, tol_mm).
- 2b, one per joint: `R2b no zero reference`, `R2b stop is not a solid`,
  `R2b stop not attached` (gap_mm, contact_mm2), `R2b stop does not engage` (radial_mm,
  axial_mm, need_mm), `R2b stop has no contact angle`.
- 2c: `R2c no end link`, `R2c end link refused`, `R2c end link malformed`,
  `R2c end link not on the last rotor`, `R2c no mount block`,
  `R2c mount not attached to its pad` (components), `R2c mount runs into its module` (parts),
  `R2c flange off the mount face` (off_mm, tol_mm), `R2c flange outside the mount face`
  (off_axis_mm), `R2c mount face not along the flange` (angle_deg, tol_deg),
  `R2c tool side not free` (parts, probe_r_mm, probe_mm), `R2c flange pattern not drilled`,
  `R2c flange holes not at the pattern` (holes, need, worst_off_mm, tol_mm),
  `R2c flange hole not the thread's size` (holes, d_mm, need_d_mm, tol_mm),
  `R2c flange hole not in material` (holes), `R2c pin hole not at its place` (off_mm,
  tol_mm; missing: None), `R2c pin hole not the pin's size` (d_mm, pin_d_mm, clearance_mm),
  `R2c flange outward sense unknown` (NOT CHECKED),
  `R2c flange pattern unknown` (NOT CHECKED).

## Numbers reported

`same_urdf_pass`, `documented_module_pass`, `axes_pass`, `encoder_zero_pass`,
`gripper_mount_pass`; `axes_worst_angle_rad`, `axes_worst_off_line_mm` (home), `fk_poses`,
`fk_worst_angle_rad`, `fk_worst_off_line_mm` (posed); `joints_with_zero_reference` of
`joints` (corpus joints); when an end link is judged `mount_face_off_mm` (flange above the
face: positive) and `mount_face_to_flange_deg`; when a pattern is drilled
`flange_hole_worst_off_mm` (None: a place without a hole), `flange_hole_d_off_mm` (the threaded
bore furthest from its thread's, signed), and where the corpus gives the pin
`pin_hole_off_mm` (None: no pin hole) and `pin_hole_d_mm`.

## Information only (never the verdict)

- `pass_without_gripper_mount`: everything but 2c passes (every gen-v0 and gen-v1 plan fails 2c).
- 2a per module: angle, off-line distance, slide, measured and declared sign; the posed worst
  angle and off-line distance with their joint and pose.
- 2b per joint: the zero reference or why there is none, the travel state, the measured and
  declared sign, the engagement and attachment; `four_rotor_positions`.
- 2c: the flange link and its source, the flange axis and outward normal, the flange's distance
  beyond the previous joint, the corpus `flange_from_tip` against the URDF, the flange in the
  module frame and off the axis, the face height, the number of pieces, the end link's body
  components, the tool probe's hits, the planner's claims.

## Not checked (what a PASS does not cover)

- Plan level: whether the Fusion path builds the end link.
- The encoder offset itself: 2b asks for a physical reference; the offset is read on the built
  arm. An index notch is declared, not measured, and its stator mark is not in exo-joint.md.
- The pin's place where the corpus gives no direction; a blank face's clocking where the
  corpus names no pattern.
- The insert itself (the bore is judged, not the insert's hold), the pin's fit and the
  material round the holes (rule 5); the pin hole's depth, the 31.5 H7 centring bore and the
  63 h8 collar (on the drawings only, EXO-842).
- The tool side at any pose but home; the posed axes are a sample of 25 poses.

## Inputs

`arm.model` (frames, measured axis signs, body_T, parts, end_link, end_attach, placement,
module_parts), `arm.stops()`, `arm.urdf`, `arm.urdf_verified`, `arm.entry` (arm_joints,
flange_link, flange_pattern, flange_bolt_circle_mm, flange_bolt_count, flange_thread,
flange_pin_direction), `arm.dump` (module, modules' joint and axis_sign, end_link;
end_mount as a claim). Shared code: checker.common.stops (rows, stop_carrier), flange
(flange_frame, flange_axis, flange_normal, flange_record_offsets), material
(one_connected_body), boundary (mount_pieces, union_boundary, boundary_dist), validate
(frame_problem, finite), model (envelope_hits), collision (Prim, prims_overlap), module
(module_differences), joint_ranges, sampling, urdf (joint_motion). Nothing from another rule.

## Source in scorer-3

tools/score_arm.py at df7949b: `rule2` (1927: 2a and 2b), `end_mount_check` and
`end_link_mount` (2132, 2220: 2c), the codes of `card_v1` (4171). Kept: the home axis
measurement, the posed comparison (same seed and draws), the 1.0 mm engagement, the face
position and tool probe. Changed: see the choices above and Parity.

## Parity with scorer-3

`checker/parity.py --rules 2 --details` (2026-12-01, after EXO-653): 34 arms (28 gen-v0, 3
gen-v2, 3 gen-v3); 33 the same in verdict, numbers and codes; one verdict differs by the
owner's decision: gen-v2 Panda FAILS `R2c flange pattern not drilled` (its corpus names DIN ISO
9409-1-A50, its face is blank; scorer-3 passed it). Numbers compared: the pass of each part,
home and posed worst axes, `joints`, `joints_with_zero_reference`, `mount_face_off_mm`,
`mount_face_to_flange_deg`. Angles: scorer-3's stored 1.49e-8 to 3.94e-8 rad are its acos
floor; scorer3.py compares any stored angle under ACOS_RESOLUTION_RAD as 0 (the checker reads
under 1e-15 rad), a larger one as stored. Piper's stored card is a scorer failure (not
compared). Fixes by design, none hit by a stored card: every item of the choices table marked
by a review (EXO-648, EXO-649), one code per fault, the legacy `end_mount` body record a claim,
the module record and URDF hash judged here, a notch on any planned part.

## The checks of this rule (EXO-648 Codex, EXO-649 Fable) and their tests

- Detached mount (12 mm gap; no pieces): `Attachment.test_mount_with_an_air_gap_or_no_pieces`.
- Flange registered on the wrong material (bores in air; central opening; Fable W1 pieces off
  to one side): `Position.test_bores_in_air_and_a_plate_with_a_central_opening`,
  `test_material_off_to_one_side`.
- The device supplied its own normal (flange turned 30 deg): `Flange.test_a_flange_turned_30_deg_is_seen`;
  OpenMANIPULATOR-X with one of four bores: `Unreadable.test_an_unreadable_outward_sense_hides_no_other_failure`.
- Floating or zero-width stop (Fable S4 too): `StopMeasured.test_floating_or_flat_stop_is_no_reference`.
- A planner hint decided a contact: `StopMeasured.test_contact_found_without_the_planner_window`.
- The notch both ways (Fable W3): `Notch.test_a_record_that_is_no_notch`,
  `test_a_valid_notch_beside_a_stop_that_misses`, `test_a_notch_on_another_rotor_or_a_refused_part`.
- A borrowed zero through a label; a deleted module (Fable S2 too):
  `StopMeasured.test_a_label_borrows_no_other_joints_stop`,
  `test_a_link_without_frame_a_is_placed_nowhere`, `Labels.test_joint_without_a_module_and_module_without_a_joint`.
- Invalid frames, signs and dimensions (Fable W2): `Frames.*`, `Labels.test_fractional_sign`,
  `Verdict.test_a_plan_for_another_module_fails`; an unknown joint name (Fable W4):
  `Labels.test_unknown_joint_name_fails_and_does_not_raise`; a block through its module
  (Fable S3): `Attachment.test_mount_through_its_own_module`; a short claim:
  `Flange.test_R2_24_the_planners_flange_claims_are_not_read`.
- Mutation survivors: tolerance edges (`Edges.*`, `Position.test_face_either_side_of_the_flange`,
  `Pattern.test_R2_26_hole_place_either_side_of_the_tolerance`,
  `StopMeasured.test_engagement_either_side_of_one_millimetre`), a posed-only fault
  (`Edges.test_chain_order_only_the_posed_check_sees`), the probe's boundaries
  (`ToolSide.test_obstacles_inside_and_outside_the_probe`), a fifth hole, clocking and the
  pattern's centre (`Pattern.*`), the flange below the face, absolute imports of other rules
  (`KeptApart`). The builder's mutation run (tests/fixtures/audit_scripts/builder_exo637):
  64 mutations of the five modules, all caught (61 at first, the last three after a wrong
  notch kind, a 2b failure's FAIL verdict and a bore crossing the block's edge were tested).
- Genuine gen-v3 plans (tests/fixtures/dumps_gen_v3): YAM (blank face, no corpus pattern)
  passes; UR5e, Panda (its planner's refusal lifted) and iiwa 14 as planned FAIL on the pin
  (and the iiwa on its four holes of seven); drilled right (the pin hole at its corpus place,
  the iiwa's seven holes, a solid block where the planned channel crossed the pin) they pass
  (`Pattern.test_R2_44_*`, `test_R2_45_*`).

## The pin from the maker drawings (EXO-822, EXO-842)

Since e3496e2 the corpus carries `flange_pin_direction` on all seven patterned arms (UR3e,
UR5e, UR10e: flange -z, tool0 -y, at the tool connector; Panda, FR3: link8 +x; iiwa 7, 14:
flange -x) and `flange_bolt_count` (Franka 4, iiwa 7). Rule 2 reads them (2c pattern and pin
rows above). Parity after the change: every stored plan that drills a pattern now FAILS 2c on
the pin (gen-v3 UR5e and iiwa 14 were PASS); the generator is to drill it at the corpus place.
