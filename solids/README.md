# solids: plan dump to B-rep solids, headless (EXO-633, EXO-713, EXO-816, EXO-876)

Reads a saved plan dump (`exo-plan-dump/1`, written by `tools/plan_dump.py`, the same file the
scorer judges) and builds the arm as real solids with an open kernel: build123d on
OpenCascade. No Fusion, no planner run. Out: a STEP assembly, the device as a URDF package
(one mesh per part), PNG views, a JSON build report, and two browser viewers.

## Which tool does which job (EXO-816, EXO-876: a standard tool wherever one exists)

| job | standard tool | ours, and why no tool can do it |
|---|---|---|
| plan dump to solids | build123d on OpenCascade | `dump.py`, `parts.py`, `geom.py`, `build.py`: no tool reads our plan format |
| exchange format | URDF (written with ElementTree, read by urdfdom and yourdfpy), STL by trimesh, STEP by OpenCascade | `export.py`: which part rides which body, the joint lines from the dump, what bounds each joint |
| forward kinematics, poses, rigid motions | pinocchio (on the exported URDF and the robot URDF; its `SE3` composes and inverts motions) | `pose.py`: the pose text, labels to joint names, the out-of-range list |
| vector and rotation maths | numpy, scipy `Rotation` | `geom.py` keeps the helper names, each a numpy one-liner |
| URDF validation | yourdfpy and pinocchio load it (also after a move) | nothing |
| clash volumes | manifold3d (exact booleans on the meshes; `min_gap`, `surface_area` for the near-line flags), every pair | `clash.py`: the 1 mm3 verdict, NOT CHECKED for an open mesh |
| which contacts are intended | none | `contacts.py`: the design's zones and allowances, written as data (`contacts.json`) |
| meshes | build123d `Shape.tessellate` of OpenCascade BRepMesh at an absolute chord, welded by manifold3d `Mesh64.merge` | the one BRepMesh call that sets the chord absolute (build123d's own call asks for a chord relative to each edge) |
| sampled clash poses | numpy's seeded generator | which poses: 25, 50, 75 percent of every window and 9 random ones |
| measuring the solid | OpenCascade (faces, sections, point classifier, line intersection), shapely (minimum rotated rectangle), manifold3d (screw gauges) | `check.py`: what to measure and the tolerances (holes, sections, axes, stops) |
| joint sliders, robot beside | viser's URDF visualizer (ViserUrdf on yourdfpy) | `sliders.py`: finding the builds, the robot mesh sources, pose buttons, notes, the camera |
| robot meshes | the YAM STLs in the repo; robot_descriptions (Panda), pinned | the commit from `arms/franka_panda/SOURCE.md` |
| B-rep viewing, measuring | OCP CAD Viewer | `view.py`: picks the STEP the newest report names |
| pictures | pyvista (VTK) | `render.py`: cameras and captions |

Retired in EXO-876 (lines before and after, b9daecc to this round): the own face walk
`meshes.tessellate` with its re-meshing at 2, 5, 20 times the chord (44 to 14: build123d's
tessellation of the same BRepMesh triangulation gives the same arrays bit for bit); the own
rectangle fit `check._hull_min_rect` (30 to 13, shapely `minimum_rotated_rectangle`); the own
rigid transforms `pose.compose`, `inverse`, `apply` (14 to 8, pinocchio `SE3`); the own vector
and rotation maths in `geom.py` (83 to 69: each helper a numpy one-liner, `rot_about` scipy
`Rotation`, the unused `columns`, `frame_dir`, `world_dir_to_frame` gone; the names stay so their
callers did not change); the zone rule `module_envelope` and the bearing room cylinder (both
larger than the contact they stood for). The package grew from 4,895 to about 5,450 lines: the
new checks (screw gauges, line probes, stop records, item states), the default sample, the
near-line flags and the viewer's camera. Considered and not adopted:
yourdfpy to WRITE the URDF (it drops the comments that name each joint's bound and the
disconnected chain; ElementTree is the standard library's writer), jsonschema for the dump
preflight (the checks that matter, proper rotations, a serial chain, joints of the URDF, finite
numbers, are not schema checks; a schema would add a file and remove few lines). No pinned
package became unused: shapely is used now; jsonschema and the other trimesh `easy` extras are
required by yourdfpy (`trimesh[easy]`).

Retired in EXO-816 (381 lines): the own URDF reader and chain, the own kinematics, the clash
engine with its box prefilter, the OpenCascade boolean cross-check and band, the own vertex weld.

## Install (once)

    solids/setup_venv.sh

It makes `solids/.venv` (Homebrew Python 3.13) with the pinned `requirements.txt` and puts
`solids/` on that venv's path. Nothing outside `solids/` is touched. Added in EXO-816, one line
each: `pin` (pinocchio: forward kinematics of the device and of the robot), `yourdfpy` (the
second URDF reader; viser draws through it), `viser` (the slider viewer), `robot_descriptions`
(the Panda's meshes by pinned commit), `trimesh` (writes the STL meshes; comes with the two
before). viser needs websockets below 17 and rich below 15: the venv has websockets 16.1.1 and
rich 14.3.4 (was 17.4 and 15.0.0); ocp_viewer accepts websockets 16. EXO-876 adds no package.

## Build one arm

    solids/.venv/bin/python -m exosolid scores/gen-v3__criteria-v0__scorer-3/dumps/yam.plan.json \
        --out solids/views/gen-v3__yam

Options: `--pose "A4=-25,A2=10"` (labels or URDF joint names, deg; or one value per joint
`"-12,0,0,-25,0,0"`, a negative first angle included), `--check-pose ...` (extra poses for the
clash check, repeatable), `--module-step <file> --module-map <map.json>` (a real module STEP in
the module frame instead of the stand-in; the map states which body rides the stator and which
the rotor, see below), `--no-render`, `--no-interference`, `--no-witnesses`, `--prefix`.
About 20 to 60 s per arm with the stand-in module.

Files in `--out`: `<tag>__<arm>.step` (one named, coloured part per link, end link, module
body, screw head and the tool box, grouped; the root's name says complete, PARTIAL, FAIL, not
all checked or checks skipped on request), `<tag>__<arm>_urdf/` (the device URDF package,
below), `<tag>__<arm>_{iso,iso_back,side,side_other,top,front,base,wrist}.png`,
`<tag>__<arm>.report.json`. A run first removes the outputs of its prefix (by their exact
names: prefix `p` never touches `p_x`), and the unprefixed error trace when it names the same
dump. An input error (a file that is not a dump, a retired option, `--module-step` without its
map) removes this input's earlier outputs and nobody else's: with `--prefix` that prefix's; else
the prefix the file still names; else the outputs whose report names the same dump file. So an
older STEP never sits beside a newer failed run, and a bad input never erases another build.

## Outcomes and exit codes

Every part the plan names is in the report's `inventory`, in one state: BUILT,
REFUSED_BY_PLANNER (the dump says so), BUILDER_FAILURE, INVALID_SOLID, NOT_DRAWN (screw heads
whose link was lost), NOT_IN_PLAN. Every check covers items (modules, links, ribbon dimensions,
junctions, joints) and keeps three states apart (EXO-876): measured; NOT APPLICABLE, the thing
does not exist there, with the reason (a joint with no stop on the device, a ribbon face that is
nowhere free because the ribbon lies inside the pad or the plate); NOT PERFORMED, it exists and
was not measured, with the reason. A check is PASS (every item that exists measured and passed),
FAIL, PARTLY_PERFORMED (some items not performed: named), NOT_PERFORMED or NOT_APPLICABLE
(`checks`, with `items`, `not_applicable`, `not_performed`). A check that raised is
NOT_PERFORMED with `error: true`. Only NOT PERFORMED keeps a build from COMPLETE.

- 0: built and either COMPLETE (every check measured everything it covers), PARTIAL (the
  planner refused a part), `BUILT, NOT ALL CHECKS PERFORMED: <check partly or not performed
  (which items, why)>`, or `BUILT, CHECKS SKIPPED ON REQUEST: ...` (`--no-interference`: its own
  words, never the same as a check that could not be done).
- 1: FAIL: a builder failure, an invalid solid, a failed check (meshes, the URDF package, the
  device FK against the robot, axes against the robot URDF, module order, URDF sha256, link
  features, ribbon section, clash pairs NOT CHECKED, stops) or a check that raised. The failures
  of the other links are kept. What could be built is written, marked partial; the LAST printed
  line starts `FAIL:` (the report path is printed before the summary).
- 2: input the builder cannot read (format, status, units, required fields, finite numbers,
  joint references, frames that are not rotations, the URDF, a retired option): one line
  `ERROR: ...`.
- 3: nothing to build: the dump's status is `running`, `crash` or `no_plan`.

Clashes are findings about the plan: reported, never a failure of the build.

## The device URDF package

    <out>/<tag>__<arm>_urdf/<tag>__<arm>.urdf, meshes/NNN_<part>.stl, manifest.json, contacts.json

- One URDF link per rigid body of the device (`exo_base`: module 1's stator side; `exo_A3`:
  what joint A3 turns, its rotor side, the link it carries, the next module's stator side),
  with one visual and one collision mesh PER PART, named as the part.
- Joints named as the robot's joints, so one configuration drives the robot and the device.
  Joint lines from the dump's own module frames (axis = axis_sign x module z, origin at the
  module origin), not from the robot URDF: the comparison with the robot's FK is a test.
- Limits say what bounds the joint (EXO-876; `limit_is`, `limit_from` in the manifest, a comment
  in the URDF): `device stop` where the link or end link the joint's rotor carries has a stop
  block (the planner's stop window, else the capped range it sized the stop for); `robot limit`
  where the device has no stop there (the last joint of a gen-v0 arm, a refused end link) but the
  robot's URDF has limits; `none`, a URDF `continuous` joint, where nothing bounds it (six gen-v0
  Kinova joints whose links carry no stop block, and the last joints of gen-v0 Kinova and UR3e).
  The robot's limits, effort and velocity are recorded beside it.
- Each module's stator stop is drawn from the module's own record (`modules[i].joint_stop`,
  written by `tools/plan_dump.py` since 55d839c: arc, radii, z) where the dump has one, else from
  the shared module block (the documented 15 deg block). The check `stops` measures each built
  stop's arc and radii against that record (EXO-878: a planned 60 deg stop was drawn 15 deg).
- Units: metres and radians, meshes in metres in their link's frame (each link frame is
  world-aligned at q = 0 with its origin on its joint line; the mesh is the part's tessellation
  with the inverse rest transform applied). Converted once, in `export.py`.
- A refused or lost link leaves the chain disconnected: the modules after it stay at their
  planned frames; the manifest (`disconnected`: the bodies after it, and on the body the missing
  link would ride only the next module's stator side, not the rotor side of the module before
  it), a comment in the URDF and the viewer say so.
- `manifest.json`: dump path and sha256, URDF sha256, the builder commit (the last commit that
  changed `solids/`, not the repository HEAD), robot URDF and sha256, per part its body, link,
  mesh file and sha256, mesh status and volumes; what is omitted; the reference and witness
  poses. `contacts.json`: the intended contacts (below).
- Load it: `yourdfpy.URDF.load(path)`; `pin.buildModelFromUrdf(path)`, and for the meshes
  `pin.buildGeomFromUrdf(model, path, pin.GeometryType.COLLISION, package_dirs=[folder])`
  (pinocchio resolves relative mesh paths through `package_dirs`). Every build loads it in both
  and checks the joint names and the mesh count (`checks.urdf_package`).

## Joint sliders, the robot beside the device

    solids/.venv/bin/python -m exosolid.sliders [--views solids/views] [--port 8080] \
        [--arm yam --version gen-v3 --pose "A2=40,A3=60,A4=-40" --overlay]

viser's URDF visualizer in the browser. The address printed is the port viser actually bound
(viser moves to the next free port when the one asked for is busy; the line then says so).
Choose the arm and generator version among the builds present (every
`<views>/*/*_urdf/manifest.json`). One slider per joint, in deg, labelled with what bounds it
(device stop; robot limit, no device stop; nothing bounds it, one turn shown); buttons for the
dump's reference pose and each recorded witness pose. The start pose is the dump's reference
pose drawn exactly (q = 0 where the dump records none, and the page says so); a pose outside a
slider's range is drawn as it is and the page says the slider clamps. The camera looks from the
side the arm bends to (the normal of the plane its joint origins span), raised 25 deg, with the
robot beside it along the other horizontal direction, so both show the same pose. The robot (or
overlaid: a checkbox) is driven by the same joint names, for YAM (the six STLs of
`checker/common/robot_models/yam`, read only; the gripper and fingertips have none) and the
Panda (`robot_descriptions` at the commit `arms/franka_panda/SOURCE.md` names, cloned once into
`~/.cache/robot_descriptions` or `$ROBOT_DESCRIPTIONS_CACHE`, about 540 MB). Other arms: the
device alone, and the page says so. The overlay is for the eye: the device sits on the robot's
own axes, so device and robot overlap by construction; it is no collision check.

## Look at the B-rep in a browser

    solids/.venv/bin/python -m exosolid.view solids/views/gen-v3__yam

Starts the OCP CAD viewer server (`ocp_viewer`, three-cad-viewer) on port 3939 if none runs,
opens the page, sends the STEP the folder's newest report names (and prints that report's
result): part tree with visibility per part, clipping planes, measure tools. Works offline (the
page and its JavaScript are in the installed package); only the optional Studio tab fetches
environment maps from polyhaven.org.

## Compare with the Fusion build of EXO-472 (YAM, gen-v0)

    solids/.venv/bin/python -m exosolid.fusionref scores/gen-v0__criteria-v0/dumps/yam.plan.json \
        --screenshots gento_luna/exo/screenshots --out solids/views/fusion_compare_yam_gen-v0 \
        [--fusion-step <yam arm exo472 STEP>]

Re-renders the 18 EXO-472 screenshots with the same cameras and puts each under the Fusion
one; with the Fusion STEP it also compares solid to solid. The Fusion module as a module STEP:
`--module-step sensor_module_2_rotor.step --module-map solids/modules/fusion_sensor_module_2_rotor.map.json`.

## A real module: the module map

    {"format": "exo-module-map/1",
     "bodies": {"<top-level child label in the STEP>": "stator" | "rotor", ...},
     "rotor_screws_in_step": true | false}

Every top-level child of the STEP (the root itself for a STEP of one body) must be named, and
every name must be in the STEP; otherwise the build stops with one line naming them. With
`rotor_screws_in_step` false the builder draws its own rotor M3 heads. The witness replay names
a module STEP's bodies by the side the map gives them. A module STEP has no single stator
cylinder and no separate joint stop body: its axes and stops are NOT PERFORMED, so such a build
is never COMPLETE.

## Tests

    cd solids/tests && ../.venv/bin/python -m unittest discover

About 6 minutes (143 tests), no network. Synthetic dumps judged against analytic geometry and point
membership; the URDF package with yourdfpy and pinocchio (units, mesh frames, after a move, FK
against the robot URDF and against the STEP of a posed build) on three fixtures and on YAM,
Panda, SO-101 at gen-v0, gen-v2, gen-v3 from `scores/`; the clash witnesses of the reviews;
every check made to FAIL by a planted fault (`test_checks_fail.py`, `test_fix876.py`); the
outcomes and exit codes; the caption read back (pose kind, joints out of range, what floats,
pairs checked); the round 4 iiwa 14 dump with per-module stops (`fixtures/round4_kuka_iiwa14`,
copied from `checker/common/tests/fixtures/dumps_round4`). The section frames are compared with
`checker/common/ribbon.transported` when it imports.

## What is drawn

Per planned link, the operations of `BuildArmGen.build_link` in its order: the ribbon swept
along the dump's centre line with the section the scorer judges, the first segment's `n0`
carried along the path (made square to each straight, turned about the tangent by a recorded
`roll_rad`, turned with the tangent about each arc's axis; `tools/score_arm.transported`). Where
a dump's stored per-segment `n0` / `n1` differ from the carried frame (six gen-v0 links, 14 to 56
deg) the ribbon is drawn carried and the angle is reported per segment and junction, in the
summary and on the pictures. Then the rotor pad (or its chord outline) over the link's own pad
interval, the link stop block, the fused top (shoulder and 45 deg chamfer, revolved) and
journal, the landing plate (the dump's outline, exact arcs), then the cuts: four M3 holes,
counterbores, centre hole, boss recess, eight register sockets, three insert holes, the actuator
opening through the whole exclusion volume, the assembly mark. The end link (gen-v2, gen-v3):
pad over its own interval, stop, fused top, mount block (outline with its screw channels),
flange holes and dowel pin where the dump has them, index notch. The tool box (gen-v3) as a
separate translucent reference body. Per module, from the dump's module block and the module's
own stop record: stator, joint stop, rotor face, actuator, as separate bodies (`StandInModule`;
`StepModule` places a real module STEP instead). M3 screw heads: four rotor heads per built pad,
three insert heads under each built plate (`parts.head_provenance` says where the head shape
comes from per generator).

Numbers come from the dump; `exosolid/constants.py` lists the few taken from the pure-Python
modules, with the tags each was checked at (`tests/test_inputs.py`, class Provenance).

## What is not drawn

Fillets and rounds (the EXO-151 elbow rounds, the pad round, and the collar: the dump's
`collar` is the r 3 inside fillet where the ribbon enters the plate), joint number labels,
print-ready parts, the module's inner parts (bearing, rotor bottom, bolts) unless a module STEP
is given. A refused link or end link is left out and named.

## Checks

- `urdf_package`: the package loads in yourdfpy (meshes too, its own `validate`) and in
  pinocchio (model and collision geometry), with the robot's joint names in module order and one
  collision mesh per part.
- `device_fk_vs_robot`: pinocchio on the device URDF against pinocchio on the robot's URDF, at
  q = 0, the drawn pose, a probe pose and a mixed pose: the corners of every body's parts moved
  both ways, within 1e-6 mm and 1e-6 deg.
- `axes_vs_urdf`: per module, the stand-in stator's cylinder axis measured on the posed solid
  against the robot URDF's joint axis (pinocchio's world Jacobian) at three poses; the rotor face
  slide. A module whose stator shows no cylinder of the dump's radius is NOT PERFORMED (a stator
  enlarged from R27 to R27.2 now leaves the build not COMPLETE).
- `link_features`: journal and pad radius found by where they are (the pad above its stop
  block: a stop block wider than the pad is not the pad); holes one to one, on the axis, radius,
  ONE run of the bore over the planned depth, and a screw gauge (a cylinder 0.05 mm smaller than
  the hole over its planned depth, inset 0.05 mm at each end; shank holes and head counterbores,
  insert holes, flange holes, the dowel pin) that meets no material of the part (manifold3d on
  the part's mesh): an off-centre web, a web with a hole on the axis, a half web, a constriction,
  a web below a pocket all leave material in the gauge. A hole whose face runs past its planned
  depth is a plan finding.
- `ribbon_section`: per link the items W, T, turn and each junction. Plane sections at every
  segment in a frame transported HERE from the plan's own points (numpy, scipy `Rotation`), not
  the builder's frame rule (a 1 deg error shared by both read 0). W x T measured where the
  section loop is the ribbon alone (a rectangle, or clear of the pad and the plate). Where no
  section shows the ribbon alone, line probes: along the width and thickness directions through
  the centre line (thickness lines also at 0.5 and 0.9 of W/2 across, width lines at 0.75 of T/2)
  at 9 stations per segment, where the material holding the point ends on each side (build123d
  intersects the solid with the line), against W/2 and T/2: shorter where no planned cut is,
  longer where no planned end feature is, is a FAULT; at the planned face with no end feature
  under it, a reading; otherwise no reading there. A side with no reading anywhere is NOT
  APPLICABLE (the ribbon has no free face there). On the 41 links no section shows alone, the
  probes measure W on 34 and T on 32, and catch +0.2 mm and +2 mm width and -0.4 mm thickness on
  every one of them where the dimension is measured. The turn from the transported frame; each
  junction's step measured ACROSS it, the long side before and after carried to the junction by
  the centre line's own geometry, from sized sections, or from the ribbon's own face edges where
  both sides show them turned under 30 deg (past that the edges cannot be told apart: NOT
  PERFORMED); a side that shows no free ribbon face: NOT APPLICABLE. Every junction of the corpus
  is measured.
- `meshes`: every part's mesh is a closed manifold (manifold3d) within area x chord of its
  B-rep volume.
- `interference`: no pair NOT CHECKED. `stops`: per joint with a stop on the device, the built
  joint stop's arc, start, radii and z against the module's own record, and the carrier against
  it 0.25 deg inside (no overlap) and outside (overlap) each window end, so first contact falls at
  the planned window ends; a joint with no stop is NOT APPLICABLE.
- `module_order`, `urdf_sha256`.

## Poses and clashes

Poses: pinocchio's forward kinematics on the exported device URDF; the B-rep is moved by each
body's motion, each mesh placed by its body's placement. Default pose: the dump's
`planner_reference_pose_deg` (gen-v2 on); gen-v0 dumps carry none and are drawn at q = 0 (the
caption says so, and names the joints outside their robot URDF range there).

Clash poses (the report's `interference_coverage`, and a caption line): the drawn pose,
`--check-pose`s, a default SAMPLE inside each joint's window (every joint at 25, 50 and 75
percent of its window, then 9 poses drawn uniformly by `numpy.random.default_rng(876)`; one turn
where nothing bounds a joint), the collision witnesses the dump records (`planner_range_gate`:
single joints lost with their first touching pose, neighbour pairs and triples with a contact
pose, the reference pose when something touches there, `planner_interference`), and
`solids/witness_poses.json` (gen-v3 YAM at (0, 5, 5, -70, 0, 0) deg). The planner's touching
pairs are replayed on the solids at each witness. Sampled, not a proof of clearance.

At each pose every pair of parts is intersected by manifold3d on the meshes (build123d
tessellation, chord 0.01 mm and angle 0.05 rad on every part); no prefilter. The intended
contacts are data, `contacts.json`, one entry per pair: two bodies of one module may overlap by
what the module's own bodies overlap by construction (measured by manifold3d on the bodies as
the module source defines them, at q = 0, plus 0.01 mm3; 0 where they only touch); a link or end
link against the bodies of the module its rotor carries may overlap inside its journal and fused
top (class `intended`) and its stop block (class `stop contact`), each zone 0.01 mm larger than
the feature (0.05 deg at a stop block's edges). The class comes from the entry, never from a
part's kind or a zone's name. CLASH: 1 mm3 or more outside what the entry allows.

What the mesh numbers mean: manifold3d's exact overlap of the two meshes. Both error directions
are stated on every caption and in every report: an overlap thinner than about the chord can read
0 (a 0.0026 mm penetration, 1.25 mm3 true, reads 0), and two curved faces in exact contact can
read up to about their area x chord (a r 26 pin in its bore reads 4.13 mm3). So a row over the
line whose overlap is no thicker on average than the chord (2 x volume / its surface area) is
UNRESOLVED NEAR THE LINE, not a CLASH, and pairs on different bodies whose meshes do not overlap
but come within the chord (manifold3d `min_gap`) are listed per pose (`near_line`). No second
engine is run, and none overrules the mesh.

## Known limits (EXO-876, the last fix round)

- The clash sample is a sample: 12 poses plus the witnesses; a clash between them is not found.
- A thin overlap inside an intended pair's zone, or between two parts on one body, is not
  flagged near the line (min_gap is 0 or not asked there).
- The allowance of two module bodies is a volume: an overlap that moves while its volume stays
  under the allowance is not seen. With the stand-in module every such allowance is 0 except
  where a body sits inside another (the actuator in the stator).
- Line probes see W and T only where a ribbon face is free; on 7 links (W) and 9 links (T) of
  the corpus no face is, and a fault there does not change the solid. Probes and sections use
  the plan's straight and arc segments; a ribbon drawn by another rule is measured only by them.
- A module STEP: axes and stops NOT PERFORMED; the allowance of its bodies is measured on the
  STEP at q = 0, so an overlap the STEP itself has is allowed.
- The viewer's camera is chosen once per arm; joint origins on one line give no plane (then it
  looks along x).
