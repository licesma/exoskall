# solids: plan dump to B-rep solids, headless (EXO-633, EXO-713, EXO-816)

Reads a saved plan dump (`exo-plan-dump/1`, written by `tools/plan_dump.py`, the same file the
scorer judges) and builds the arm as real solids with an open kernel: build123d on
OpenCascade. No Fusion, no planner run. Out: a STEP assembly, the device as a URDF package
(one mesh per part), PNG views, a JSON build report, and two browser viewers.

## Which tool does which job (EXO-816: a standard tool wherever one exists)

| job | standard tool | ours, and why no tool can do it |
|---|---|---|
| plan dump to solids | build123d on OpenCascade | `dump.py`, `parts.py`, `geom.py`, `build.py`: no tool reads our plan format |
| exchange format | URDF (urdfdom, yourdfpy), STL by trimesh, STEP by OpenCascade | `export.py`: which part rides which body, the joint lines from the dump |
| forward kinematics, poses | pinocchio, on the exported URDF and on the robot URDF | `pose.py`: the pose text, labels to joint names, the out-of-range list |
| URDF validation | yourdfpy and pinocchio load it (also after a move) | nothing |
| clash volumes | manifold3d (exact booleans on the meshes), every pair | `clash.py`: the 1 mm3 verdict, NOT CHECKED for an open mesh |
| which contacts are intended | none | `contacts.py`: the design's zones, written as data (`contacts.json`) |
| meshes | OpenCascade BRepMesh, welded by manifold3d `Mesh64.merge` | `meshes.tessellate`: re-meshes a face BRepMesh leaves empty (build123d's tessellate drops it and the mesh opens) |
| measuring the solid | OpenCascade (faces, sections, point classifier) | `check.py`: what to measure and the tolerances (holes, sections, axes, stops) |
| joint sliders, robot beside | viser's URDF visualizer (ViserUrdf on yourdfpy) | `sliders.py`: finding the builds, the robot mesh sources, pose buttons, notes |
| robot meshes | the YAM STLs in the repo; robot_descriptions (Panda), pinned | the commit from `arms/franka_panda/SOURCE.md` |
| B-rep viewing, measuring | OCP CAD Viewer | `view.py`: picks the STEP the newest report names |
| pictures | pyvista (VTK) | `render.py`: cameras and captions |

Retired in EXO-816 (lines of the functions in 86a05cc, 381 in all): `urdf.py`, the own URDF
reader and chain (89); the own kinematics in `pose.py` (`Kinematics`, `compose`, `apply`: 52);
in `check.py` the clash engine with its box prefilter, the OpenCascade boolean cross-check, the
per-pair uncertainty band and the label rules for design and stop contacts (`interference`,
`_pair`, `common`, `pair_zone` and helpers: 220); the own vertex weld `meshes.merge` (20,
replaced by manifold3d `Mesh64.merge` at the same 1e-5 mm). Also the automatic 25, 50, 75
percent poses and the options `--no-brep-check` and `--no-auto-poses`.

## Install (once)

    solids/setup_venv.sh

It makes `solids/.venv` (Homebrew Python 3.13) with the pinned `requirements.txt` and puts
`solids/` on that venv's path. Nothing outside `solids/` is touched. Added in EXO-816, one line
each: `pin` (pinocchio: forward kinematics of the device and of the robot), `yourdfpy` (the
second URDF reader; viser draws through it), `viser` (the slider viewer), `robot_descriptions`
(the Panda's meshes by pinned commit), `trimesh` (writes the STL meshes; comes with the two
before). viser needs websockets below 17 and rich below 15: the venv has websockets 16.1.1 and
rich 14.3.4 (was 17.4 and 15.0.0); ocp_viewer accepts websockets 16.

## Build one arm

    solids/.venv/bin/python -m exosolid scores/gen-v3__criteria-v0__scorer-3/dumps/yam.plan.json \
        --out solids/views/gen-v3__yam

Options: `--pose "A4=-25,A2=10"` (labels or URDF joint names, deg; or one value per joint
`"-12,0,0,-25,0,0"`, a negative first angle included), `--check-pose ...` (extra poses for the
clash check, repeatable), `--module-step <file> --module-map <map.json>` (a real module STEP in
the module frame instead of the stand-in; the map states which body rides the stator and which
the rotor, see below), `--no-render`, `--no-interference`, `--no-witnesses`, `--prefix`.
About 15 to 40 s per arm with the stand-in module.

Files in `--out`: `<tag>__<arm>.step` (one named, coloured part per link, end link, module
body, screw head and the tool box, grouped; the root's name says complete, PARTIAL, FAIL or
not all checked), `<tag>__<arm>_urdf/` (the device URDF package, below),
`<tag>__<arm>_{iso,iso_back,side,side_other,top,front,base,wrist}.png`,
`<tag>__<arm>.report.json`. A run first removes the outputs of its prefix, also when the input
cannot be read: with `--prefix` that prefix; without, the prefix the file still names, else
every builder output in `--out`. So an older STEP never sits beside a newer failed run.

## Outcomes and exit codes

Every part the plan names is in the report's `inventory`, in one state: BUILT,
REFUSED_BY_PLANNER (the dump says so), BUILDER_FAILURE, INVALID_SOLID, NOT_DRAWN (screw heads
whose link was lost), NOT_IN_PLAN. Every check is PASS, FAIL or NOT_PERFORMED with its reason
(`checks`); a check that raised is NOT_PERFORMED with `error: true`.

- 0: built and either COMPLETE (every check performed and passed), PARTIAL (the planner refused
  a part), or `BUILT, NOT ALL CHECKS PERFORMED: <check (why)>` (an option such as
  `--no-interference`, or nothing measurable, such as a ribbon fused with its pad and plate over
  its whole length). Never COMPLETE with a check not performed.
- 1: FAIL: a builder failure, an invalid solid, a failed check (meshes, the URDF package, the
  device FK against the robot, axes against the robot URDF, module order, URDF sha256, link
  features, ribbon section, clash pairs NOT CHECKED, stop brackets) or a check that raised. The
  failures of the other links are kept. What could be built is written, marked partial; the
  last printed line starts `FAIL:`.
- 2: input the builder cannot read (format, status, units, required fields, finite numbers,
  joint references, frames that are not rotations, the URDF): one line `ERROR: ...`.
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
- Limits: the device's own stop window (`planner_stop_windows_deg`, else `planner_limits_rad`,
  else the robot's range); the robot's limits, effort and velocity beside it (a comment and the
  manifest).
- Units: metres and radians, meshes in metres in their link's frame (each link frame is
  world-aligned at q = 0 with its origin on its joint line; the mesh is the part's tessellation
  with the inverse rest transform applied). Converted once, in `export.py`.
- A refused or lost link leaves the chain disconnected: the modules after it stay at their
  planned frames; the manifest (`disconnected`), a comment in the URDF and the viewer say so.
- `manifest.json`: dump path and sha256, URDF sha256, builder commit, robot URDF and sha256,
  per part its body, link, mesh file and sha256, mesh status and volumes; what is omitted; the
  reference and witness poses. `contacts.json`: the intended contacts (below).
- Load it: `yourdfpy.URDF.load(path)`; `pin.buildModelFromUrdf(path)`, and for the meshes
  `pin.buildGeomFromUrdf(model, path, pin.GeometryType.COLLISION, package_dirs=[folder])`
  (pinocchio resolves relative mesh paths through `package_dirs`). Every build loads it in both
  and checks the joint names and the mesh count (`checks.urdf_package`).

## Joint sliders, the robot beside the device

    solids/.venv/bin/python -m exosolid.sliders [--views solids/views] [--port 8080] \
        [--arm yam --version gen-v3 --pose "A2=40,A3=60,A4=-40" --overlay]

viser's URDF visualizer in the browser (http://127.0.0.1:8080). Choose the arm and generator
version among the builds present (every `<views>/*/*_urdf/manifest.json`). One slider per joint,
in deg, inside the device's stop window; buttons for the dump's reference pose and each recorded
witness pose (a pose outside a window is drawn exactly, and the page says the sliders clamp).
The robot beside the device (or overlaid: a checkbox), driven by the same joint names, for YAM
(the six STLs of `checker/common/robot_models/yam`, read only; the gripper and fingertips have
none) and the Panda (`robot_descriptions` at the commit `arms/franka_panda/SOURCE.md` names,
cloned once into `~/.cache/robot_descriptions` or `$ROBOT_DESCRIPTIONS_CACHE`, about 540 MB).
Other arms: the device alone, and the page says so. The overlay is for the eye: the device sits
on the robot's own axes, so device and robot overlap by construction; it is no collision check.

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
a module STEP's bodies by the side the map gives them.

## Tests

    cd solids/tests && ../.venv/bin/python -m unittest discover

About 2 minutes, no network. Synthetic dumps judged against analytic geometry and point
membership; the URDF package with yourdfpy and pinocchio (units, mesh frames, after a move, FK
against the robot URDF and against the STEP of a posed build) on three fixtures and on YAM,
Panda, SO-101 at gen-v0, gen-v2, gen-v3 from `scores/`; the clash witnesses of the reviews;
every check made to FAIL by a planted fault (`test_checks_fail.py`); the outcomes and exit
codes; the caption read back (pose kind, joints out of range, what floats). The section frames
are compared with `checker/common/ribbon.transported` when it imports.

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
separate translucent reference body. Per module, from the dump's module block: stator, joint
stop, rotor face, actuator, as separate bodies (`StandInModule`; `StepModule` places a real
module STEP instead). M3 screw heads: four rotor heads per built pad, three insert heads under
each built plate (`parts.head_provenance` says where the head shape comes from per generator).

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
- `axes_vs_urdf`: each stand-in stator's cylinder axis measured on the posed solid against the
  robot URDF's joint axis (pinocchio's world Jacobian) at three poses; the rotor face slide.
- `link_features`: journal and pad radius found by where they are; holes one to one, on the
  axis, radius and ONE run of the bore over the planned depth (a web of material across a bore,
  or two blind holes from opposite sides, is not a clear bore; air between two faces of a bore
  joins them); plate faces; end link flange, pin, mount face. A hole whose face runs past its
  planned depth is a plan finding.
- `ribbon_section`: plane sections at every segment; W x T measured where the section loop is
  the ribbon alone (a rectangle, or clear of the pad and the plate); the turn from the carried
  frame; each junction's step measured ACROSS it, the long side before and after carried to the
  junction by the centre line's own geometry. A link where no section shows the ribbon alone is
  named: W x T NOT MEASURED, and the build is not COMPLETE.
- `meshes`: every part's mesh is a closed manifold (manifold3d) within area x chord of its
  B-rep volume.
- `interference`: no pair NOT CHECKED. `stops`: each stop bracket closes 0.25 deg past the
  window ends and is open 0.25 deg inside.
- `module_order`, `urdf_sha256`.

## Poses and clashes

Poses: pinocchio's forward kinematics on the exported device URDF; the B-rep is moved by each
body's motion, each mesh placed by its body's placement. Default pose: the dump's
`planner_reference_pose_deg` (gen-v2 on); gen-v0 dumps carry none and are drawn at q = 0 (the
caption says so, and names the joints outside their robot URDF range there).

Clash poses: the drawn pose, `--check-pose`s, the collision witnesses the dump records
(`planner_range_gate`: single joints lost with their first touching pose, neighbour pairs and
triples with a contact pose, the reference pose when something touches there,
`planner_interference`), and `solids/witness_poses.json` (gen-v3 YAM at (0, 5, 5, -70, 0, 0)
deg). The planner's touching pairs are replayed on the solids at each witness.

At each pose every pair of parts is intersected by manifold3d on the meshes (OpenCascade
tessellation, chord 0.01 mm, angle 0.05 rad); no prefilter. The intended contacts are data,
`contacts.json`, one entry per pair with the zones where its overlap is the design: two bodies
of one module, the module envelope (`module_profile` revolved); a module's bodies against the
link its rotor carries, the bearing room; a link with a stop block against its module's joint
stop, the stop block itself. Only the part of an overlap inside the zones is the design (or a
stop contact); the rest is a finding. CLASH: 1 mm3 or more outside the zones. A part whose
mesh is not a closed manifold makes its pairs NOT CHECKED (the run fails).

What the mesh numbers mean: manifold3d's exact overlap of the two meshes. An overlap thinner
than about the chord can read 0 (a 0.0026 mm penetration, 1.25 mm3 true, reads 0), and two
curved faces in exact contact can read up to about their area x chord (a r 26 pin in its bore).
No band and no second engine: the chord is stated.
