# solids: plan dump to B-rep solids, headless (EXO-633, fixed in EXO-713)

Reads a saved plan dump (`exo-plan-dump/1`, written by `tools/plan_dump.py`, the same file the
scorer judges) and builds the arm as real solids with an open kernel: build123d on
OpenCascade. No Fusion, no planner run. Out: a STEP assembly, PNG views, a JSON build report,
and a browser viewer.

## Install (once)

    solids/setup_venv.sh

It makes `solids/.venv` (Homebrew Python 3.13) with the pinned `requirements.txt` and puts
`solids/` on that venv's path. Nothing outside `solids/` is touched.

## Build one arm

    solids/.venv/bin/python -m exosolid scores/gen-v2__criteria-v0__scorer-3/dumps/yam.plan.json \
        --out solids/views/gen-v2__yam

Options: `--pose "A4=-25,A2=10"` (labels or URDF joint names, deg; or one value per joint
`"-12,0,0,-25,0,0"`, a negative first angle included), `--check-pose ...` (extra poses for the
interference check, repeatable), `--module-step <file> --module-map <map.json>` (a real module
STEP in the module frame instead of the stand-in; the map states which body rides the stator
and which the rotor, see below), `--no-render`, `--no-interference`, `--no-brep-check`,
`--no-auto-poses`, `--no-witnesses`. About 15 to 60 s per arm with the stand-in module.

Files in `--out`: `<tag>__<arm>.step` (one named, coloured part per link, end link, module
body, screw head and the tool box, grouped; the root's name says complete, PARTIAL or FAIL),
`<tag>__<arm>_{iso,iso_back,side,side_other,top,front,base,wrist}.png`,
`<tag>__<arm>.report.json`. A new run first removes the files of the same prefix, so an older
STEP never sits beside a newer failed run.

## Outcomes and exit codes

Every part the plan names is in the report's `inventory`, in one state: BUILT,
REFUSED_BY_PLANNER (the dump says so), BUILDER_FAILURE, INVALID_SOLID, NOT_DRAWN (screw heads
whose link was lost), NOT_IN_PLAN. Every check is PASS, FAIL or NOT_PERFORMED with its reason
(`checks`); a measurement that did not run is never shown as a zero error.

- 0: built; COMPLETE, or PARTIAL because the planner refused a part.
- 1: FAIL: a builder failure, an invalid solid, a failed own check (axes against the URDF,
  module order, URDF sha256, link features, meshes, stop brackets) or interference pairs NOT
  CHECKED. What could be built is written, marked partial; the last printed line starts `FAIL:`.
- 2: input the builder cannot read (format, status, units, required fields, finite numbers,
  joint references, frames that are not rotations, the URDF): one line `ERROR: ...`.
- 3: nothing to build: the dump's status is `running`, `crash` or `no_plan`.

Clashes are findings about the plan: reported, never a failure of the build.

## What every picture states

Generator tag and arm, the dump path; the pose drawn and whether it is the dump's reference pose
or q = 0 with no reference recorded; every joint outside its URDF range there; the dump's status
as it gives it; parts refused, failed, invalid or not drawn, by name, and what floats because a
link is missing; the module model (stand-in or the STEP used) and the screw heads' source; "no
fillets, no labels"; the build result; links whose stored section normals differ from the
carried frame; screw holes that other material of the part blocks. The same lines are in the
report's `caption`.

## Look at it in a browser

    solids/.venv/bin/python -m exosolid.view solids/views/gen-v2__yam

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
one; with the Fusion STEP it also compares solid to solid (placements, volumes, boxes,
one-sided differences, holes measured on the Fusion solids). The Fusion module as a module
STEP: `--module-step sensor_module_2_rotor.step --module-map solids/modules/fusion_sensor_module_2_rotor.map.json`.

## A real module: the module map

    {"format": "exo-module-map/1",
     "bodies": {"<top-level child label in the STEP>": "stator" | "rotor", ...},
     "rotor_screws_in_step": true | false}

Every top-level child of the STEP (the root itself for a STEP of one body) must be named, and
every name must be in the STEP; otherwise the build stops with one line naming them. With
`rotor_screws_in_step` false the builder draws its own rotor M3 heads.

## Tests

    solids/.venv/bin/python -m unittest discover -s solids/tests

About 30 s, no network. Synthetic dumps judged against analytic geometry and point membership
(twisted ribbon, carried frame, flange pattern, mount handedness, thin end pad, tool box,
bodies against an independent URDF chain, the assembly mark), the reviewers' interference
witnesses, the outcome and exit code rules, and three fixtures copied from `scores/` into
`tests/fixtures/` (gen-v2 SO-101, gen-v3 YAM, gen-v0 Panda link_45 with its URDFs). The
section frames are compared with `checker/common/ribbon.transported` when it imports.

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
print-ready parts, robot meshes, the module's inner parts (bearing, rotor bottom, bolts)
unless a module STEP is given. A refused link or end link is left out and named.

## Checks measured on the solids

Module axes against a separate URDF reader (drawn pose, q = 0, a probe pose); journal and pad
radius found by where they are (z band), not by their radius; holes matched one to one, on the
axis, radius and axial extent measured (a hole whose face runs past its planned depth is a plan
finding: other material of the part blocks the screw); plate faces in the plate frame; the
ribbon section at three stations of every segment (plane sections: size, and its turn from the
carried frame; junction steps); stop brackets. What comes from the dump's own vectors is named
`dump_...` in the report.

## Kinematics

The planner's own model (`rangegate.motions`): body k turns with joints 1..k by the product
of exponentials about the URDF axes at q = 0. Default pose: the dump's
`planner_reference_pose_deg` (gen-v2 on); gen-v0 dumps carry none and are drawn at q = 0
(the caption says so, and names the joints outside their range there).

## Interference

Poses: the drawn pose, `--check-pose`s, every joint at 25, 50, 75 percent of its window, the
collision witnesses the dump records (`planner_range_gate`: single joints lost with their first
touching pose, neighbour pairs and triples with a contact pose, the reference pose when
something touches there, `planner_interference`), and `solids/witness_poses.json` (gen-v3 YAM at
(0, 5, 5, -70, 0, 0) deg, Codex EXO-661). At each, the planner's touching pairs are replayed on
the solids.

A pair is checked when the boxes of its two meshes, padded by 2 x chord, meet; the report lists
the checked pairs per pose. A part whose mesh is not a closed manifold, or whose mesh volume is
off its B-rep volume by more than area x chord, makes its pairs NOT CHECKED (the run fails).
Per pair: the mesh boolean (manifold3d on the kernel's tessellation, chord 0.01 mm) with a band
of the overlap's surface area x chord; where the meshes overlap or come within 2 x chord,
OpenCascade's B-rep boolean. When they agree within the band the B-rep number is kept; when
they disagree the larger is kept and both are reported (the B-rep boolean returned 0 mm3 for a
real 941 mm3 overlap of nearly coplanar faces, YAM gen-v0 joint4 -25 deg; the mesh misses
penetrations under the chord). So a pin in its matching bore is contact, a 1.25 mm3 penetration
is kept. The part of an overlap inside a design zone found by geometry (the bearing room of a
module against the link its rotor carries, the module envelope from `module_profile` for two
bodies of one module) is the design; the rest is a finding. CLASH: 1 mm3 or more outside any
design zone.
