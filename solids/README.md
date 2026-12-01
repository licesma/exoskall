# solids: plan dump to B-rep solids, headless (EXO-633)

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
`"0,0,0,-25,0,0"`), `--check-pose ...` (extra poses for the interference check, repeatable),
`--module-step <file>` (a real module STEP in the module frame instead of the stand-in),
`--no-render`, `--no-interference`, `--no-brep-check`, `--no-auto-poses`. About 20 to 60 s per
arm with the stand-in module.

Files in `--out`: `<tag>__<arm>.step` (one named, coloured part per link, end link, module
body, screw head and the tool box, grouped), `<tag>__<arm>_{iso,iso_back,side,side_other,
top,front,base,wrist}.png`, `<tag>__<arm>.report.json`.

## Look at it in a browser

    solids/.venv/bin/python -m exosolid.view solids/views/gen-v2__yam

Starts the OCP CAD viewer server (`ocp_viewer`, three-cad-viewer) on port 3939 if none runs,
opens the page, sends the STEP: part tree with visibility per part, clipping planes, measure
tools. Works offline (the page and its JavaScript are in the installed package); only the
optional Studio tab fetches environment maps from polyhaven.org.

## Compare with the Fusion build of EXO-472 (YAM, gen-v0)

    solids/.venv/bin/python -m exosolid.fusionref scores/gen-v0__criteria-v0/dumps/yam.plan.json \
        --screenshots gento_luna/exo/screenshots --out solids/views/fusion_compare_yam_gen-v0 \
        [--fusion-step <yam arm exo472 STEP>]

Re-renders the 18 EXO-472 screenshots with the same cameras and puts each under the Fusion
one; with the Fusion STEP it also compares solid to solid (placements, volumes, boxes,
one-sided differences, holes measured on the Fusion solids).

## Tests

    solids/.venv/bin/python -m unittest discover -s solids/tests

Fast (under 10 s), no network.

## What is drawn

Per planned link, the operations of `BuildArmGen.build_link` in its order: the ribbon swept
along the dump's centre line with the dump's own section frames (a line is extruded from
`n0`; a line with `roll_rad` is lofted through sections turned about the tangent; an arc is
the section revolved about the arc axis, so `n` turns with the tangent), the rotor pad (or
its chord outline), the link stop block, the fused top (shoulder and 45 deg chamfer,
revolved) and journal, the landing plate (the dump's outline, exact arcs), then the cuts:
four M3 holes, counterbores, centre hole, boss recess, eight register sockets, three insert
holes, the actuator opening through the whole exclusion volume, the assembly mark. The end
link (gen-v2, gen-v3): pad, stop, fused top, mount block (outline with its screw channels),
flange holes and dowel pin where the dump has them, index notch. The tool box (gen-v3) as a
separate translucent reference body. Per module, from the dump's module block: stator,
joint stop, rotor face, actuator box, as separate bodies (`StandInModule`; `StepModule`
places a real module STEP instead). The screw heads the planner models (four rotor M3 heads
per pad, three insert heads under each plate).

Numbers come from the dump; `exosolid/constants.py` lists the few taken from the pure-Python
modules (all equal at gen-v0 .. gen-v3 and HEAD; a test checks it).

## What is not drawn

Fillets and rounds (the EXO-151 elbow rounds, the pad round, and the collar: the dump's
`collar` is the r 3 inside fillet where the ribbon enters the plate), joint number labels,
print-ready parts, robot meshes, the module's inner parts (bearing, rotor bottom, bolts)
unless a module STEP is given. A refused link or end link is left out and listed in the
report's `missing`.

## Kinematics

The planner's own model (`rangegate.motions`): body k turns with joints 1..k by the product
of exponentials about the URDF axes at q = 0. Default pose: the dump's
`planner_reference_pose_deg` (gen-v2 on); gen-v0 dumps carry none and are drawn at q = 0.

## Interference

Every pair of posed parts whose boxes meet, as a mesh boolean (manifold3d on the kernel's
tessellation, chord 0.01 mm), with OpenCascade's B-rep boolean beside it. The mesh number is
the one used: the B-rep boolean returned 0 mm3 for a real 941 mm3 overlap of two faces that
are coplanar after a pose (YAM gen-v0, joint4 -25 deg; Fusion and a point count agree with
the mesh). Overlaps that are the module's design (stator and actuator of one module, the
rotor end in the stand-in stator's bearing room) are labelled, not counted as clashes.
