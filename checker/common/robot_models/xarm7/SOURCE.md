# xArm 7 robot meshes (UFACTORY): source

The robot's own link meshes, for the robot self-collision model
(`checker.common.robot_collision.RobotMeshModel`): rule 3's software half (3b) and rule 4's
targets. Data only: nothing here is executed.

- Upstream: https://github.com/xArm-Developer/xarm_ros2, `xarm_description/meshes/xarm7/visual/` (link_base and link1 to link6: the URDF names these for <collision> and <visual> alike) and `xarm_description/meshes/end_tool/collision/end_tool.stl` (link7's <collision>: a 260-triangle simplification of link7.stl, same extent)
- Commit: `ac736c92b02de7ca7e0be6f737d77d46707464d8` (2026-10-20), the commit the corpus entry `xarm7` names for `arms/xarm7/xarm7.urdf`.
- Licence: BSD-3-Clause, "Copyright (c) 2018, UFACTORY Inc." (the repository's LICENSE, copied here as `LICENSE`). It permits redistribution with the notice kept.
- Fetched 2026-12-01 (EXO-851) from `https://raw.githubusercontent.com/xArm-Developer/xarm_ros2/<commit>/<path>`;
  byte for byte, nothing edited (1.8 MB, metres).

## Files

| file | bytes | sha256 | URDF link |
|---|---|---|---|
| link_base.stl | 304784 | cf52275a913a0977595f5d12373f06583513e26fe18b8cf2827c74da94a4f0be | link_base |
| link1.stl | 184184 | 34b541122df84d2ef5fcb91b715eb19659dc15ad8d44a191dde481f780265636 | link1 |
| link2.stl | 225584 | 61e641cd47c169ecef779683332e00e4914db729bf02dfb61bfbe69351827455 | link2 |
| link3.stl | 237084 | 9e2798e7946dd70046c95455d5ba96392d0b54a6069caba91dc4ca66e1379b42 | link3 |
| link4.stl | 243684 | c757fee95f873191a0633c355c07a360032960771cabbd7593a6cdb0f1ffb089 | link4 |
| link5.stl | 229084 | 715ad5787c5dab57589937fd47289882707b5e1eb997e340d567785b02f4ec90 | link5 |
| link6.stl | 399384 | 85b320aa420497827223d16d492bba8de091173374e361396fc7a5dad7bdb0cb | link6 |
| end_tool.stl | 13084 | e06112781cdd615b7df536569f50addb445a6f4b4acced6d53b0742018b6c768 | link7 |
| LICENSE | 1538 | 685e81e0cd30124e24e834ea2bf39bfead4efc9907d021bc9d1ae0f2dcea1431 |  |

## Not copied

- `xarm7/visual/link7.stl` (231684 bytes, sha256
  97115d848fbf802cb770cd9be639ae2af993103b9d9bbb0c50c943c738a36f18): link7's <visual>; its
  <collision>, `end_tool.stl`, is the one the checker reads.

Nothing of the arm is left out: this URDF has no gripper (complete).

## Checked (EXO-851)

Frames: every joint axis passes through both meshes it joins, the spans meeting with
gaps of at most 1.5 mm; each link's mesh spans its joint-to-joint length (link2 293.0,
link3 52.5, link4 351.2, link6 123.2 mm, the xArm 7 kinematic parameters). At the URDF zero no
two links two or more apart in the chain have crossing surfaces.

## Self-collision (EXO-851)

In 2,000 uniform samples (rule 4's draw box, seed 1) 148 collide: 0.074 (95 % 0.063 to
0.086). Pairs (samples): link1 x link6 86, link1 x link5 71, link2 x link5 63, link_base x
link6 50, link2 x link4 46, link2 x link6 46, link1 x link7 38. UFACTORY's MoveIt
configuration (xarm_moveit_config/srdf/_xarm7_macro.srdf.xacro, same commit) enables every
pair found. No `disabled_pairs.json`.

## Use

    python3 -I checker/run.py --dump D --robot-meshes xarm7=checker/common/robot_models/xarm7

or `checker.common.robot_models.mesh_dir('xarm7')` in code (`load_arm` takes it by default).
