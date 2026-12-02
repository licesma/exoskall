# xArm 6 robot meshes (UFACTORY): source

The robot's own link meshes, for the robot self-collision model
(`checker.common.robot_collision.RobotMeshModel`): rule 3's software half (3b) and rule 4's
targets. Data only: nothing here is executed.

- Upstream: https://github.com/xArm-Developer/xarm_ros2, `xarm_description/meshes/xarm6/visual/` (link_base and link1 to link5: the URDF names these for <collision> and <visual> alike) and `xarm_description/meshes/end_tool/collision/end_tool.stl` (link6's <collision>)
- Commit: `ac736c92b02de7ca7e0be6f737d77d46707464d8` (2026-10-20), the commit the corpus entry `xarm6` names for `arms/xarm6/xarm6.urdf`.
- Licence: BSD-3-Clause, "Copyright (c) 2018, UFACTORY Inc." (the repository's LICENSE, copied here as `LICENSE`). It permits redistribution with the notice kept.
- Fetched 2026-12-01 (EXO-851) from `https://raw.githubusercontent.com/xArm-Developer/xarm_ros2/<commit>/<path>`;
  byte for byte, nothing edited (2.5 MB, metres).

## Files

| file | bytes | sha256 | URDF link |
|---|---|---|---|
| link_base.stl | 123284 | d3d61f2888bc39eecb8583babc7dddccb92f2ccd55aa32cd6f1dce6193feb3b6 | link_base |
| link1.stl | 188084 | 103a81f9f00c217247f8b6c8f19b3afcbc9288852082389044d88a4a321cd8cd | link1 |
| link2.stl | 1305984 | 20ef55e34f8a63bb65108ed3134c4b22d911b55cd496ca5562b3978cba88ac77 | link2 |
| link3.stl | 212484 | f1503bc0c1fe8d39f4c509dba7288d9130954a35a1bcbaa0fca95d083fed3ffe | link3 |
| link4.stl | 228984 | 2a9952085fef91045380dac9825d9ad5a75867196933bc2cb1c3a635c23b0b7e | link4 |
| link5.stl | 383034 | bfca01aae4255803ba2f5391c93836b91e1761e069275e38a9656ff2d53f45a4 | link5 |
| end_tool.stl | 13084 | e06112781cdd615b7df536569f50addb445a6f4b4acced6d53b0742018b6c768 | link6 |
| LICENSE | 1538 | 685e81e0cd30124e24e834ea2bf39bfead4efc9907d021bc9d1ae0f2dcea1431 |  |

## Not copied

- `xarm6/visual/link6.stl` (129884 bytes, sha256
  b90cb1b373e65c035d7965bde92f4e2aedacdbbd57785a9018cd996b6b0b688e): link6's <visual>; its
  <collision>, `end_tool.stl`, is the one the checker reads.
- `xarm6/visual/link_base_white.dae` (another colour of the base).

Nothing of the arm is left out: this URDF has no gripper (complete).

## Checked (EXO-851)

Frames: every joint axis passes through both meshes it joins, the spans meeting with
gaps of at most 1.5 mm; each link's mesh spans its joint-to-joint length (link2 289.5,
link3 351.2, link5 123.2 mm). At the URDF zero no two links two or more apart in the chain
have crossing surfaces.

## Self-collision (EXO-851)

In 2,000 uniform samples (rule 4's draw box, seed 1) 190 collide: 0.095 (95 % 0.083 to
0.109). Pairs (samples): link_base x link5 125, link_base x link4 123, link1 x link5 80,
link1 x link4 78, link_base x link6 51, link1 x link6 38, link_base x link3 20. UFACTORY's
MoveIt configuration (xarm_moveit_config/srdf/_xarm6_macro.srdf.xacro) enables all of them
but link2 x link4 (2 samples), which it disables as "Never" (its own sampling, not a
documented exclusion, so tested here as the Panda's "Never" pairs are). No
`disabled_pairs.json`.

## Use

    python3 -I checker/run.py --dump D --robot-meshes xarm6=checker/common/robot_models/xarm6

or `checker.common.robot_models.mesh_dir('xarm6')` in code (`load_arm` takes it by default).
