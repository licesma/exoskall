# Rizon 4 robot meshes (Flexiv): source

The robot's own link meshes, for the robot self-collision model
(`checker.common.robot_collision.RobotMeshModel`): rule 3's software half (3b) and rule 4's
targets. Data only: nothing here is executed.

- Upstream: https://github.com/flexivrobotics/flexiv_description, `meshes/Rizon4/collision/` (the meshes the URDF's <collision> elements name: coarse
  hulls of 50 to 62 triangles)
- Commit: `2fc4f62329fa95e0280b7a1e45c4392397b401fb` (2026-11-16), the commit the corpus entry `flexiv_rizon4` names for `arms/flexiv_rizon4/rizon4.urdf`.
- Licence: Apache-2.0 (the repository's LICENSE, copied here as `LICENSE`; no NOTICE file
  upstream). Apache-2.0 permits redistribution with the licence included.
- Fetched 2026-12-01 (EXO-851) from `https://raw.githubusercontent.com/flexivrobotics/flexiv_description/<commit>/<path>`;
  byte for byte, nothing edited (0.03 MB, metres).

## Files

| file | bytes | sha256 | URDF link |
|---|---|---|---|
| link0.stl | 2584 | 9238a0f8f81c932d176817f8d82dd0826f7821a343a518c9d65bd5eb676329bb | base_link |
| link1.stl | 2684 | 31975c916fbf47b222da29d47d5232d731c8a11cac4bf90dd7bc284d02029976 | link1 |
| link2.stl | 3184 | 8e2d6386918c643435123eaf3bb5cfff6bcc0a6a9d13a274232194f671dac5b1 | link2 |
| link3.stl | 2784 | 7b8ccb311a38cad76874040b8d35169b475f33c3bc9117565094ebbccb5db8ae | link3 |
| link4.stl | 2984 | c400b13596476f3487548d5059c48538c1d3a391bdbae038f8acb6620b04fa48 | link4 |
| link5.stl | 3084 | d2dcdaa26c69369f307315302b79bccf03f75dfed3dd7c0a0b2aa8f2274237ab | link5 |
| link6.stl | 3084 | 7fce86febde979d5a609e07af303b3a6457c42fd28716e6e34d1e95f5e02b640 | link6 |
| link7.stl | 2984 | ea7f3b31e500a41d19c5ef1ac35d570d445baebef35eaae691df2f33886a0111 | link7 |
| LICENSE | 11357 | c71d239df91726fc519c6eb72d318ec65820627232b2f796219e87dcf35d0ab4 |  |

## Not copied

- `meshes/Rizon4/visual/*.obj` (the URDF's <visual> meshes, OBJ).

Nothing of the arm is left out: this URDF has no tool (complete).

## Checked (EXO-851)

Frames: every joint axis passes through both meshes it joins; the coarse hulls leave gaps
of up to 6.2 mm or overlap by up to 12.2 mm along the axis at a joint; each link's mesh spans
its joint-to-joint length (212.1, 208.0, 193.4, 197.6, 192.4, 132.9 mm). At the URDF zero no
two links two or more apart in the chain have crossing surfaces.

## Self-collision (EXO-851)

In 2,000 uniform samples (rule 4's draw box, seed 1) 45 collide: 0.0225 (95 % 0.017 to
0.030). Pairs (samples): link1 x link6 18, base_link x link6 15, base_link x link5 12, link2 x
link6 12, link1 x link7 11, link2 x link7 11. Flexiv's MoveIt configuration
(flexivrobotics/flexiv_ros2 @a165e88, flexiv_moveit_config/srdf/flexiv_macro.srdf.xacro)
enables them all but base_link x link4 (1 sample), disabled as "Never" (its sampling, not a
documented exclusion: tested). No `disabled_pairs.json`.

## Use

    python3 -I checker/run.py --dump D --robot-meshes flexiv_rizon4=checker/common/robot_models/flexiv_rizon4

or `checker.common.robot_models.mesh_dir('flexiv_rizon4')` in code (`load_arm` takes it by default).
