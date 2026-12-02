# LBR iiwa 7 R800 robot meshes (iiwa_stack, via differentiable-robot-model): source

The robot's own link meshes, for the robot self-collision model
(`checker.common.robot_collision.RobotMeshModel`): rule 3's software half (3b) and rule 4's
targets. Data only: nothing here is executed.

- Upstream: https://github.com/facebookresearch/differentiable-robot-model, `diff_robot_data/kuka_iiwa/meshes/iiwa7/collision/` (the meshes the URDF's
  <collision> elements name). KUKA publishes no redistributable meshes; these files are
  byte for byte iiwa_stack's (IFL-CAMP/iiwa_stack @44f9d13, iiwa_description/meshes/iiwa7/
  collision/, same git blob for all eight)
- Commit: `d7bd1b3b8ef1d6dabe9b68474a622185c510e112` (2022-04-22), the commit the corpus entry `kuka_iiwa7` names for `arms/kuka_iiwa7/iiwa7.urdf`.
- Licence: MIT, "Copyright (c) Facebook, Inc. and its affiliates" (the repository's LICENSE,
  copied as `LICENSE`), over iiwa_stack's BSD-2-Clause (TU Munich 2016-2019, its LICENSE at
  44f9d13c1b444d5dc9fd3e43ba60b7d3b2ea2bbb copied as `iiwa_stack.LICENSE`). Both permit
  redistribution with the notices kept.
- Fetched 2026-12-01 (EXO-851) from `https://raw.githubusercontent.com/facebookresearch/differentiable-robot-model/<commit>/<path>`;
  byte for byte, nothing edited (3.1 MB, metres).

## Files

| file | bytes | sha256 | URDF link |
|---|---|---|---|
| link_0.stl | 464934 | c34032c80481e163cba7f18a105bd6379fbb6a829d362d834500e3486e41b710 | iiwa_link_0 |
| link_1.stl | 193684 | abc2f56d710d0c235093772f67bf66cd70ee1dbaabb215eeeadf9ebe1af8c91e | iiwa_link_1 |
| link_2.stl | 422184 | f6e1626424e9172161c4830eca09d9bd23f7c7571eab8e84e77fd28913834f40 | iiwa_link_2 |
| link_3.stl | 231084 | 0b8f8382ffccadcc05c73dcb0727b7217505ae8105adfe7a15e83173c2b862d4 | iiwa_link_3 |
| link_4.stl | 423984 | dbf6666c08a1fea57463075f261f2ab3eebf45f764e1ad104ff076ec4f1f51c7 | iiwa_link_4 |
| link_5.stl | 220784 | 485d39c71a5528a4d504a8e81a94ef299c1fa5f51f6807abb0b4ea9dcfb68869 | iiwa_link_5 |
| link_6.stl | 484584 | df125a61e2862e6716896d88d2b929c2daa91b26233df9ecb98d4b2a2c90b3e1 | iiwa_link_6 |
| link_7.stl | 653684 | 09bcb05bc0f47074fd64c3d9a0546fe013ace0939b0dcb7b8588b6af06914637 | iiwa_link_7 |
| LICENSE | 1085 | a80c79b8f80e824c8ea0612b7abadb9c92c48673cf0adc20b2a7f43e2b19faa0 |  |
| iiwa_stack.LICENSE | 1723 | 4ceec29940f830f15aaf9ba4c55aeac185ce6ec164e59547b41d7d6d28b2d5ee |  |

## Not copied

- `meshes/iiwa7/visual/*.stl` (the URDF's <visual> meshes, 9.5 MB).

Nothing of the arm is left out: this URDF has no tool (complete).

## Checked (EXO-851)

Frames: every joint axis passes through both meshes it joins, the spans meeting within
0.5 mm; each link's mesh spans its joint-to-joint length (190.0, 210.0, 190.0, 210.0 mm, the
iiwa 7 R800 offsets). At the URDF zero no two links two or more apart in the chain have
crossing surfaces.

## Self-collision (EXO-851)

In 2,000 uniform samples (rule 4's draw box, seed 1) 4 collide: 0.002 (95 % 0.0008 to
0.0051). Pairs (samples): iiwa_link_0 x iiwa_link_5 3, iiwa_link_0 x iiwa_link_6 3.
iiwa_stack's MoveIt configuration (iiwa_moveit/config/iiwa7.srdf @44f9d13) enables both.
No `disabled_pairs.json`.

## Use

    python3 -I checker/run.py --dump D --robot-meshes kuka_iiwa7=checker/common/robot_models/kuka_iiwa7

or `checker.common.robot_models.mesh_dir('kuka_iiwa7')` in code (`load_arm` takes it by default).
