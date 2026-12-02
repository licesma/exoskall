# FR3 robot meshes (Franka Robotics): source

The robot's own link meshes, for the robot self-collision model
(`checker.common.robot_collision.RobotMeshModel`): rule 3's software half (3b) and rule 4's
targets. Data only: nothing here is executed.

- Upstream: https://github.com/frankarobotics/franka_description, `meshes/robots/fr3/collision/` (the meshes the URDF's <collision> elements name)
- Commit: `7aeeddc449edf8d62b594f9e36a81da53e7796f9` (2026-08-17), the commit the corpus entry `franka_fr3` names for `arms/franka_fr3/fr3.urdf`.
- Licence: Apache-2.0 (the repository's LICENSE and NOTICE, "Copyright 2023 Franka Robotics
  GmbH", copied here). Apache-2.0 permits redistribution with the licence and NOTICE kept.
- Fetched 2026-12-01 (EXO-851) from `https://raw.githubusercontent.com/frankarobotics/franka_description/<commit>/<path>`;
  byte for byte, nothing edited (0.13 MB, metres).

## Files

| file | bytes | sha256 | URDF link |
|---|---|---|---|
| link0.stl | 18784 | 56990396d712b2ebb89f7d29083973c823babd3bfa605f2d2863bd1069d29788 | fr3_link0 |
| link1.stl | 11884 | e023cf1db282e07f38597d4e7f9edae03cd0dc338974677b31639f677411dc18 | fr3_link1 |
| link2.stl | 11484 | 3117fd3aea238c07fc1bf678784d38497bfdd603a7760bf36b7fb31b15f0624e | fr3_link2 |
| link3.stl | 13584 | 1f21215bdb62892271a263969c92dc1be15c409ec8fc96b6bdec3c28d77f0e6e | fr3_link3 |
| link4.stl | 13184 | b9574ef02cdf234dff9f12359e00f6c11a4b062cf73d1db20894c57f5a9d716a | fr3_link4 |
| link5.stl | 13384 | c174872b06547dc6acdd027679e476d4cddffe0224cb048763bdbf4f68fe7542 | fr3_link5 |
| link6.stl | 16234 | 9ad5c4698aed204cd505e74356adfbb955196913d0b75a616c3865b319d39e6b | fr3_link6 |
| link7.stl | 15784 | c48646a72ed0264e5f90b221327fd2b72163935ec7bc1cde9612ac1dcf23eabf | fr3_link7 |
| LICENSE | 12926 | 4b25434e6ec2012e28a484f1d7924a0fd1a8bf232c2be2d50d584d299d04d6d6 |  |
| NOTICE | 581 | 13991525876741e3dc94c46e0afce111dc0a5c6156c89bbbefd06547b84738fd |  |

## Not copied

- `meshes/robots/fr3/visual/*.dae` (the URDF's <visual> meshes, 27 MB of COLLADA).

Nothing of the arm is left out: this URDF has no hand (complete).

## Checked (EXO-851)

Frames: every joint axis passes through both meshes it joins, the spans meeting within
1.4 mm; the meshes span the FR3 joint offsets (d3 316, a4 82.5, d5 384, a7 88 mm, as the
Panda). At the URDF zero (outside the limits of joints 4 and 6) no two links two or more apart
in the chain have crossing surfaces.

## Self-collision (EXO-851)

In 2,000 uniform samples (rule 4's draw box, seed 1) 60 collide: 0.030 (95 % 0.023 to
0.038). Pairs (samples): fr3_link0 x fr3_link5 23, fr3_link0 x fr3_link6 21, fr3_link1 x
fr3_link5 17, fr3_link0 x fr3_link7 15, fr3_link1 x fr3_link7 9. Franka's SRDF in the same
repository (robots/common/franka_arm.srdf.xacro) enables these; two pairs found once each,
link5 x link7 and link2 x link6, it disables as "Never" (its sampling, not a documented
exclusion: tested, as the Panda's). Its one "Default" pair, link6 x link8, is a chain
neighbour here (link8 is fixed to link7). No `disabled_pairs.json`.

## Use

    python3 -I checker/run.py --dump D --robot-meshes franka_fr3=checker/common/robot_models/franka_fr3

or `checker.common.robot_models.mesh_dir('franka_fr3')` in code (`load_arm` takes it by default).
