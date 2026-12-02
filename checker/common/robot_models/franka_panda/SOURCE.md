# Panda (FER) robot meshes (Franka Robotics): source

The robot's own link meshes, for the robot self-collision model
(`checker.common.robot_collision.RobotMeshModel`): rule 3's software half (3b) and rule 4's
targets. Data only: nothing here is executed.

- Upstream: https://github.com/Gepetto/example-robot-data, path
  `robots/panda_description/meshes/collision/` (the meshes the URDF's <collision> elements
  name); that package's README gives its own upstream as Franka's
  `frankaemika/franka_ros`, `franka_description` (Apache-2.0).
- Commit: `d9fd8257b2970eec6499021e3a4c1f5a0ae33b40` (2026-11-24), the commit the corpus entry
  `franka_panda` names for `arms/franka_panda/panda.urdf`.
- Licence: Apache-2.0 (`robots/panda_description/LICENSE`, copied here as `LICENSE`; the
  repository as a whole is BSD-2-Clause, "unless otherwise stated in individual files"). No
  NOTICE file upstream. Apache-2.0 permits redistribution with the licence included.
- Fetched 2026-12-01 (EXO-794) from
  `https://raw.githubusercontent.com/Gepetto/example-robot-data/<commit>/<path>`; byte for
  byte, nothing edited (0.12 MB, metres).

## Files

| file | bytes | sha256 | URDF link |
|---|---|---|---|
| link0.stl | 10084 | dfc6d94330de8ddb005b311bfdba9f3b8e1aa7c256b71592ee7ff32cb9a9a5aa | panda_link0 |
| link1.stl | 15084 | e41a39a94108fcf56aacff603fc91ec80541f4c1af17b51a0de5617f5566e6d2 | panda_link1 |
| link2.stl | 15084 | 370f7605a0fae3529db169ded50f52f171024aa792d4d773bc84197301f6a039 | panda_link2 |
| link3.stl | 15084 | 0a8d638b9349c6c0eefc4e888636ac4838c4b27170f18a51699321118af709c1 | panda_link3 |
| link4.stl | 15084 | 0180ebb5772ec9840cb049750cffb29a9ddc90311752a16ea34757782ef9e48d | panda_link4 |
| link5.stl | 15084 | dd17e688c7870e722283525879643d53a74c0024d328b0e14b034b54c8b6c31a | panda_link5 |
| link6.stl | 10084 | 20b768e99a0e0440b5754dcca108016434e57937cc356acd9c352ccd3cb27f77 | panda_link6 |
| link7.stl | 10084 | 92ac6afcf7574c034d3170d8a68e95ac9048ab9d0dd5bbd8311b86e551b9ab1c | panda_link7 |
| LICENSE | 10173 | a6cba85bc92e0cff7a450b1d873c0eaa2e9fc96bf472df0247a26bec77bf3ff9 |  |
| disabled_pairs.json | 375 | 8802a31c9565875ab6cd422e20fefcd4d0d8171595b2aaf9c966aabc9d9f8e46 | panda_link5 x panda_link7 (written here, EXO-794) |

## Not copied

- `hand.stl` (10084 bytes, sha256
  94493e94f30fe940f2c8ca2f155c3bbe67bbff406d3edf5e261670d2f0f6e2ed), the mesh of `panda_hand`,
  the gripper: fixed to `panda_link8` (the corpus flange), itself fixed to `panda_link7`, so it
  would be folded into link 7's body. Left out as YAM's gripper was; the model is PARTIAL
  (files absent: hand.stl). Same open question as YAM.
- `finger.stl` (the fingers, prismatic joints off the arm chain; their URDF collision is boxes).
- `meshes/visual/*.dae` (COLLADA; the checker reads the collision meshes, STL).

## Checked (EXO-794)

Frames: every arm joint's axis passes through both meshes it joins, the spans meeting within
1 mm or overlapping; the meshes span the joint offsets of the Franka DH table (d3 316, a4
82.5, d5 384, a7 88 mm). At the URDF zero one pair two apart in the chain crosses:
`panda_link5 x panda_link7` (surfaces crossing over 49 mm), which Franka's own SRDF in the same
package (`srdf/panda.srdf`) disables as colliding in the default pose ("Default"): the
collision meshes are inflated. The checker skips the convex pieces that overlap at zero, not the
pair, so this pair still accounts for 98 of the 158 colliding samples in 2,000 (EXO-794).

## Pairs never tested (`disabled_pairs.json`)

Written here, not upstream (EXO-794): the checker's loader
(`checker.common.robot_collision.DISABLED_PAIRS`) never tests `panda_link5 x panda_link7`, the
one pair Franka's SRDF above disables as "Default" (colliding in the default pose: the padded
collision meshes overlap there). Its "Adjacent" pairs are chain neighbours, never tested by the
checker anyway; its "Never" pairs are MoveIt's sampling result, not a documented exclusion, and
stay tested. The file cites the SRDF (commit, path, sha256 9b2de971..., line 66). Without it
the pair was 98 of Panda's 158 self-collision hits in 2,000 samples (0.079); with it 0.031.

## Use

    python3 -I checker/run.py --dump D --robot-meshes franka_panda=checker/common/robot_models/franka_panda

or `checker.common.robot_models.mesh_dir('franka_panda')` in code (`load_arm` takes it by default).
