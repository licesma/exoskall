# YAM robot meshes (I2RT): source

The robot's own link meshes, for the robot self-collision model
(`checker.common.robot_collision.RobotMeshModel`): rule 3's software half (3b) and rule 4's
targets. Data only: nothing here is executed.

- Upstream: https://github.com/i2rt-robotics/i2rt, path `i2rt/robot_models/arm/yam/v1/assets/`
- Commit: `efd1e43186abfc5a9659d8d50823dbc900198447` (2026-11-25), the commit the corpus entry
  `yam` names for `yam/yam.urdf` (arms/corpus.json, `source.commit`).
- Licence: MIT, "Copyright (c) I2RT Robotics" (the repository's LICENSE at that commit, copied
  here as `LICENSE`). MIT permits copying and redistribution provided the notice is kept.
- Fetched 2026-12-01 (EXO-638) from
  `https://raw.githubusercontent.com/i2rt-robotics/i2rt/<commit>/i2rt/robot_models/arm/yam/v1/assets/<file>`;
  byte for byte, nothing edited, not simplified (3.8 MB in all, under the 10 MB budget).
- The same six files, byte for byte, are the ones the stored scorer-3 YAM cards were scored with
  (`--robot-meshes yam=/tmp/exo535_yam_meshes_dl`, a temporary folder, EXO-535).

## Files

| file | bytes | sha256 | URDF link |
|---|---|---|---|
| base.stl | 437784 | d95a5aa0c06a5ef6da02788b0df5a14e4202c1ae8eb2771a7f6f8947e3a490c7 | base |
| link1.stl | 308684 | 41f7dfbd0471a0f96884c73782e82927f2bbc6aced9b55c0111da1b52d6e0c50 | link1 |
| link2.stl | 1495784 | 067b51567a95a631d50fc02515bd045a2eb7f2f34489d5aec31d9f3f6ce58b30 | link2 |
| link3.stl | 1507584 | 9650a114393881b54a68822ba3fb48fcd3318023ebecaf251e4f7804e91f801c | link3 |
| link4.stl | 185484 | 42740ce2bb8693760a35dc6e9e8fe0981999c02d6bf167a465c9936acf41c557 | link4 |
| link5.stl | 56884 | f70eb1191d6a1ccbb748a46fe8ba541f38094c9829fd1859300e70360c5a07c7 | link5 |
| LICENSE | 1073 | 7cd0a0224a287ebd6c45703eb6623d264c7810f8958d65de8f99e87ccd9f4891 | |

## Not copied

- `gripper.stl` (379584 bytes, sha256
  e0dad958755f0a9d58e6bea4f16fed2849146ae81c0dbd45487aff308cb49e58), the mesh of the URDF link
  `gripper` (joint6's child, the end effector mount): the stored scorer-3 cards were scored
  without it ("links without a mesh there: gripper"), so the robot model here is the same one
  and the 3b shares compare. Adding it would make the last link of the robot model the gripper
  body (a question for the owner: the device carries a different tool).
- `tip_left.stl`, `tip_right.stl` (the gripper fingers, not on the arm chain).

## Use

    python3 -I checker/run.py --dump D --robot-meshes yam=checker/common/robot_models/yam

or `checker.common.robot_models.mesh_dir('yam')` in code. The test
`checker/common/robot_models/tests/test_robot_models.py` checks every file against the table
above.
