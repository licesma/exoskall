# ViperX 300 S robot meshes (Trossen Robotics, Interbotix): source

The robot's own link meshes, for the robot self-collision model
(`checker.common.robot_collision.RobotMeshModel`): rule 3's software half (3b) and rule 4's
targets. Data only: nothing here is executed.

- Upstream: https://github.com/Interbotix/interbotix_ros_manipulators, path
  `interbotix_ros_xsarms/interbotix_xsarm_descriptions/meshes/vx300s_meshes/`
- Commit: `0bb2b0e6d0e619bff02cf74dbd5af5681dcf80c9` (2024-07-10), the commit the corpus entry
  `vx300s` names for `arms/vx300s/vx300s.urdf`.
- Licence: BSD-3-Clause, "Copyright (c) 2023, Trossen Robotics" (the repository's LICENSE at
  that commit, copied here as `LICENSE`). It permits redistribution with the notice kept.
- Fetched 2026-12-01 (EXO-794) from
  `https://raw.githubusercontent.com/Interbotix/interbotix_ros_manipulators/<commit>/<path>`;
  byte for byte, nothing edited (0.49 MB). One mesh set: the URDF's <collision> and <visual>
  name the same STL (millimetres, URDF scale 0.001).

## Files

| file | bytes | sha256 | URDF link |
|---|---|---|---|
| vx300s_1_base.stl | 99984 | d100cafe656671ca8fde98fb6a4cf2d1b746995c51c61c25ad9ea2715635d146 | vx300s/base_link |
| vx300s_2_shoulder.stl | 63884 | 139745a74055cb0b23430bb5bc032bf68cf7bea5e4975c8f4c04107ae005f7f0 | vx300s/shoulder_link |
| vx300s_3_upper_arm.stl | 102984 | 900f236320dd3d500870c5fde763b2d47502d51e043a5c377875e70237108729 | vx300s/upper_arm_link |
| vx300s_4_upper_forearm.stl | 49584 | 4104fc54bbfb8a9b533029f1e7e3ade3d54d638372b3195daa0c98f57e0295b5 | vx300s/upper_forearm_link |
| vx300s_5_lower_forearm.stl | 99884 | 66814e27fa728056416e25e02e89eb7d34c51d51c51e7c3df873829037ddc6b8 | vx300s/lower_forearm_link |
| vx300s_6_wrist.stl | 70784 | 90eb145c85627968c3776ae6de23ccff7e112c9dd713c46bc9acdfdaa859a048 | vx300s/wrist_link |
| LICENSE | 1524 | 4eab000b04ce3f3b2746e2c22c1475c83c67a55ba5caf9becc089db26a2688d4 |  |

## Not copied

- `vx300s_7_gripper.stl` (450084 bytes, sha256
  786c1077bfd226f14219581b11d5f19464ca95b17132e0bb7532503568f5af90), the mesh of the chain's
  tip link `vx300s/gripper_link` (the gripper servo and bracket up to `ee_arm_link`, the corpus
  flange): left out as YAM's `gripper` was, so the model is PARTIAL. Same open question as YAM.
- `vx300s_9_gripper_bar.stl` (379484 bytes, sha256
  a4de62c9a2ed2c78433010e4c05530a1254b1774a7651967f406120c9bf8973e), fixed to `ee_arm_link`
  (would fold into gripper_link's body); the gripper.
- `vx300s_8_gripper_prop.stl`, `vx300s_10_gripper_finger.stl` (gripper links off the arm
  chain), `vx300s_11_ar_tag.stl` (not in this URDF).

## Checked (EXO-794)

Frames: every arm joint's axis passes through both meshes it joins, the spans meeting or
overlapping along the axis; each link's mesh spans its joint-to-joint length (shoulder 48.1,
upper arm 305.9, upper forearm 200.0, lower forearm 100.0, wrist 69.7 mm). At the URDF zero no
two links two or more apart in the chain have crossing surfaces.

## Use

    python3 -I checker/run.py --dump D --robot-meshes vx300s=checker/common/robot_models/vx300s

or `checker.common.robot_models.mesh_dir('vx300s')` in code (`load_arm` takes it by default).
