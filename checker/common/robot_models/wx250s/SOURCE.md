# WidowX 250 S robot meshes (Trossen Robotics, Interbotix): source

The robot's own link meshes, for the robot self-collision model
(`checker.common.robot_collision.RobotMeshModel`): rule 3's software half (3b) and rule 4's
targets. Data only: nothing here is executed.

- Upstream: https://github.com/Interbotix/interbotix_ros_manipulators, path
  `interbotix_ros_xsarms/interbotix_xsarm_descriptions/meshes/wx250s_meshes/`
- Commit: `0bb2b0e6d0e619bff02cf74dbd5af5681dcf80c9` (2024-07-10), the commit the corpus entry
  `wx250s` names for `arms/wx250s/wx250s.urdf`.
- Licence: BSD-3-Clause, "Copyright (c) 2023, Trossen Robotics" (the repository's LICENSE at
  that commit, copied here as `LICENSE`; the package.xml says BSD). It permits redistribution
  with the notice kept.
- Fetched 2026-12-01 (EXO-794) from
  `https://raw.githubusercontent.com/Interbotix/interbotix_ros_manipulators/<commit>/<path>`;
  byte for byte, nothing edited (0.45 MB). Interbotix ships one mesh set: the URDF's
  <collision> and <visual> name the same STL (millimetres, URDF scale 0.001).

## Files

| file | bytes | sha256 | URDF link |
|---|---|---|---|
| wx250s_1_base.stl | 75584 | 69facd590abff70fa03431497ead2c7f1aabe616d55af594288e9bf36b1fd067 | wx250s/base_link |
| wx250s_2_shoulder.stl | 61884 | 337b4cb7e9b637ee3dca6a737becf831fe5f95b790b34f9a97e5cf11475fc222 | wx250s/shoulder_link |
| wx250s_3_upper_arm.stl | 70484 | b4550b3a79e83d0ca9e1a65e490ff4e25b667e8a7d8e94bab441851c96eb11fa | wx250s/upper_arm_link |
| wx250s_4_upper_forearm.stl | 30084 | 1a64efc97dc129bc277afee75c129de27721e8fedcad45a4ec8b251f44542f23 | wx250s/upper_forearm_link |
| wx250s_5_lower_forearm.stl | 149084 | 1445950b7f5ce2cf374b98711df296acd6c2b4df24c3937b413bcb6beb037603 | wx250s/lower_forearm_link |
| wx250s_6_wrist.stl | 57684 | 8602fe1313765caceec64faff5ec919ec09c57c614b87f1c1c625dcef1e3df5a | wx250s/wrist_link |
| LICENSE | 1524 | 4eab000b04ce3f3b2746e2c22c1475c83c67a55ba5caf9becc089db26a2688d4 |  |

## Not copied

- `wx250s_7_gripper.stl` (17684 bytes, sha256
  6dbc189d3787ca62e09a8cf3f928ceca70c5c184a95c97ac6587805aa6a1ec6d), the mesh of the chain's
  tip link `wx250s/gripper_link` (wrist_rotate's child: the gripper servo and its bracket, 0 to
  43 mm from the wrist_rotate output, ending at `ee_arm_link`, the corpus flange): left out as
  YAM's `gripper` was, so the model is PARTIAL (links without a mesh: gripper_link). Adding it is
  the same open question as for YAM (EXO-641 question 3).
- `wx250s_9_gripper_bar.stl` (36684 bytes, sha256
  b54601da3f60eea180226b695bb95a9b29b187f22f5b74d9a523ac9785d9a518), fixed to `ee_arm_link`,
  so it would be folded into gripper_link's body; the gripper.
- `wx250s_8_gripper_prop.stl`, `wx250s_10_gripper_finger.stl` (gripper links off the arm
  chain), `wx250s_11_ar_tag.stl` (not in this URDF).

## Checked (EXO-794)

Frames: every arm joint's axis passes through both meshes it joins, the two spans meeting or
overlapping along the axis; each link's mesh spans its joint-to-joint length (shoulder 38.7,
upper arm 254.9, upper forearm 175.0, lower forearm 75.0, wrist 65.0 mm). At the URDF zero no
two links two or more apart in the chain have crossing surfaces.

## Use

    python3 -I checker/run.py --dump D --robot-meshes wx250s=checker/common/robot_models/wx250s

or `checker.common.robot_models.mesh_dir('wx250s')` in code (`load_arm` takes it by default).
