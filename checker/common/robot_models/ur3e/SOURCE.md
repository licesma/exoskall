# UR3e robot meshes (Universal Robots): source

The robot's own link meshes, for the robot self-collision model
(`checker.common.robot_collision.RobotMeshModel`): rule 3's software half (3b) and rule 4's
targets. Data only: nothing here is executed.

- Upstream: https://github.com/UniversalRobots/Universal_Robots_ROS2_Description, `meshes/ur3e/collision/` (the meshes the URDF's <collision> elements name)
- Commit: `0eb1a861f7772fceb38510d90fa2f98ec668070c` (2026-11-03), the commit the corpus entry `ur3e` names for `arms/ur3e/ur3e.urdf`.
- Licence: BSD-3-Clause (the repository's LICENSE, copied here as `LICENSE`; upstream's file has no copyright line). The README at that commit puts only the UR8LONG, UR15, UR18, UR20, UR30, UR10g-1750, UR17g-1300, UR18g-950 and Smart Panel meshes under UR's "Terms and Conditions for use of Graphical Documentation" and says "All other content is licensed under the BSD-3-Clause license": these meshes are BSD-3-Clause.
- Fetched 2026-12-01 (EXO-851) from `https://raw.githubusercontent.com/UniversalRobots/Universal_Robots_ROS2_Description/<commit>/<path>`;
  byte for byte, nothing edited (0.41 MB, metres).

## Files

| file | bytes | sha256 | URDF link |
|---|---|---|---|
| base.stl | 21784 | 2838ae72d4b6f1421083209ebdd9ea5cecd3a19a9b3ca60f4e0ad3300beeb648 | base_link_inertia |
| shoulder.stl | 90684 | 2edd8898d06fd4dd289e27dae047598ec7fa61e1860682452b57ed70c0e836d6 | shoulder_link |
| upperarm.stl | 101084 | 009baa2a00697891cdc191a3cd9d4eae9106ba09c6e78db8d509b1c84fbaa41f | upper_arm_link |
| forearm.stl | 51384 | cbb4b2d2f024d05af7dad9cbaf018a11a360693ca5b96d3de89ea7ff2480bfca | forearm_link |
| wrist1.stl | 63584 | 458cbd3b36b0419e9fafd13bfd1f1cd9fd47e4c31191d6c078b239f220dcfd28 | wrist_1_link |
| wrist2.stl | 72784 | d2b00401f97d1a1d951a1a99c7dc74589009f80b6817d1c633cc793dcec083ad | wrist_2_link |
| wrist3.stl | 8084 | 0795382b1ff170be3ce66ab44da8f4f41fd08096661471801fc627712d9c592f | wrist_3_link |
| LICENSE | 1459 | 143077f9f6a8de5a99f78c2c2472801fb53cf240277ef661642f079b9acdfff8 |  |

## Not copied

- `meshes/ur3e/visual/*.dae` (the URDF's <visual> meshes, COLLADA).

Nothing of the arm is left out: this URDF has no gripper (complete).

## Checked (EXO-851)

Frames: every joint axis passes through both meshes it joins, the spans meeting within
3 mm; the upper arm's mesh spans its 243.5 mm and the forearm's its 213.3 mm (250.3 joint to
joint with the 131.1 mm offset), each plus the joint housings; wrist_3's mesh ends at its link
origin (the flange face). At the URDF zero no two links two or more apart in the chain have
crossing surfaces.

## Self-collision (EXO-851)

In 2,000 uniform samples (rule 4's draw box, seed 1: every joint over one turn) 612
collide: 0.31 (95 % 0.29 to 0.33). Pairs (samples): upper_arm x wrist_2 296, upper_arm x
wrist_1 293, shoulder x forearm 250, upper_arm x wrist_3 220, base x forearm 211, forearm x
wrist_3 192.
UR's MoveIt configuration (UniversalRobots/Universal_Robots_ROS2_Driver @7907f9a, ur_moveit_config/srdf/ur_macro.srdf.xacro) enables every pair found; none is on wrist_1 x wrist_3, the pair it disables as never colliding. No `disabled_pairs.json`.

## Use

    python3 -I checker/run.py --dump D --robot-meshes ur3e=checker/common/robot_models/ur3e

or `checker.common.robot_models.mesh_dir('ur3e')` in code (`load_arm` takes it by default).
