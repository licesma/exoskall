# UR5e robot meshes (Universal Robots): source

The robot's own link meshes, for the robot self-collision model
(`checker.common.robot_collision.RobotMeshModel`): rule 3's software half (3b) and rule 4's
targets. Data only: nothing here is executed.

- Upstream: https://github.com/UniversalRobots/Universal_Robots_ROS2_Description, path
  `meshes/ur5e/collision/` (the meshes the URDF's <collision> elements name)
- Commit: `0eb1a861f7772fceb38510d90fa2f98ec668070c` (2026-11-03), the commit the corpus entry
  `ur5e` names for `arms/ur5e/ur5e.urdf`.
- Licence: BSD-3-Clause (the repository's LICENSE, copied here as `LICENSE`; upstream's file has
  no copyright line). The README at that commit puts only the UR8LONG, UR15, UR18, UR20, UR30,
  UR10g-1750, UR17g-1300, UR18g-950 and Smart Panel meshes under UR's "Terms and Conditions for
  use of Graphical Documentation" and says "All other content is licensed under the
  BSD-3-Clause license": the UR5e meshes are BSD-3-Clause, redistribution allowed.
- Fetched 2026-12-01 (EXO-794) from
  `https://raw.githubusercontent.com/UniversalRobots/Universal_Robots_ROS2_Description/<commit>/<path>`;
  byte for byte, nothing edited (0.38 MB, metres).

## Files

| file | bytes | sha256 | URDF link |
|---|---|---|---|
| base.stl | 21084 | 9a145e0d46f2130afdf2a2e8825a00a929870c4c3d6d8e4d1adc5f04db3aac1b | base_link_inertia |
| shoulder.stl | 70084 | ceb92532177daa77682f5fbd628e01c2137d168f949a7a706ce1dabe9f002387 | shoulder_link |
| upperarm.stl | 99684 | ee893044caf00075cb55b4cf666d1f1311c7979786212a501009f33bee945209 | upper_arm_link |
| forearm.stl | 53284 | 2e7423cab807c34160ec4f770daee5e747d70e777eb01b7beeace2b8c5751816 | forearm_link |
| wrist1.stl | 59584 | f8c9f9337b6fd98c75f052e96de10e14a107ddb6874ba6b904e546f8a4e4f43a | wrist_1_link |
| wrist2.stl | 67584 | 2964a63f60ce3e3cf3ad55bcf190d7876d50e373cb64b70a57cea5885eaf3c86 | wrist_2_link |
| wrist3.stl | 7184 | 83b3666b4ae2badd54af0d2c25a921682ecbc29e849eec646c3ed55fb74c78a3 | wrist_3_link |
| LICENSE | 1459 | 143077f9f6a8de5a99f78c2c2472801fb53cf240277ef661642f079b9acdfff8 |  |

## Not copied

- `meshes/ur5e/visual/*.dae` (the URDF's <visual> meshes, 9.3 MB of COLLADA): the checker takes
  the collision meshes first and reads STL only.

Nothing of the arm is left out: the model is complete (the UR5e URDF has no gripper).

## Checked (EXO-794)

Frames: every arm joint's axis passes through both meshes it joins, the spans meeting within
2 mm along the axis; the upper arm's mesh spans its 425.0 mm and the forearm's its 392.2 mm
(414.2 joint to joint with the 133.3 mm offset), each plus the joint housings; wrist_3's mesh
ends at its link origin (the flange face, UR's d6). At the URDF zero no two links two or more
apart in the chain have crossing surfaces. The pairs found colliding in samples are all pairs
UR's MoveIt configuration checks (ur_moveit_config/srdf/ur_macro.srdf.xacro): none on
wrist_1 x wrist_3, which it disables as never colliding.

## Use

    python3 -I checker/run.py --dump D --robot-meshes ur5e=checker/common/robot_models/ur5e

or `checker.common.robot_models.mesh_dir('ur5e')` in code (`load_arm` takes it by default).
