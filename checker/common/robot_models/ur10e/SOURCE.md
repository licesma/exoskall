# UR10e robot meshes (Universal Robots): source

The robot's own link meshes, for the robot self-collision model
(`checker.common.robot_collision.RobotMeshModel`): rule 3's software half (3b) and rule 4's
targets. Data only: nothing here is executed.

- Upstream: https://github.com/UniversalRobots/Universal_Robots_ROS2_Description, `meshes/ur10e/collision/` (the meshes the URDF's <collision> elements name)
- Commit: `0eb1a861f7772fceb38510d90fa2f98ec668070c` (2026-11-03), the commit the corpus entry `ur10e` names for `arms/ur10e/ur10e.urdf`.
- Licence: BSD-3-Clause (the repository's LICENSE, copied here as `LICENSE`; upstream's file has no copyright line). The README at that commit puts only the UR8LONG, UR15, UR18, UR20, UR30, UR10g-1750, UR17g-1300, UR18g-950 and Smart Panel meshes under UR's "Terms and Conditions for use of Graphical Documentation" and says "All other content is licensed under the BSD-3-Clause license": these meshes are BSD-3-Clause.
- Fetched 2026-12-01 (EXO-851) from `https://raw.githubusercontent.com/UniversalRobots/Universal_Robots_ROS2_Description/<commit>/<path>`;
  byte for byte, nothing edited (0.43 MB, metres).

## Files

| file | bytes | sha256 | URDF link |
|---|---|---|---|
| base.stl | 22984 | 8a214f3f650e703fa081bd4bd8b1caeb0667598bec22d8b0e572efb97d06e957 | base_link_inertia |
| shoulder.stl | 85284 | 3f7c5f7ee742cf2d57130829be9f20b25625b3513d676ac5e20ca46ae84fd528 | shoulder_link |
| upperarm.stl | 93784 | 663a935951c802b1c16ad7478e7ce754b2d48efb828bbe5d3915fb6bb51cd7db | upper_arm_link |
| forearm.stl | 67284 | 7005ed835336ec03ce6a299a356c774bfe2ba989051e37b2a66406173dcb3c96 | forearm_link |
| wrist1.stl | 66984 | 1408c3a0a29385fefe30ed44fceca56d2254f51ea93c75c404976816992324cc | wrist_1_link |
| wrist2.stl | 89184 | 4b9e74eab991af3dc9d38c3dfaad2c5bc69591fadc855f7966627ba4d0956579 | wrist_2_link |
| wrist3.stl | 6984 | 7038904dd03dfea56212191ac61d26746b379dbddfd517b905e13c01e1c12e6a | wrist_3_link |
| LICENSE | 1459 | 143077f9f6a8de5a99f78c2c2472801fb53cf240277ef661642f079b9acdfff8 |  |

## Not copied

- `meshes/ur10e/visual/*.dae` (the URDF's <visual> meshes, COLLADA).

Nothing of the arm is left out: this URDF has no gripper (complete).

## Checked (EXO-851)

Frames: every joint axis passes through both meshes it joins, the spans meeting within
1.3 mm; the upper arm's mesh spans its 612.7 mm and the forearm's its 571.6 mm (597.5 joint to
joint with the 174.2 mm offset), each plus the joint housings (UR's DH a2, a3, d4); wrist_3's
mesh ends at its link origin (the flange face). At the URDF zero no two links two or more
apart in the chain have crossing surfaces.

## Self-collision (EXO-851)

In 2,000 uniform samples (rule 4's draw box, seed 1: every joint over one turn) 401
collide: 0.20 (95 % 0.18 to 0.22). Pairs (samples): forearm x wrist_3 196, upper_arm x
wrist_2 161, upper_arm x wrist_1 155, shoulder x forearm 142, upper_arm x wrist_3 135,
forearm x wrist_2 132, base x forearm 92 (unlike the UR5e, the upper arm clears the base).
UR's MoveIt configuration (UniversalRobots/Universal_Robots_ROS2_Driver @7907f9a, ur_moveit_config/srdf/ur_macro.srdf.xacro) enables every pair found; none is on wrist_1 x wrist_3, the pair it disables as never colliding. No `disabled_pairs.json`.

## Use

    python3 -I checker/run.py --dump D --robot-meshes ur10e=checker/common/robot_models/ur10e

or `checker.common.robot_models.mesh_dir('ur10e')` in code (`load_arm` takes it by default).
