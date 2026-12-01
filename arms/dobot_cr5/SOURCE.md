# Dobot CR5 (CRA series): URDF source

- Upstream: https://github.com/Dobot-Arm/DOBOT_6Axis_ROS2_V4, branch `main`
- Commit: `7807ef8fb31e8f86a76cd474a4a9cddffef6eca9` (HEAD of `main` on 2026-11-30, committed 2026-11-06)
- File: `dobot_rviz/urdf/cr5_robot.urdf`
- Licence: MIT (Dobot)
- Fetched: 2026-11-30 (shallow blobless clone into a new empty directory under /tmp; only the URDF text was copied here)
- Vendored as `cr5_robot.urdf`, byte for byte, nothing edited.
- Not copied: meshes. Collision geometry upstream: meshes in https://github.com/Dobot-Arm/DOBOT_6Axis_ROS2_V4/tree/7807ef8: dobot_rviz/meshes/cr5.
- Arm joints (base `base_link` to tip `Link6`): `joint1`, `joint2`, `joint3`, `joint4`, `joint5`, `joint6`.
- From the V4 (CRA) repository, which carries an MIT licence; the V3 repository (DOBOT_6Axis_ROS2_V3, the older CR5) has no licence file.
