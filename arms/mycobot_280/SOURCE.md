# Elephant Robotics myCobot 280 M5: URDF source

- Upstream: https://github.com/elephantrobotics/mycobot_ros, branch `noetic`
- Commit: `c0d6fbe8f7d9b18b46a9fcb0b041e5bc2d66196b` (HEAD of `noetic` on 2026-11-30, committed 2026-09-08)
- File: `mycobot_description/urdf/mycobot_280_m5/mycobot_280_m5.urdf`
- Licence: BSD-3-Clause (repository LICENSE; copyright line left as "[fullname]", package.xml says "TODO")
- Fetched: 2026-11-30 (shallow blobless clone into a new empty directory under /tmp; only the URDF text was copied here)
- Vendored as `mycobot_280_m5.urdf`, byte for byte, nothing edited.
- Not copied: meshes. Collision geometry upstream: meshes in https://github.com/elephantrobotics/mycobot_ros/tree/c0d6fbe: mycobot_description/urdf/mycobot_280_m5.
- Arm joints (base `g_base` to tip `joint6_flange`): `joint2_to_joint1`, `joint3_to_joint2`, `joint4_to_joint3`, `joint5_to_joint4`, `joint6_to_joint5`, `joint6output_to_joint6`.
- The fixed joint g_base_to_joint1 carries a stray <limit>; harmless.
