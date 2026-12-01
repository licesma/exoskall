# Franka Robotics Panda (FER): URDF source

- Upstream: https://github.com/Gepetto/example-robot-data, branch `devel`
- Commit: `d9fd8257b2970eec6499021e3a4c1f5a0ae33b40` (HEAD of `devel` on 2026-11-30, committed 2026-11-24)
- File: `robots/panda_description/urdf/panda.urdf`
- Licence: Apache-2.0 (robots/panda_description/LICENSE; repo BSD-2-Clause)
- Fetched: 2026-11-30 (shallow blobless clone into a new empty directory under /tmp; only the URDF text was copied here)
- Vendored as `panda.urdf`, byte for byte, nothing edited.
- Not copied: meshes. Collision geometry upstream: meshes in https://github.com/Gepetto/example-robot-data/tree/d9fd825: robots/panda_description/meshes/collision; inline primitives in the URDF (box).
- Arm joints (base `panda_link0` to tip `panda_link7`): `panda_joint1`, `panda_joint2`, `panda_joint3`, `panda_joint4`, `panda_joint5`, `panda_joint6`, `panda_joint7`.
- Not arm joints: `panda_finger_joint1`, `panda_finger_joint2`.
- Plain URDF from example-robot-data, preferred over expanding the maker's franka_description fer xacro (which ships xacro only); the arm joint origins, axes and limits were cross-checked against that expansion (EXO-527): equal to 1e-15.
- Spot checked (EXO-527): joint origins agree with the Franka DH table (d1 0.333, d3 0.316, a4 0.0825, d5 0.384, a7 0.088) and the limits with the FER column of frankarobotics.github.io/docs/robot_specifications.html (read 2026-11-30).
