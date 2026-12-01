# KUKA LBR iiwa 14 R820: URDF source

- Upstream: https://github.com/RobotLocomotion/models, branch `master`
- Commit: `a7ba22fa4f5488b494727e7a015acefd84befa9f` (HEAD of `master` on 2026-11-30, committed 2026-11-05)
- File: `iiwa_description/urdf/iiwa14_primitive_collision.urdf`
- Licence: BSD-3-Clause (Drake) over BSD (iiwa_stack, Orebro University), iiwa_description/LICENSE.TXT
- Fetched: 2026-11-30 (shallow blobless clone into a new empty directory under /tmp; only the URDF text was copied here)
- Vendored as `iiwa14_primitive_collision.urdf`, byte for byte, nothing edited.
- Not copied: meshes. Collision geometry upstream: meshes in https://github.com/RobotLocomotion/models/tree/a7ba22f: iiwa_description/meshes/iiwa14/collision; inline primitives in the URDF (cylinder).
- Arm joints (base `base` to tip `iiwa_link_7`): `iiwa_joint_1`, `iiwa_joint_2`, `iiwa_joint_3`, `iiwa_joint_4`, `iiwa_joint_5`, `iiwa_joint_6`, `iiwa_joint_7`.
- No maker URDF; Drake's model (moved from the drake repo to RobotLocomotion/models).
