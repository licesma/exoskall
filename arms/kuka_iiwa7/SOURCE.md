# KUKA LBR iiwa 7 R800: URDF source

- Upstream: https://github.com/facebookresearch/differentiable-robot-model, branch `main`
- Commit: `d7bd1b3b8ef1d6dabe9b68474a622185c510e112` (HEAD of `main` on 2026-11-30, committed 2022-04-22)
- File: `diff_robot_data/kuka_iiwa/urdf/iiwa7.urdf`
- Licence: MIT (differentiable-robot-model); the file is xacro output of the iiwa_stack model
- Fetched: 2026-11-30 (shallow blobless clone into a new empty directory under /tmp; only the URDF text was copied here)
- Vendored as `iiwa7.urdf`, byte for byte, nothing edited.
- Not copied: meshes. Collision geometry upstream: meshes in https://github.com/facebookresearch/differentiable-robot-model/tree/d7bd1b3: diff_robot_data/kuka_iiwa/urdf/meshes/iiwa7/collision.
- Arm joints (base `iiwa_link_0` to tip `iiwa_link_7`): `iiwa_joint_1`, `iiwa_joint_2`, `iiwa_joint_3`, `iiwa_joint_4`, `iiwa_joint_5`, `iiwa_joint_6`, `iiwa_joint_7`.
- No maker URDF; this is the copy robot_descriptions uses for iiwa7.
