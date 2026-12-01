# The Robot Studio / Hugging Face SO-101: URDF source

- Upstream: https://github.com/TheRobotStudio/SO-ARM100, branch `main`
- Commit: `141aea7bcac2744d92998e30268c413202a56f96` (HEAD of `main` on 2026-11-30, committed 2026-11-20)
- File: `Simulation/SO101/so101_new_calib.urdf`
- Licence: Apache-2.0
- Fetched: 2026-11-30 (shallow blobless clone into a new empty directory under /tmp; only the URDF text was copied here)
- Vendored as `so101_new_calib.urdf`, byte for byte, nothing edited.
- Not copied: meshes. Collision geometry upstream: meshes in https://github.com/TheRobotStudio/SO-ARM100/tree/141aea7: Simulation/SO101/assets.
- Arm joints (base `base_link` to tip `gripper_link`): `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`.
- Not arm joints: `gripper`.
- so101_new_calib is the calibration LeRobot uses now.
