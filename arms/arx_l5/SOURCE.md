# ARX L5: URDF source

- Upstream: https://github.com/real-stanford/arx5-sdk, branch `main`
- Commit: `36eabcb618c2668dfdff228b18b30507fde71784` (HEAD of `main` on 2026-11-30, committed 2026-11-22)
- File: `models/L5.urdf`
- Licence: MIT (Yihuai Gao)
- Fetched: 2026-11-30 (shallow blobless clone into a new empty directory under /tmp; only the URDF text was copied here)
- Vendored as `L5.urdf`, byte for byte, nothing edited.
- Not copied: meshes. Collision geometry upstream: the URDF names package://meshes/L5/*.STL, but the repository only has models/meshes/X5 (no L5 meshes upstream).
- Arm joints (base `base_link` to tip `link6`): `joint1`, `joint2`, `joint3`, `joint4`, `joint5`, `joint6`.
- THIRD PARTY: no maker URDF found; arx5-sdk (Stanford REAL lab) is the SDK the community uses for ARX X5 / L5.
- Every limit is a placeholder +-10 rad, so all six joints read as over 330 deg. mujoco_menagerie arx_l5/arx_l5.xml (79a68d4) gives joint1 +-3.14, joint2 0..3.14, joint3 0..3.14, joint4 +-1.7, joint5 +-1.7, joint6 +-3.14 rad (not used here).
