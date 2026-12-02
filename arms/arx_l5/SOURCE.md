# ARX L5: URDF source

- Upstream: https://github.com/real-stanford/arx5-sdk, branch `main`
- Commit: `36eabcb618c2668dfdff228b18b30507fde71784` (HEAD of `main` on 2026-11-30, committed 2026-11-22)
- File: `models/L5.urdf`
- Licence: MIT (Yihuai Gao)
- Fetched: 2026-11-30 (shallow blobless clone into a new empty directory under /tmp; only the URDF text was copied here)
- Vendored as `L5.urdf`; the joint limits were edited afterwards (see LIMITS EDITED below), nothing else.
- Not copied: meshes. Collision geometry upstream: the URDF names package://meshes/L5/*.STL, but the repository only has models/meshes/X5 (no L5 meshes upstream).
- Arm joints (base `base_link` to tip `link6`): `joint1`, `joint2`, `joint3`, `joint4`, `joint5`, `joint6`.
- THIRD PARTY: no maker URDF found; arx5-sdk (Stanford REAL lab) is the SDK the community uses for ARX X5 / L5.
- LIMITS EDITED (EXO-822, 2026-12-01). Upstream `models/L5.urdf` gives every arm joint `lower="-10" upper="10"` (placeholders; sha256 of the upstream file a18af62db86ea8a26fc25d5246825adeb9bd6bc4ad9a9cdf1ec31e628483d21f). The vendored file now carries, in rad:

  | joint | upstream | vendored | Menagerie arx_l5 (cross-check) |
  |---|---|---|---|
  | joint1 | -10 .. 10 | -3.14 .. 2.618 | -3.14 .. 3.14 |
  | joint2 | -10 .. 10 | -0.05 .. 3.50 | 0 .. 3.14 |
  | joint3 | -10 .. 10 | -0.1 .. 3.20 | 0 .. 3.14 |
  | joint4 | -10 .. 10 | -1.6 .. 1.55 | -1.7 .. 1.7 |
  | joint5 | -10 .. 10 | -1.57 .. 1.57 | -1.7 .. 1.7 |
  | joint6 | -10 .. 10 | -2 .. 2 | -3.14 .. 3.14 |

  Source of the vendored values: the same repository and commit as the URDF, `include/app/config.h`, `RobotConfig` "L5" (`joint_pos_min`, `joint_pos_max`, with `urdf_path` `models/L5.urdf`); `src/app/controller_base.cpp` clips every joint command to them. They are the limits the real arm is driven within by this SDK, not a maker specification of the mechanical stops. Only the `lower` and `upper` attributes of the six arm joints were changed; nothing else in the file.
- Why not ARX's own numbers: none are published. ARX's official URDFs (github.com/ARXroboticsX/ARX_Model af6fe43, R5/R5a and X5/X5A; github.com/ARXroboticsX/R5 e87d09c, `R5_master.urdf`, whose six arm joints equal this file's) also carry +-10 rad; ARX's SDK enforces its limits in a binary ("when a joint exceeds its limit the arm stops", 01-python R5 SDK manual). A press report of July 2024 (leaderobot.com/news/4422, unattributed) gives total ranges of 180, 180, 210, 180, 180 and 300 deg.
- Cross-check, MuJoCo Menagerie `arx_l5/arx_l5.xml` (google-deepmind/mujoco_menagerie 79a68d4, BSD-3-Clause, copyright ARXrobotics): joints `joint1` to `joint6` in the same order with the same axes (z, y, y, y, z, x); joint origins equal this URDF's for joints 1 to 4 and differ by 6.2 and 3.7 mm at joints 5 and 6 (its numbers are ARX's R5a file); for the same joint vector link6 is at most 7.0 mm and 0.001 deg from this URDF's (2000 random vectors), so the zero pose and the signs agree. Its ranges were added by the model's contributor, not taken from ARX's URDF.
