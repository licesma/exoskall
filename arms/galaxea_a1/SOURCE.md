# Galaxea A1: URDF source

- Upstream: https://github.com/userguide-galaxea/robot_descriptions, branch `galaxea/main`
- Commit: `a19269bcff8c7924dbdf205184f2934f835d60b8` (HEAD of `galaxea/main` on 2026-11-30, committed 2026-11-26)
- File: `a1_description/urdf/A1_URDF_0607_0028.urdf`
- Licence: BSD (declared in a1_description/package.xml only; the repository has no LICENSE file)
- Fetched: 2026-11-30 (shallow blobless clone into a new empty directory under /tmp; only the URDF text was copied here)
- Vendored as `A1_URDF_0607_0028.urdf`, byte for byte, nothing edited.
- Not copied: meshes. Collision geometry upstream: the URDF names package://mobiman/urdf/A1/meshes/*.STL (a package not in this repository); the same file names are in https://github.com/userguide-galaxea/robot_descriptions/tree/a19269b: a1_description/meshes.
- Arm joints (base `base_link` to tip `arm_seg6`): `arm_joint1`, `arm_joint2`, `arm_joint3`, `arm_joint4`, `arm_joint5`, `arm_joint6`.
- LICENCE CONCERN: redistribution rests on the package.xml `<license>BSD</license>` tag alone (no licence text, no copyright line).
- The gripper joints gripper1_axis / gripper2_axis are type fixed in this file.
