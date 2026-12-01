# Kinova Jaco Gen2 j2n6s300: URDF source

- Upstream: https://github.com/Kinovarobotics/kinova-ros, branch `noetic-devel`
- Commit: `924781d3dfe241b2b94b3c72a804b80d3658cf02` (HEAD of `noetic-devel` on 2026-11-30, committed 2023-02-01)
- File: `kinova_description/urdf/j2n6s300_standalone.xacro`
- Licence: BSD-3-Clause
- Fetched: 2026-11-30 (shallow blobless clone into a new empty directory under /tmp; only the URDF text was copied here)
- Upstream ships xacro only. Expanded outside the repo with the stock xacro 2.1.1 (PyPI, in a scratch venv) run through `xacro_find.py`, a scratch wrapper that only replaces `xacro.substitution_args._eval_find` by a lookup in its `--pkg NAME=DIR` arguments (xacro 2.x asks ament_index, not installed) and then calls `xacro.main()`, after reading the xacro files for anything unusual (only arithmetic, string handling, `xacro.load_yaml` of the package's own config files and warnings were found). From the root of a checkout of the commit above:

  ```
  python -I xacro_find.py --pkg kinova_description=$PWD/kinova_description -- -o j2n6s300.urdf kinova_description/urdf/j2n6s300_standalone.xacro
  ```

  Arguments: (none).
- Changed after expansion: absolute scratch paths that `$(find pkg)` put into the output (mesh filenames, a gazebo parameter file) were rewritten to `package://<pkg>/...`, and a `file://` or `file:///` scheme in front of them was dropped. Nothing else was edited; xacro's own banner names the upstream file.
- Not copied: meshes. Collision geometry upstream: meshes in https://github.com/Kinovarobotics/kinova-ros/tree/924781d: kinova_description/meshes.
- Arm joints (base `j2n6s300_link_base` to tip `j2n6s300_link_6`): `j2n6s300_joint_1`, `j2n6s300_joint_2`, `j2n6s300_joint_3`, `j2n6s300_joint_4`, `j2n6s300_joint_5`, `j2n6s300_joint_6`.
- Not arm joints: `j2n6s300_joint_finger_1`, `j2n6s300_joint_finger_tip_1`, `j2n6s300_joint_finger_2`, `j2n6s300_joint_finger_tip_2`, `j2n6s300_joint_finger_3`, `j2n6s300_joint_finger_tip_3`.
- j2n6s300 = Jaco v2, 6 DOF, non-spherical (curved 60 deg) wrist, 3 fingers: the classic Jaco.
