# DENSO HSR065A1 (SCARA): URDF source

- Upstream: https://github.com/DENSORobot/denso_robot_ros2, branch `humble`
- Commit: `2805694999b0375861e632426b5abc484d9a9936` (HEAD of `humble` on 2026-11-30, committed 2025-03-14)
- File: `denso_robot_descriptions/urdf/denso_robot.urdf.xacro`
- Licence: BSD (denso_robot_descriptions/package.xml; the repository LICENSE bundles MIT, Apache-2.0 and BSD texts)
- Fetched: 2026-11-30 (shallow blobless clone into a new empty directory under /tmp; only the URDF text was copied here)
- Upstream ships xacro only. Expanded outside the repo with the stock xacro 2.1.1 (PyPI, in a scratch venv) run through `xacro_find.py`, a scratch wrapper that only replaces `xacro.substitution_args._eval_find` by a lookup in its `--pkg NAME=DIR` arguments (xacro 2.x asks ament_index, not installed) and then calls `xacro.main()`, after reading the xacro files for anything unusual (only arithmetic, string handling, `xacro.load_yaml` of the package's own config files and warnings were found). From the root of a checkout of the commit above:

  ```
  python -I xacro_find.py --pkg denso_robot_descriptions=$PWD/denso_robot_descriptions --pkg denso_robot_moveit_config=$PWD/denso_robot_moveit_config -- -o hsr065a1_n32.urdf denso_robot_descriptions/urdf/denso_robot.urdf.xacro model:=hsr065a1_n32
  ```

  Arguments: model:=hsr065a1_n32.
- Changed after expansion: absolute scratch paths that `$(find pkg)` put into the output (mesh filenames, a gazebo parameter file) were rewritten to `package://<pkg>/...`, and a `file://` or `file:///` scheme in front of them was dropped. Nothing else was edited; xacro's own banner names the upstream file.
- Not copied: meshes. Collision geometry upstream: meshes in https://github.com/DENSORobot/denso_robot_ros2/tree/2805694: denso_robot_descriptions/robots/hsr065a1_n32/meshes.
- Arm joints (base `base_link` to tip `J4`): `joint_1`, `joint_2`, `joint_3`, `joint_4`.
- Deliberate out-of-scope case: joint_3 is prismatic (the quill).
