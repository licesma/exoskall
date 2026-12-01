# Rethink Robotics Sawyer: URDF source

- Upstream: https://github.com/RethinkRobotics/sawyer_robot, branch `master`
- Commit: `d1ef3d0ca83d0a943839783efd9b162e6930f2b7` (HEAD of `master` on 2026-11-30, committed 2020-01-06)
- File: `sawyer_description/urdf/sawyer.urdf.xacro`
- Licence: Apache-2.0
- Fetched: 2026-11-30 (shallow blobless clone into a new empty directory under /tmp; only the URDF text was copied here)
- Upstream ships xacro only. Expanded outside the repo with the stock xacro 2.1.1 (PyPI, in a scratch venv) run through `xacro_find.py`, a scratch wrapper that only replaces `xacro.substitution_args._eval_find` by a lookup in its `--pkg NAME=DIR` arguments (xacro 2.x asks ament_index, not installed) and then calls `xacro.main()`, after reading the xacro files for anything unusual (only arithmetic, string handling, `xacro.load_yaml` of the package's own config files and warnings were found). From the root of a checkout of the commit above:

  ```
  python -I xacro_find.py --pkg sawyer_description=$PWD/sawyer_description -- -o sawyer.urdf sawyer_description/urdf/sawyer.urdf.xacro
  ```

  Arguments: (none; defaults gazebo:=false pedestal:=true electric_gripper:=false).
- Changed after expansion: absolute scratch paths that `$(find pkg)` put into the output (mesh filenames, a gazebo parameter file) were rewritten to `package://<pkg>/...`, and a `file://` or `file:///` scheme in front of them was dropped. Nothing else was edited; xacro's own banner names the upstream file.
- Not copied: meshes. Collision geometry upstream: inline primitives in the URDF (box, cylinder, sphere).
- Arm joints (base `right_arm_base_link` to tip `right_l6`): `right_j0`, `right_j1`, `right_j2`, `right_j3`, `right_j4`, `right_j5`, `right_j6`.
- Not arm joints: `head_pan`.
- head_pan (the screen) is listed under other_joints.
- right_j6's origin carries a -10 deg pitch, but it is about right_j6's own axis (a zero offset, not a tilt): every consecutive pair is square at the zero pose. The consecutive offsets match the commonly quoted Sawyer DH values (a1 81, d1 317, d2 192.5, d3 400, d4 168.5, d5 400, d6 136.3 mm), quoted from memory, no source fetched.
