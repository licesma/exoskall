# Universal Robots UR10e: URDF source

- Upstream: https://github.com/UniversalRobots/Universal_Robots_ROS2_Description, branch `rolling`
- Commit: `0eb1a861f7772fceb38510d90fa2f98ec668070c` (HEAD of `rolling` on 2026-11-30, committed 2026-11-03)
- File: `urdf/ur.urdf.xacro`
- Licence: BSD-3-Clause
- Fetched: 2026-11-30 (shallow blobless clone into a new empty directory under /tmp; only the URDF text was copied here)
- Upstream ships xacro only. Expanded outside the repo with the stock xacro 2.1.1 (PyPI, in a scratch venv) run through `xacro_find.py`, a scratch wrapper that only replaces `xacro.substitution_args._eval_find` by a lookup in its `--pkg NAME=DIR` arguments (xacro 2.x asks ament_index, not installed) and then calls `xacro.main()`, after reading the xacro files for anything unusual (only arithmetic, string handling, `xacro.load_yaml` of the package's own config files and warnings were found). From the root of a checkout of the commit above:

  ```
  python -I xacro_find.py --pkg ur_description=$PWD -- -o ur10e.urdf urdf/ur.urdf.xacro ur_type:=ur10e name:=ur10e
  ```

  Arguments: ur_type:=ur10e name:=ur10e.
- Changed after expansion: absolute scratch paths that `$(find pkg)` put into the output (mesh filenames, a gazebo parameter file) were rewritten to `package://<pkg>/...`, and a `file://` or `file:///` scheme in front of them was dropped. Nothing else was edited; xacro's own banner names the upstream file.
- Not copied: meshes. Collision geometry upstream: meshes in https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/tree/0eb1a86: meshes/ur10e/collision.
- Arm joints (base `base_link` to tip `wrist_3_link`): `shoulder_pan_joint`, `shoulder_lift_joint`, `elbow_joint`, `wrist_1_joint`, `wrist_2_joint`, `wrist_3_joint`.
- Spot checked (EXO-527): d1, a2, a3, d4, d5, d6 agree to 0.1 mm with Universal Robots' published DH table (universal-robots.com, "DH parameters for calculations of kinematics and dynamics", read 2026-11-30).
