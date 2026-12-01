# UFACTORY xArm 7: URDF source

- Upstream: https://github.com/xArm-Developer/xarm_ros2, branch `humble`
- Commit: `ac736c92b02de7ca7e0be6f737d77d46707464d8` (HEAD of `humble` on 2026-11-30, committed 2026-10-20)
- File: `xarm_description/urdf/xarm_device.urdf.xacro`
- Licence: BSD-3-Clause
- Fetched: 2026-11-30 (shallow blobless clone into a new empty directory under /tmp; only the URDF text was copied here)
- Upstream ships xacro only. Expanded outside the repo with the stock xacro 2.1.1 (PyPI, in a scratch venv) run through `xacro_find.py`, a scratch wrapper that only replaces `xacro.substitution_args._eval_find` by a lookup in its `--pkg NAME=DIR` arguments (xacro 2.x asks ament_index, not installed) and then calls `xacro.main()`, after reading the xacro files for anything unusual (only arithmetic, string handling, `xacro.load_yaml` of the package's own config files and warnings were found). From the root of a checkout of the commit above:

  ```
  python -I xacro_find.py --pkg xarm_description=$PWD/xarm_description -- -o xarm7.urdf xarm_description/urdf/xarm_device.urdf.xacro robot_type:=xarm dof:=7
  ```

  Arguments: robot_type:=xarm dof:=7.
- Changed after expansion: absolute scratch paths that `$(find pkg)` put into the output (mesh filenames, a gazebo parameter file) were rewritten to `package://<pkg>/...`, and a `file://` or `file:///` scheme in front of them was dropped. Nothing else was edited; xacro's own banner names the upstream file.
- Not copied: meshes. Collision geometry upstream: meshes in https://github.com/xArm-Developer/xarm_ros2/tree/ac736c9: xarm_description/meshes/end_tool/collision, xarm_description/meshes/xarm7/visual.
- Arm joints (base `link_base` to tip `link7`): `joint1`, `joint2`, `joint3`, `joint4`, `joint5`, `joint6`, `joint7`.
