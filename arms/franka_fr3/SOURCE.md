# Franka Robotics FR3: URDF source

- Upstream: https://github.com/frankarobotics/franka_description, branch `main`
- Commit: `7aeeddc449edf8d62b594f9e36a81da53e7796f9` (HEAD of `main` on 2026-11-30, committed 2026-08-17)
- File: `robots/fr3/fr3.urdf.xacro`
- Licence: Apache-2.0
- Fetched: 2026-11-30 (shallow blobless clone into a new empty directory under /tmp; only the URDF text was copied here)
- Upstream ships xacro only. Expanded outside the repo with the stock xacro 2.1.1 (PyPI, in a scratch venv) run through `xacro_find.py`, a scratch wrapper that only replaces `xacro.substitution_args._eval_find` by a lookup in its `--pkg NAME=DIR` arguments (xacro 2.x asks ament_index, not installed) and then calls `xacro.main()`, after reading the xacro files for anything unusual (only arithmetic, string handling, `xacro.load_yaml` of the package's own config files and warnings were found). From the root of a checkout of the commit above:

  ```
  python -I xacro_find.py --pkg franka_description=$PWD -- -o fr3.urdf robots/fr3/fr3.urdf.xacro hand:=false
  ```

  Arguments: hand:=false.
- Changed after expansion: absolute scratch paths that `$(find pkg)` put into the output (mesh filenames, a gazebo parameter file) were rewritten to `package://<pkg>/...`, and a `file://` or `file:///` scheme in front of them was dropped. Nothing else was edited; xacro's own banner names the upstream file.
- Not copied: meshes. Collision geometry upstream: meshes in https://github.com/frankarobotics/franka_description/tree/7aeeddc: meshes/robots/fr3/collision.
- Arm joints (base `fr3_link0` to tip `fr3_link7`): `fr3_joint1`, `fr3_joint2`, `fr3_joint3`, `fr3_joint4`, `fr3_joint5`, `fr3_joint6`, `fr3_joint7`.
- Spot checked (EXO-527): joint origins agree with the Franka DH table and all seven limits with the FR3 column of frankarobotics.github.io/docs/robot_specifications.html (read 2026-11-30) to 1e-4 rad.
