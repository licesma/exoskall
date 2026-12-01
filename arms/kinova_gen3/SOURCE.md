# Kinova Gen3 7 DOF: URDF source

- Upstream: https://github.com/Kinovarobotics/ros2_kortex, branch `main`
- Commit: `b2aa46b29ae8fadd5b293c57e3500925c61eb8e8` (HEAD of `main` on 2026-11-30, committed 2026-09-18)
- File: `kortex_description/robots/gen3.xacro`
- Licence: BSD-3-Clause
- Fetched: 2026-11-30 (shallow blobless clone into a new empty directory under /tmp; only the URDF text was copied here)
- Upstream ships xacro only. Expanded outside the repo with the stock xacro 2.1.1 (PyPI, in a scratch venv) run through `xacro_find.py`, a scratch wrapper that only replaces `xacro.substitution_args._eval_find` by a lookup in its `--pkg NAME=DIR` arguments (xacro 2.x asks ament_index, not installed) and then calls `xacro.main()`, after reading the xacro files for anything unusual (only arithmetic, string handling, `xacro.load_yaml` of the package's own config files and warnings were found). From the root of a checkout of the commit above:

  ```
  python -I xacro_find.py --pkg kortex_description=$PWD/kortex_description -- -o gen3.urdf kortex_description/robots/gen3.xacro dof:=7
  ```

  Arguments: dof:=7.
- Changed after expansion: absolute scratch paths that `$(find pkg)` put into the output (mesh filenames, a gazebo parameter file) were rewritten to `package://<pkg>/...`, and a `file://` or `file:///` scheme in front of them was dropped. Nothing else was edited; xacro's own banner names the upstream file.
- Not copied: meshes. Collision geometry upstream: meshes in https://github.com/Kinovarobotics/ros2_kortex/tree/b2aa46b: kortex_description/arms/gen3/7dof/meshes.
- Arm joints (base `base_link` to tip `bracelet_link`): `joint_1`, `joint_2`, `joint_3`, `joint_4`, `joint_5`, `joint_6`, `joint_7`.
