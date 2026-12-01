# Flexiv Rizon 4: URDF source

- Upstream: https://github.com/flexivrobotics/flexiv_description, branch `jazzy`
- Commit: `2fc4f62329fa95e0280b7a1e45c4392397b401fb` (HEAD of `jazzy` on 2026-11-30, committed 2026-11-16)
- File: `urdf/flexiv.urdf.xacro`
- Licence: Apache-2.0
- Fetched: 2026-11-30 (shallow blobless clone into a new empty directory under /tmp; only the URDF text was copied here)
- Upstream ships xacro only. Expanded outside the repo with the stock xacro 2.1.1 (PyPI, in a scratch venv) run through `xacro_find.py`, a scratch wrapper that only replaces `xacro.substitution_args._eval_find` by a lookup in its `--pkg NAME=DIR` arguments (xacro 2.x asks ament_index, not installed) and then calls `xacro.main()`, after reading the xacro files for anything unusual (only arithmetic, string handling, `xacro.load_yaml` of the package's own config files and warnings were found). From the root of a checkout of the commit above:

  ```
  python -I xacro_find.py --pkg flexiv_description=$PWD -- -o rizon4.urdf urdf/flexiv.urdf.xacro robot_type:=Rizon4
  ```

  Arguments: robot_type:=Rizon4.
- Changed after expansion: absolute scratch paths that `$(find pkg)` put into the output (mesh filenames, a gazebo parameter file) were rewritten to `package://<pkg>/...`, and a `file://` or `file:///` scheme in front of them was dropped. Nothing else was edited; xacro's own banner names the upstream file.
- Not copied: meshes. Collision geometry upstream: meshes in https://github.com/flexivrobotics/flexiv_description/tree/2fc4f62: meshes/Rizon4/collision.
- Arm joints (base `base_link` to tip `link7`): `joint1`, `joint2`, `joint3`, `joint4`, `joint5`, `joint6`, `joint7`.
