# ABB IRB 120-3/0.58: URDF source

- Upstream: https://github.com/ros-industrial/abb, branch `noetic-devel`
- Commit: `45f4769d826cf3ac62a65495f2db67b78b0c81df` (HEAD of `noetic-devel` on 2026-11-30, committed 2025-05-06)
- File: `abb_irb120_support/urdf/irb120_3_58.xacro`
- Licence: Apache-2.0 (abb_irb120_support/LICENSE)
- Fetched: 2026-11-30 (shallow blobless clone into a new empty directory under /tmp; only the URDF text was copied here)
- Upstream ships xacro only. Expanded outside the repo with the stock xacro 2.1.1 (PyPI, in a scratch venv) run through `xacro_find.py`, a scratch wrapper that only replaces `xacro.substitution_args._eval_find` by a lookup in its `--pkg NAME=DIR` arguments (xacro 2.x asks ament_index, not installed) and then calls `xacro.main()`, after reading the xacro files for anything unusual (only arithmetic, string handling, `xacro.load_yaml` of the package's own config files and warnings were found). From the root of a checkout of the commit above:

  ```
  python -I xacro_find.py --pkg abb_irb120_support=$PWD/abb_irb120_support --pkg abb_resources=$PWD/abb_resources -- -o irb120_3_58.urdf abb_irb120_support/urdf/irb120_3_58.xacro
  ```

  Arguments: (none).
- Changed after expansion: absolute scratch paths that `$(find pkg)` put into the output (mesh filenames, a gazebo parameter file) were rewritten to `package://<pkg>/...`, and a `file://` or `file:///` scheme in front of them was dropped. Nothing else was edited; xacro's own banner names the upstream file.
- Not copied: meshes. Collision geometry upstream: meshes in https://github.com/ros-industrial/abb/tree/45f4769: abb_irb120_support/meshes/irb120_3_58/collision.
- Arm joints (base `base_link` to tip `link_6`): `joint_1`, `joint_2`, `joint_3`, `joint_4`, `joint_5`, `joint_6`.
- Spot checked (EXO-527): axis ranges +-165, +-110, -110..+70, +-160, +-120, +-400 agree with ABB's IRB 120 data (ABB sources differ on axis 3: -110 or -90 to +70); the link lengths (290, 270, 70, 302, 72 mm in this URDF) were not checked against an ABB drawing.
