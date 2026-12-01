# FANUC LR Mate 200iD: URDF source

- Upstream: https://github.com/ros-industrial/fanuc, branch `noetic-devel`
- Commit: `d8f42bd73584b255df87098395512538882caea1` (HEAD of `noetic-devel` on 2026-11-30, committed 2025-02-19)
- File: `fanuc_lrmate200id_support/urdf/lrmate200id.xacro`
- Licence: BSD-3-Clause (TU Delft Robotics Institute)
- Fetched: 2026-11-30 (shallow blobless clone into a new empty directory under /tmp; only the URDF text was copied here)
- Upstream ships xacro only. Expanded outside the repo with the stock xacro 2.1.1 (PyPI, in a scratch venv) run through `xacro_find.py`, a scratch wrapper that only replaces `xacro.substitution_args._eval_find` by a lookup in its `--pkg NAME=DIR` arguments (xacro 2.x asks ament_index, not installed) and then calls `xacro.main()`, after reading the xacro files for anything unusual (only arithmetic, string handling, `xacro.load_yaml` of the package's own config files and warnings were found). From the root of a checkout of the commit above:

  ```
  python -I xacro_find.py --pkg fanuc_lrmate200id_support=$PWD/fanuc_lrmate200id_support --pkg fanuc_resources=$PWD/fanuc_resources -- -o lrmate200id.urdf fanuc_lrmate200id_support/urdf/lrmate200id.xacro
  ```

  Arguments: (none).
- Changed after expansion: absolute scratch paths that `$(find pkg)` put into the output (mesh filenames, a gazebo parameter file) were rewritten to `package://<pkg>/...`, and a `file://` or `file:///` scheme in front of them was dropped. Nothing else was edited; xacro's own banner names the upstream file.
- Not copied: meshes. Collision geometry upstream: meshes in https://github.com/ros-industrial/fanuc/tree/d8f42bd: fanuc_lrmate200id_support/meshes/lrmate200id/collision.
- Arm joints (base `base_link` to tip `link_6`): `joint_1`, `joint_2`, `joint_3`, `joint_4`, `joint_5`, `joint_6`.
- Spot checked (EXO-527): motion ranges J1 340, J2 245, J4 380, J5 250, J6 720 deg agree with FANUC's LR Mate 200iD data; J3 does not (this URDF -70..205 = 275 deg, FANUC lists 420 deg), not resolved. Link lengths not checked.
