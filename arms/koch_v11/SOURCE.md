# Alexander Koch / Jess Moss (open source) Koch v1.1 (follower): URDF source

- Upstream: https://github.com/Maverobot/koch_ros, branch `main`
- Commit: `5414987056900efbdd2c7059f9ea413bc24742e2` (HEAD of `main` on 2026-11-30, committed 2026-10-30)
- File: `koch_description/urdf/koch_follower_standalone.xacro`
- Licence: MIT (Zheng Qu)
- Fetched: 2026-11-30 (shallow blobless clone into a new empty directory under /tmp; only the URDF text was copied here)
- Upstream ships xacro only. Expanded outside the repo with the stock xacro 2.1.1 (PyPI, in a scratch venv) run through `xacro_find.py`, a scratch wrapper that only replaces `xacro.substitution_args._eval_find` by a lookup in its `--pkg NAME=DIR` arguments (xacro 2.x asks ament_index, not installed) and then calls `xacro.main()`, after reading the xacro files for anything unusual (only arithmetic, string handling, `xacro.load_yaml` of the package's own config files and warnings were found). From the root of a checkout of the commit above:

  ```
  python -I xacro_find.py --pkg koch_description=$PWD/koch_description -- -o koch_follower.urdf koch_description/urdf/koch_follower_standalone.xacro
  ```

  Arguments: (none).
- Changed after expansion: absolute scratch paths that `$(find pkg)` put into the output (mesh filenames, a gazebo parameter file) were rewritten to `package://<pkg>/...`, and a `file://` or `file:///` scheme in front of them was dropped. Nothing else was edited; xacro's own banner names the upstream file.
- Not copied: meshes. Collision geometry upstream: meshes in https://github.com/Maverobot/koch_ros/tree/5414987: koch_description/meshes.
- Arm joints (base `base_link` to tip `follower_gripper_static_1`): `follower_joint1`, `follower_joint2`, `follower_joint3`, `follower_joint4`, `follower_joint5`.
- Not arm joints: `follower_joint_gripper`.
- THIRD PARTY: the Koch v1.1 repository (jess-moss/koch-v1-1) ships no URDF; this is Maverobot/koch_ros, a community ROS 2 description whose README says the forearm axis spacing was set from a ruler measurement (100.5 mm, about +-1 mm).
- Every limit is a placeholder +-pi, so all five arm joints read as over 330 deg; the real servo limits are not in the file.
