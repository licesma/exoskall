# Trossen Robotics ViperX 300 S: URDF source

- Upstream: https://github.com/Interbotix/interbotix_ros_manipulators, branch `main`
- Commit: `0bb2b0e6d0e619bff02cf74dbd5af5681dcf80c9` (HEAD of `main` on 2026-11-30, committed 2024-07-10)
- File: `interbotix_ros_xsarms/interbotix_xsarm_descriptions/urdf/vx300s.urdf.xacro`
- Licence: BSD-3-Clause
- Fetched: 2026-11-30 (shallow blobless clone into a new empty directory under /tmp; only the URDF text was copied here)
- Upstream ships xacro only. Expanded outside the repo with the stock xacro 2.1.1 (PyPI, in a scratch venv) run through `xacro_find.py`, a scratch wrapper that only replaces `xacro.substitution_args._eval_find` by a lookup in its `--pkg NAME=DIR` arguments (xacro 2.x asks ament_index, not installed) and then calls `xacro.main()`, after reading the xacro files for anything unusual (only arithmetic, string handling, `xacro.load_yaml` of the package's own config files and warnings were found). From the root of a checkout of the commit above:

  ```
  python -I xacro_find.py --pkg interbotix_xsarm_descriptions=$PWD/interbotix_ros_xsarms/interbotix_xsarm_descriptions -- -o vx300s.urdf interbotix_ros_xsarms/interbotix_xsarm_descriptions/urdf/vx300s.urdf.xacro
  ```

  Arguments: (none).
- Changed after expansion: absolute scratch paths that `$(find pkg)` put into the output (mesh filenames, a gazebo parameter file) were rewritten to `package://<pkg>/...`, and a `file://` or `file:///` scheme in front of them was dropped. Nothing else was edited; xacro's own banner names the upstream file.
- Not copied: meshes. Collision geometry upstream: meshes in https://github.com/Interbotix/interbotix_ros_manipulators/tree/0bb2b0e: interbotix_ros_xsarms/interbotix_xsarm_descriptions/meshes/vx300s_meshes.
- Arm joints (base `vx300s/base_link` to tip `vx300s/gripper_link`): `waist`, `shoulder`, `elbow`, `forearm_roll`, `wrist_angle`, `wrist_rotate`.
- Not arm joints: `gripper`, `left_finger`, `right_finger`.
- The ALOHA arm pair: ViperX 300 S follower, WidowX 250 S leader (and the BridgeData V2 robot).
- Spot checked (EXO-527): the axis positions agree with the PoE screw axes on docs.trossenrobotics.com/interbotix_xsarms_docs/specifications/vx300s.html (shoulder z 0.12705, elbow x 0.05955 z 0.42705, wrist angle x 0.35955 m); two limits differ: that page gives shoulder -101..101 and wrist angle -107..130 deg, this URDF -106..72 and -107..128 (waist, elbow and the rolls agree).
