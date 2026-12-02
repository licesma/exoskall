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
- Changed after expansion: absolute scratch paths that `$(find pkg)` put into the output (mesh filenames, a gazebo parameter file) were rewritten to `package://<pkg>/...`, and a `file://` or `file:///` scheme in front of them was dropped. Nothing else was edited at that time (the joint limits were edited later, see LIMITS EDITED below); xacro's own banner names the upstream file.
- Not copied: meshes. Collision geometry upstream: meshes in https://github.com/Maverobot/koch_ros/tree/5414987: koch_description/meshes.
- Arm joints (base `base_link` to tip `follower_gripper_static_1`): `follower_joint1`, `follower_joint2`, `follower_joint3`, `follower_joint4`, `follower_joint5`.
- Not arm joints: `follower_joint_gripper`.
- THIRD PARTY: the Koch v1.1 repository (jess-moss/koch-v1-1) ships no URDF; this is Maverobot/koch_ros, a community ROS 2 description whose README says the forearm axis spacing was set from a ruler measurement (100.5 mm, about +-1 mm).
- LIMITS EDITED (EXO-849, 2026-12-01), APPROXIMATE. The expansion of upstream's xacro gives every joint, the gripper included, `lower="-3.141592653589793" upper="3.141592653589793"`: the servo's single turn, not the arm's range (koch_ros README: raw 2048 is zero, and startup writes "no limits"). sha256 of the vendored file before this edit: 83e58190aa40b150ac5c2f05f2c7fdd9427f90bc328b1221efd6682bb53ea7e7. The file now carries the ranges of MuJoCo Menagerie's model of the same arm, in rad:

  | joint | before | vendored | Menagerie joint and range | mapping |
  |---|---|---|---|---|
  | follower_joint1 | -pi .. pi | -2.2 .. 2.2 | base_rotation -2.2 .. 2.2 | reversed |
  | follower_joint2 | -pi .. pi | -0.6 .. 1.57 | pitch -1.57 .. 0.6 | reversed |
  | follower_joint3 | -pi .. pi | -1.45 .. 1.57 | elbow -1.57 .. 1.45 | reversed |
  | follower_joint4 | -pi .. pi | -2.0 .. 2.0 | wrist_pitch -2.0 .. 2.0 | same sign |
  | follower_joint5 | -pi .. pi | -3.14 .. 3.14 | wrist_roll -3.14 .. 3.14 | reversed, zero half a turn apart |
  | follower_joint_gripper | -pi .. pi | -0.032 .. 1.6 | gripper -1.60 .. 0.032 | reversed |

  Source: google-deepmind/mujoco_menagerie, commit 79a68d43c43bf2a2b281495be4c0fe7759506db2, `low_cost_robot_arm/low_cost_robot_arm.xml`, licence Apache-2.0. Its README names the arm (the low cost robot arm of Alexander Koch as updated to Koch v1.1), derives the model from s1lent4gnt/koch-v1-1 `simulation/follower.urdf`, and lists as step 7 "Added approximate joint limits". They are one contributor's approximations: not maker data, not measured here.
- Mapping, checked (EXO-849): with a base yaw of 90 deg and the signs above, the last arm link moves alike in both models (at most 3.2 mm and 0.05 deg apart over 300 random joint vectors), so joints 1 to 4 share their zero. At zero this URDF's gripper is rolled half a turn from the Menagerie model's (the fixed jaw is on the other side of the roll axis); joint 5 is a full turn in Menagerie, so only the seam of that turn moves. The gripper's sign and zero were read from the finger geometry: koch_ros `gripper_static_1.stl` and `gripper_moving_1.stl` placed by this URDF leave 3.0 mm between the fingers at zero and open with positive angles; Menagerie's finger pads leave 2.7 mm at zero and open with negative angles.
- The two sources differ on joints 1 and 5: LeRobot's driver (huggingface/lerobot fba4dcd, Apache-2.0, `src/lerobot/robots/koch_follower/koch_follower.py`: `record_calibration("extended_position", full_turn_motors=["shoulder_pan", "wrist_roll"])`) treats both as full turn. Joint 5 agrees; joint 1 is +-2.2 rad (126 deg) here against a full turn there. LeRobot records the ranges of joints 2, 3 and 4 on each robot at calibration and publishes none. The maker repository (jess-moss/koch-v1-1) gives no limits and no URDF.
- Only the `lower` and `upper` attributes of those six joints were changed; nothing else in the file.
