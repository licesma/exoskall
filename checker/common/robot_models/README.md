# Vendored robot models

The robots' own link meshes, for the robot self-collision model
(`checker.common.robot_collision`): rule 3's software half (3b, information) and rule 4's
targets (a robot pose where the robot hits itself is no target). One folder per corpus arm key;
each folder's SOURCE.md gives the upstream, the commit the corpus names, the licence and every
file with its bytes and sha256 (checked by `tests/test_robot_models.py`). Data only.

| arm | upstream | licence | files | since |
|---|---|---|---|---|
| yam | i2rt-robotics/i2rt @efd1e43 | MIT | 6 STL, byte for byte | EXO-638 |
| wx250s | Interbotix/interbotix_ros_manipulators @0bb2b0e | BSD-3-Clause | 6 STL, byte for byte | EXO-794 |
| vx300s | same | BSD-3-Clause | 6 STL, byte for byte | EXO-794 |
| so101 | TheRobotStudio/SO-ARM100 @141aea7 | Apache-2.0 | 11 STL, decimated (0.5 mm vertex clustering, extents within 0.16 mm) | EXO-794 |
| ur5e | Universal_Robots_ROS2_Description @0eb1a86, collision set | BSD-3-Clause | 7 STL, byte for byte | EXO-794 |
| franka_panda | Gepetto/example-robot-data @d9fd825, collision set | Apache-2.0 | 8 STL, byte for byte; `disabled_pairs.json` | EXO-794 |
| kuka_iiwa14 | RobotLocomotion/models @a7ba22f (Drake), from iiwa_stack | BSD | 8 STL converted from OBJ; `links.json` | EXO-794 |
| xarm7 | xArm-Developer/xarm_ros2 @ac736c9 | BSD-3-Clause | 8 STL, byte for byte | EXO-851 |
| kinova_gen3 | Kinovarobotics/ros2_kortex @b2aa46b | BSD-3-Clause | 8 STL, decimated (1 mm vertex clustering, extents within 0.42 mm); `links.json` | EXO-851 |
| franka_fr3 | frankarobotics/franka_description @7aeeddc, collision set | Apache-2.0 | 8 STL, byte for byte | EXO-851 |
| piper | agilexrobotics/Piper_ros @ac41fcb | MIT | 7 STL, decimated (2 mm vertex clustering, extents within 0.63 mm) | EXO-851 |
| kinova_jaco2 | Kinovarobotics/kinova-ros @924781d | BSD-3-Clause | 5 STL, byte for byte; `links.json` | EXO-851 |
| flexiv_rizon4 | flexivrobotics/flexiv_description @2fc4f62, collision set | Apache-2.0 | 8 STL (coarse hulls), byte for byte | EXO-851 |
| ur10e | Universal_Robots_ROS2_Description @0eb1a86, collision set | BSD-3-Clause | 7 STL, byte for byte | EXO-851 |
| ur3e | Universal_Robots_ROS2_Description @0eb1a86, collision set | BSD-3-Clause | 7 STL, byte for byte | EXO-851 |
| xarm6 | xArm-Developer/xarm_ros2 @ac736c9 | BSD-3-Clause | 7 STL, byte for byte | EXO-851 |
| kuka_iiwa7 | facebookresearch/differentiable-robot-model @d7bd1b3 (iiwa_stack's files) | MIT over BSD-2-Clause | 8 STL, byte for byte | EXO-851 |
| unitree_z1 | unitreerobotics/unitree_ros @de7f712 | BSD-3-Clause | 7 STL, decimated (2 mm vertex clustering, extents within 0.26 mm); `links.json` | EXO-851 |

## Choices and their effects

| Choice | Effect |
|---|---|
| Arm links only: the gripper bodies are left out (YAM's gripper, the Interbotix gripper link and bar, the Panda hand, SO-101's fixed jaw; from EXO-851 the PiPER gripper base and the Jaco2 hand; SO-101's gripper servo stays, it shares its file with the arm servos). An open choice: the device carries a different tool (EXO-794 owner question 1) | the models are PARTIAL where the URDF names those files, and say so; self-collision shares in 2,000 samples with the grippers in: WidowX 0.078 to 0.091, ViperX 0.057 to 0.077, Panda 0.079 to 0.096, SO-101 0.133 to 0.142 |
| `links.json` ({URDF link: [STL file]}, metres, link frame) replaces the URDF's mesh names | the KUKA URDF names cylinders, glTF and OBJ, the Kinova Gen3 and Jaco2 URDFs COLLADA, the Z1 URDF cylinders and COLLADA (EXO-851), which the checker cannot read; without the map the folder is inert ("needs robot meshes"); a malformed map makes the model unavailable |
| `disabled_pairs.json`: a pair is never tested only where the MAKER documents it, its source cited | Panda: panda_link5 x panda_link7, disabled as "Default" in Franka's SRDF (its padded meshes overlap at the default pose): it was 98 of Panda's 158 hits in 2,000 samples (0.079 to 0.031). No other arm has one (Interbotix and UR SRDFs enable every pair; Drake filters 5-6-7 of the iiwa, where nothing collides) |
| Piece pairs already overlapping at the URDF zero are skipped (checker.common.robot_collision, unchanged) | a pair whose meshes cross at zero is still tested on its other pieces: why Panda's pair needed the declaration |
| The pieces overlapping at the URDF zero are skipped (above) even where that zero is no pose of the arm | Jaco2 (EXO-851): joints 2 and 3 exclude zero, the arm folds through itself there and 65 piece pairs are skipped; it hides 2 of 31 colliding samples in 2,000 (0.0145 against 0.0155 with the pieces taken upright). Z1 (EXO-851): its zero is the folded rest pose at two joint limits, the wrist on the upper arm (meshes crossing by up to 15 mm): 19 piece pairs skipped, 111 against 120 colliding samples of 2,000 |

## Not vendored (EXO-851)

The headline 20 without a model after EXO-851, and why.

| arm | why | what would do |
|---|---|---|
| koch_v11 | The corpus source (Maverobot/koch_ros @5414987, MIT) says in its README that its meshes are "not accepted as collision/safety geometry": the forearm is about 10 mm short of the 100.5 mm joint spacing. Measured: link3's distal bracket covers only four of eight 45 deg sectors round joint 4 (its proximal one a full ring round joint 3) | MuJoCo Menagerie's low_cost_robot_arm collision meshes (Apache-2.0, the source of the corpus limits) fitted to this URDF's link frames, link by link (not done) |
| arx_l5 | The URDF names `meshes/L5/*.STL`, which neither the corpus source (real-stanford/arx5-sdk @36eabcb) nor ARX's model repository (ARXroboticsX/ARX_Model, no licence file) publishes. MuJoCo Menagerie's arx_l5 (BSD-3-Clause, ARXrobotics; derived from ARX_Model X5A) has another wrist: its joint 5 and 6 origins lie 6.9 and 4.8 mm from this URDF's, and its meshes leave a 15.7 mm gap along joint 6 in this URDF's frames | ARX's own L5 meshes for this URDF; or Menagerie's base to link4 only (frames within 0.05 mm), a partial model without the wrist |
