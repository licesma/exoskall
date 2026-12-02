# SO-101 robot meshes (The Robot Studio / Hugging Face): source

The robot's own link meshes, for the robot self-collision model
(`checker.common.robot_collision.RobotMeshModel`): rule 3's software half (3b) and rule 4's
targets. Data only: nothing here is executed.

- Upstream: https://github.com/TheRobotStudio/SO-ARM100, path `Simulation/SO101/assets/` (the
  meshes `Simulation/SO101/so101_new_calib.urdf` names for <collision> and <visual> alike)
- Commit: `141aea7bcac2744d92998e30268c413202a56f96` (2026-11-20), the commit the corpus entry
  `so101` names for `arms/so101/so101_new_calib.urdf`.
- Licence: Apache-2.0 (the repository's LICENSE, copied here as `LICENSE`; no NOTICE file
  upstream). It permits redistribution of modified files with the licence included and the
  changes stated (section 4b): they are stated here and in each STL's header.
- Fetched 2026-12-01 (EXO-794) from
  `https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/<commit>/<path>`.
- MODIFIED: the upstream files (13.3 MB for these eleven) are decimated by vertex clustering on a
  0.5 mm grid (each grid cell's vertices replaced by their mean; degenerate and repeated
  triangles dropped; binary STL, metres): 3.6 MB. No vertex moved more than 0.56 mm; over the
  checker's 162 hull directions no mesh's extent changed by more than 0.16 mm. The upstream
  file and its sha256 are in the second table.

## Files

| file | bytes | sha256 | URDF link |
|---|---|---|---|
| base_motor_holder_so101_v1.stl | 146834 | a00559c63d42463c22cb393a0c273ff4bbd0b9b0db6b6fdf717ee4cdb3ee3d86 | base_link |
| base_so101_v2.stl | 350134 | d05191048bce26922126c43efdd9ced386e91fe20f436bc39288c55f2dc2427d | base_link |
| sts3215_03a_v1.stl | 218484 | 859c90f20577c01cccce57df23e92330d88153080c0726daa64d96d8a2c187b4 | base_link, shoulder_link, upper_arm_link, lower_arm_link, gripper_link |
| waveshare_mounting_plate_so101_v2.stl | 36384 | 5d3762b4658db662d055dc38c0dd7d33032694022f30e6b02d3e93a8c7bc6784 | base_link |
| motor_holder_so101_base_v1.stl | 171234 | b2c0bdcfbb5a4a95de411742715a9e124ef9e8a0fcc3db4b4e7e11b970468eec | shoulder_link |
| rotation_pitch_so101_v1.stl | 457584 | 0d15fbc90ebaed56bc8b41cdc73e89b37612773f2f0df063506fd38883c2aaf0 | shoulder_link |
| upper_arm_so101_v1.stl | 614634 | 15571d14030c53d5271db0181e55c04a9de611fb67106051bd9bd1bb888977d1 | upper_arm_link |
| under_arm_so101_v1.stl | 677384 | 79bc19c37704eb2c43a172d8ab1f2ce88d34fc9782745dc52787677ee614f19a | lower_arm_link |
| motor_holder_so101_wrist_v1.stl | 174284 | ff5ee9b3e255540af4a94056f31d6d6aa59f6539dfeaa7199e52e0b8c3bf867f | lower_arm_link |
| sts3215_03a_no_horn_v1.stl | 177684 | a65bc746f2eb32aba8be37a6099947ea9c6c412e5755d2e0bb0c4d2a877d1fa5 | wrist_link |
| wrist_roll_pitch_so101_v2.stl | 563434 | 4f0541fa58a7957aaec608360621aef54ddf74b7ac29697bd4c86ff1b284af20 | wrist_link |
| LICENSE | 11357 | c71d239df91726fc519c6eb72d318ec65820627232b2f796219e87dcf35d0ab4 |  |

### Upstream files of the modified meshes

| file | upstream file | upstream bytes | upstream sha256 | change |
|---|---|---|---|---|
| base_motor_holder_so101_v1.stl | base_motor_holder_so101_v1.stl | 1877084 | 8cd2f241037ea377af1191fffe0dd9d9006beea6dcc48543660ed41647072424 | decimated: 37540 to 2935 triangles, worst vertex move 0.42 mm |
| base_so101_v2.stl | base_so101_v2.stl | 471584 | bb12b7026575e1f70ccc7240051f9d943553bf34e5128537de6cd86fae33924d | decimated: 9430 to 7001 triangles, worst vertex move 0.39 mm |
| sts3215_03a_v1.stl | sts3215_03a_v1.stl | 954084 | a37c871fb502483ab96c256baf457d36f2e97afc9205313d9c5ab275ef941cd0 | decimated: 19080 to 4368 triangles, worst vertex move 0.44 mm |
| waveshare_mounting_plate_so101_v2.stl | waveshare_mounting_plate_so101_v2.stl | 62784 | e197e24005a07d01bbc06a8c42311664eaeda415bf859f68fa247884d0f1a6e9 | decimated: 1254 to 726 triangles, worst vertex move 0.22 mm |
| motor_holder_so101_base_v1.stl | motor_holder_so101_base_v1.stl | 1129384 | 31242ae6fb59d8b15c66617b88ad8e9bded62d57c35d11c0c43a70d2f4caa95b | decimated: 22586 to 3423 triangles, worst vertex move 0.46 mm |
| rotation_pitch_so101_v1.stl | rotation_pitch_so101_v1.stl | 883684 | 9be900cc2a2bf718102841ef82ef8d2873842427648092c8ed2ca1e2ef4ffa34 | decimated: 17672 to 9150 triangles, worst vertex move 0.39 mm |
| upper_arm_so101_v1.stl | upper_arm_so101_v1.stl | 1303484 | 475056e03a17e71919b82fd88ab9a0b898ab50164f2a7943652a6b2941bb2d4f | decimated: 26068 to 12291 triangles, worst vertex move 0.43 mm |
| under_arm_so101_v1.stl | under_arm_so101_v1.stl | 1975884 | d01d1f2de365651dcad9d6669e94ff87ff7652b5bb2d10752a66a456a86dbc71 | decimated: 39516 to 13546 triangles, worst vertex move 0.48 mm |
| motor_holder_so101_wrist_v1.stl | motor_holder_so101_wrist_v1.stl | 1052184 | 887f92e6013cb64ea3a1ab8675e92da1e0beacfd5e001f972523540545e08011 | decimated: 21042 to 3484 triangles, worst vertex move 0.46 mm |
| sts3215_03a_no_horn_v1.stl | sts3215_03a_no_horn_v1.stl | 865884 | 75ef3781b752e4065891aea855e34dc161a38a549549cd0970cedd07eae6f887 | decimated: 17316 to 3552 triangles, worst vertex move 0.44 mm |
| wrist_roll_pitch_so101_v2.stl | wrist_roll_pitch_so101_v2.stl | 2699784 | 6c7ec5525b4d8b9e397a30ab4bb0037156a5d5f38a4adf2c7d943d6c56eda5ae | decimated: 53994 to 11267 triangles, worst vertex move 0.56 mm |

## Not copied

- `wrist_roll_follower_so101_v1.stl` (1439884 bytes, sha256
  4b17b410a12d64ec39554abc3e8054d8a97384b2dc4a8d95a5ecb2a93670f5f4), the fixed jaw on the
  chain's tip link `gripper_link`: left out as YAM's gripper was; the model is PARTIAL (files
  absent: wrist_roll_follower_so101_v1.stl).
- NOTE: `gripper_link` still gets a mesh: its other file, `sts3215_03a_v1.stl` (the gripper
  servo), is the same file as the servos of the base, shoulder, upper arm and lower arm, and the
  checker finds meshes by file name. Leaving the servo out would need a per-link file map
  (see `kuka_iiwa14/links.json`).
- `moving_jaw_so101_v1.stl` (the moving jaw, the `gripper` joint, off the arm chain); the
  leader arm's `Handle_SO101.stl`, `Trigger_SO101.stl`, `Wrist_Roll_SO101.stl`; the wrist camera
  meshes (another URDF).

## Checked (EXO-794)

Frames: every arm joint's axis passes through both meshes it joins (servo in one, bracket in the
other, spans overlapping by 36 mm); each joint origin lies on the servo horn (0.1 mm from the
parent's mesh); the meshes span the joint-to-joint lengths (upper arm 116.0, lower arm 135.0,
wrist 63.7 mm). At the URDF zero no two links two or more apart in the chain have crossing
surfaces. The maker publishes no self-collision matrix.

## Use

    python3 -I checker/run.py --dump D --robot-meshes so101=checker/common/robot_models/so101

or `checker.common.robot_models.mesh_dir('so101')` in code (`load_arm` takes it by default).
