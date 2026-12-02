# Z1 robot meshes (Unitree Robotics): source

The robot's own link meshes, for the robot self-collision model
(`checker.common.robot_collision.RobotMeshModel`): rule 3's software half (3b) and rule 4's
targets. Data only: nothing here is executed.

- Upstream: https://github.com/unitreerobotics/unitree_ros, `robots/z1_description/meshes/collision/z1_Link00.STL` to `z1_Link06.STL`
- Commit: `de7f712acbe0b9dde77ca4e1c35183396c2a9b82` (2026-11-30), the commit the corpus entry `unitree_z1` names for `arms/unitree_z1/z1.urdf`.
- Licence: BSD-3-Clause, "Copyright (c) 2016-2022 HangZhou YuShu TECHNOLOGY CO.,LTD.
  (\"Unitree Robotics\")" (the repository's LICENSE, copied here as `LICENSE`). It permits
  redistribution with the notice kept.
- Fetched 2026-12-01 (EXO-851) from `https://raw.githubusercontent.com/unitreerobotics/unitree_ros/<commit>/<path>`;
  MODIFIED: the seven upstream files (8.9 MB) are decimated by vertex clustering on a 2 mm
  grid (binary STL, metres): 2.6 MB. No vertex moved more than 2.3 mm; over the checker's 162
  hull directions no mesh's extent changed by more than 0.26 mm.
- `links.json` maps each URDF link to its file: this URDF gives cylinders for <collision>
  (none at all on link01 and link05) and COLLADA for <visual>; the maker's collision STL files
  sit beside them upstream. Every mesh origin in the URDF is the identity.

## Files

| file | bytes | sha256 | URDF link |
|---|---|---|---|
| z1_Link00.STL | 200684 | 2dadf3009e7bd27981e2bc7898c0d46c060c0fecd043df2d26b8f5fcf66057e5 | link00 |
| z1_Link01.STL | 618484 | 2ec5a17a0e7266d8d89f37d1fa68a874ac842c86459a0e2563d472a9333be9fe | link01 |
| z1_Link02.STL | 595834 | 971862ff0d8c729d87a1f120561443d24a38b86567a397550aa17501e822fd10 | link02 |
| z1_Link03.STL | 679284 | 1e13d9aa7f415d61337f95dfd2e2def8b4ae7e6e8cf399719f5c27a036b6ebaa | link03 |
| z1_Link04.STL | 316684 | 2ec7ffdcf592df2c0ca108cb2d33b9beeb7af0c2832ea4f540a65f59fe9d4edd | link04 |
| z1_Link05.STL | 173134 | 9e0e011a47c3b1e2858290018910e90454f9d830c74dd1c4db378ad1a8f86a78 | link05 |
| z1_Link06.STL | 65384 | 4c8cb0778e68505868c0a57e8c7543a3a36990f0f6a2b3eec834d5a621bf4537 | link06 |
| LICENSE | 1558 | 84aac59fd3246e3ddc49d1387644e8fcf43b0def4f0b9fe687f372e90446df2d |  |
| links.json | 248 | 66d16514922042e203f298e1362462d93dd4f68e0ec9f82fc81cefb478907739 | every chain link: link to file map (EXO-851) |

### Upstream files of the modified meshes

| file | upstream file | upstream bytes | upstream sha256 | change |
|---|---|---|---|---|
| z1_Link00.STL | z1_Link00.STL (upstream) | 818684 | 8b5133619df3172ba789f6f1f90cff22e7147111d58179e342f75ed1cc3f2b43 | decimated: 16372 to 4012 triangles, worst vertex move 1.66 mm |
| z1_Link01.STL | z1_Link01.STL (upstream) | 2813284 | adcbf9d6ad81bcda1c5ecefc5247de8250b3b31ad93f9c2ec5303f03c5b8a55d | decimated: 56264 to 12368 triangles, worst vertex move 1.93 mm |
| z1_Link02.STL | z1_Link02.STL (upstream) | 1306284 | f9c01aa32fd77fb2b3504b2225842ba348d13d17afeee9a2b28e9856feaac762 | decimated: 26124 to 11915 triangles, worst vertex move 2.29 mm |
| z1_Link03.STL | z1_Link03.STL (upstream) | 1679084 | c1f70986e916438710718004e820b0298fda86590a30e3de79b0c54876c84141 | decimated: 33580 to 13584 triangles, worst vertex move 2.13 mm |
| z1_Link04.STL | z1_Link04.STL (upstream) | 1263884 | 93ec60a1583cfcf95ba7fbeb917eb8b860fbd6e146c2be3c3b98b083b7a5b505 | decimated: 25276 to 6332 triangles, worst vertex move 1.82 mm |
| z1_Link05.STL | z1_Link05.STL (upstream) | 901584 | 7a9408bb5438085f0305ee81c1e733422c5b31d168d6639de15deb07813a4b54 | decimated: 18030 to 3461 triangles, worst vertex move 1.63 mm |
| z1_Link06.STL | z1_Link06.STL (upstream) | 114584 | c5a7498bdb18767471b5c99ef3880847162015b8a48707c8aa5315d848b459a2 | decimated: 2290 to 1306 triangles, worst vertex move 1.10 mm |

## Not copied

- `z1_GripperStator.STL`, `z1_GripperMover.STL` (the gripper, not in this URDF);
  `meshes/visual/*.dae`.

Nothing of the arm is left out (complete).

## Checked (EXO-851)

Frames: every joint axis passes through both meshes it joins, or through a bore centred on
it (link01: 11.5 mm round joint 1, the same in all eight sectors); the spans meet within
0.4 mm at joints 3 to 6; each link's mesh spans its joint-to-joint length (link02 350.0,
link03 225.3, link04 70.0, link05 49.2 mm). The URDF zero is the arm's folded rest pose (joint
2 at its lower and joint 3 at its upper limit): there link02's surface crosses link04, link05
and link06 by up to 15 mm, the wrist lying on the upper arm. The checker skips those 19 piece
pairs (overlapping at zero); taken at 0, 45, -90, 0, 0, 0 instead, 120 samples of 2,000 collide
against 111.

## Self-collision (EXO-851)

In 2,000 uniform samples (rule 4's draw box, seed 1) 111 collide as the checker counts
them: 0.056 (95 % 0.046 to 0.066). Pairs (samples): link02 x link06 105, link02 x link05 75,
link02 x link04 38, link01 x link06 26. Unitree publishes no MoveIt matrix for the Z1 here.
No `disabled_pairs.json`.

## Use

    python3 -I checker/run.py --dump D --robot-meshes unitree_z1=checker/common/robot_models/unitree_z1

or `checker.common.robot_models.mesh_dir('unitree_z1')` in code (`load_arm` takes it by default).
