# PiPER robot meshes (AgileX Robotics): source

The robot's own link meshes, for the robot self-collision model
(`checker.common.robot_collision.RobotMeshModel`): rule 3's software half (3b) and rule 4's
targets. Data only: nothing here is executed.

- Upstream: https://github.com/agilexrobotics/Piper_ros, `src/piper_description/meshes/` (the STL files the URDF names for <collision> and
  <visual> alike)
- Commit: `ac41fcbcdda598f01b51cf6175ed9a24d0dacadc` (2026-03-04), the commit the corpus entry `piper` names for `arms/piper/piper_description.urdf`.
- Licence: MIT, "Copyright (c) 2024 RosenYin" (the repository's LICENSE, copied here as
  `LICENSE`). MIT permits redistribution with the notice kept.
- Fetched 2026-12-01 (EXO-851) from `https://raw.githubusercontent.com/agilexrobotics/Piper_ros/<commit>/<path>`;
  MODIFIED: the seven upstream files (8.3 MB) are decimated by vertex clustering on a
  2 mm grid (each cell's vertices replaced by their mean; degenerate and repeated triangles
  dropped; binary STL, metres): 3.0 MB. No vertex moved more than 2.2 mm; over the checker's
  162 hull directions no mesh's extent changed by more than 0.63 mm. Upstream files and sha256
  in the second table.

## Files

| file | bytes | sha256 | URDF link |
|---|---|---|---|
| base_link.STL | 342584 | f1789fecfbd3c24c323797e7b4c4d3911738636e24a3fb33049437af8cbf45f8 | base_link |
| link1.STL | 183684 | 68aa004d8c93643a7712f7706840cd194c2836237f12072901291f76622d8c49 | link1 |
| link2.STL | 1307934 | cf1ce1616420dd2de05eab790733c802dfb7df47e9858623a7993e3bc49981f3 | link2 |
| link3.STL | 607034 | 239ef1ac6092de80c808578bbaa4e055ede55559b8dbf5be3f8351825e254e51 | link3 |
| link4.STL | 268684 | fb7bc0c00e6599fcd33b43dd6b971436273c515ebbd365a56920fd91733dcabb | link4 |
| link5.STL | 281034 | 7bfce64bd67b366e290b526255960530fcf1ba2f90fcee68a29e6c493b0d94b3 | link5 |
| link6.STL | 34484 | 93364812e59f21bc5cdcb3889f6643a9178041c2249cec86c44357c71ed1fe57 | link6 |
| LICENSE | 1065 | e32d78fd3761052ab0b2bb42fef8a7a9ad3f298d315d305333c349d2aff1f134 |  |

### Upstream files of the modified meshes

| file | upstream file | upstream bytes | upstream sha256 | change |
|---|---|---|---|---|
| base_link.STL | base_link.STL (upstream) | 607384 | fd4a3d6d0266205fe3f725f048645be66592c23564db22e08b0807d5569b2c64 | decimated: 12146 to 6850 triangles, worst vertex move 1.82 mm |
| link1.STL | link1.STL (upstream) | 447784 | 9ee6e1d67c0241f42a0dbaf5c676d19230375ed078ee1943bb8c4c37ab303d14 | decimated: 8954 to 3672 triangles, worst vertex move 1.61 mm |
| link2.STL | link2.STL (upstream) | 3658384 | 0d37675b699b643f2e15348de99aed535fac10dc5f09a79b8e4b0acfaf4e0378 | decimated: 73166 to 26157 triangles, worst vertex move 2.08 mm |
| link3.STL | link3.STL (upstream) | 1845784 | e8ae51f17c0c7f6d67b753922e2cc269f5e8372a65734f859231639a64fe8fad | decimated: 36914 to 12139 triangles, worst vertex move 2.13 mm |
| link4.STL | link4.STL (upstream) | 877984 | efa33022976218f246f736a6133494b5d0e5486e8b50b52900c42f285ae85558 | decimated: 17558 to 5372 triangles, worst vertex move 1.97 mm |
| link5.STL | link5.STL (upstream) | 833684 | a1c69d1c7f6f8c60e2c82331c0f444725200ed4053d3e5ec23aa82cb5db5b29f | decimated: 16672 to 5619 triangles, worst vertex move 2.05 mm |
| link6.STL | link6.STL (upstream) | 58884 | 88374973bc3bd9e7389b5853cd6e555af9731c30b658b1ee6f85be34a126cb92 | decimated: 1176 to 688 triangles, worst vertex move 1.16 mm |

## Not copied

- `gripper_base.STL` (649484 bytes, sha256
  2895bfa6f1eef2d0ad2cb9dfdedd5f6c760ec07388bcde2b4d1e412e1189c9cb), the gripper body, fixed
  to link6: left out as YAM's gripper was, so the model is PARTIAL (files absent:
  gripper_base.STL). Same open question as YAM (EXO-794).
- `link7.STL`, `link8.STL` (the fingers, prismatic joints off the arm chain); `meshes/dae/`
  (COLLADA copies and camera mounts).

## Checked (EXO-851)

Frames: every joint axis passes through both meshes it joins or through a bore centred
on it (link3 has a 13.5 mm bore round joint 3's axis and the base a 12.5 mm bore round joint
1's, each the same radius in all eight 45 deg sectors);
each link's mesh spans its joint-to-joint length (link2 285.0, link3 251.7 with link4's
housing, link5 91.0 mm). At the URDF zero no two links two or more apart in the chain have
crossing surfaces.

## Self-collision (EXO-851)

In 2,000 uniform samples (rule 4's draw box, seed 1) 54 collide: 0.027 (95 % 0.021 to
0.035). Pairs (samples): base_link x link5 47, base_link x link6 27, base_link x link4 25,
link1 x link5 9, link1 x link6 7. AgileX's MoveIt configuration without gripper
(src/piper_moveit/piper_no_gripper_moveit/config/piper_description.srdf) enables every pair
found. No `disabled_pairs.json`.

## Use

    python3 -I checker/run.py --dump D --robot-meshes piper=checker/common/robot_models/piper

or `checker.common.robot_models.mesh_dir('piper')` in code (`load_arm` takes it by default).
