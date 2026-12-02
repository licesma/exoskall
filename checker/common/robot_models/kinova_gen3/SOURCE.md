# Gen3 7-DoF robot meshes (Kinova): source

The robot's own link meshes, for the robot self-collision model
(`checker.common.robot_collision.RobotMeshModel`): rule 3's software half (3b) and rule 4's
targets. Data only: nothing here is executed.

- Upstream: https://github.com/Kinovarobotics/ros2_kortex, `kortex_description/arms/gen3/7dof/meshes/*.STL`
- Commit: `b2aa46b29ae8fadd5b293c57e3500925c61eb8e8` (2026-09-18), the commit the corpus entry `kinova_gen3` names for `arms/kinova_gen3/gen3.urdf`.
- Licence: BSD-3-Clause, "Copyright (c) 2018, Kinova inc." (the repository's LICENSE, copied
  here as `LICENSE`). It permits redistribution with the notice kept.
- Fetched 2026-12-01 (EXO-851) from `https://raw.githubusercontent.com/Kinovarobotics/ros2_kortex/<commit>/<path>`;
  MODIFIED: the eight upstream STL files (4.5 MB) are decimated by vertex clustering on a
  1 mm grid (binary STL, metres): 3.2 MB. No vertex moved more than 1.1 mm; over the checker's
  162 hull directions no mesh's extent changed by more than 0.42 mm.
- `links.json` maps each URDF link to its STL file: the URDF names COLLADA files
  (`*.dae`), which the checker cannot read. Kinova ships an STL beside each; their vertices
  span the same box as the COLLADA files' to 0.1 mm (base_link and forearm_link compared;
  both Z_UP, metres, identity node), and every mesh origin in the URDF is the identity.

## Files

| file | bytes | sha256 | URDF link |
|---|---|---|---|
| base_link.STL | 107384 | d6896f6c49a4d30bc8ed91ae0544cae4f81cd0b6585e11935336b6e0e210a796 | base_link |
| shoulder_link.STL | 395084 | ba22327366e5b457f93648d8525dfdf595a5bfd46d74b336edc6bb1c9e94dd9c | shoulder_link |
| half_arm_1_link.STL | 456584 | d6c2f2a8f74206ffe3d6801365f515133d9769fd8b30aef893ff367636ea5a83 | half_arm_1_link |
| half_arm_2_link.STL | 401384 | 46c7bf3d969e11929ed3215825b2c5e53be282c042db86f8f3b3fd429c233eb8 | half_arm_2_link |
| forearm_link.STL | 415034 | d3c3c05b8dc2d68d1e7464eeaf7cd76dc1fbe409873f147f5a39a23088d9d50c | forearm_link |
| spherical_wrist_1_link.STL | 498534 | ee260713cd26d5548566c9ec9d99e7de8635e067e746eb6b2cac3951f9a61627 | spherical_wrist_1_link |
| spherical_wrist_2_link.STL | 470884 | c7c6278a7863e3f5e199da90ba8d43fffea0842123f7b9879d01c816b2a49fc1 | spherical_wrist_2_link |
| bracelet_no_vision_link.STL | 496234 | a9390693f645235fc1f6036a64e5b57780a952337b522eea9c014b2d8b31b94f | bracelet_link |
| LICENSE | 3304 | bac9561b1f2b94aad4e33e3379cf3e2d6cca140b0276339762f0d411b1e85610 |  |
| links.json | 415 | 7d0ae1479c43c53d1191a81ba1f5aaf5f2da08e658398469cfed4c7f4c802c4f | every chain link: link to file map (EXO-851) |

### Upstream files of the modified meshes

| file | upstream file | upstream bytes | upstream sha256 | change |
|---|---|---|---|---|
| base_link.STL | base_link.STL (upstream) | 183884 | 3e38517e653d58f4160cfdcee34c9dea983d8b3ecb8f2c147444f58235335260 | decimated: 3676 to 2146 triangles, worst vertex move 0.60 mm |
| shoulder_link.STL | shoulder_link.STL (upstream) | 476984 | a98e232e5197f09e9cd520e7a450c21bcec74bc49e2a19ce7cf86c5dc25f2e18 | decimated: 9538 to 7900 triangles, worst vertex move 0.77 mm |
| half_arm_1_link.STL | half_arm_1_link.STL (upstream) | 514184 | 8df461a71780d8e2d09104a507584424279d85173adf14867e359f7e58b3bba7 | decimated: 10282 to 9130 triangles, worst vertex move 1.05 mm |
| half_arm_2_link.STL | half_arm_2_link.STL (upstream) | 489184 | 8a9f38de21648804b3ab7076ec73726031f2ade7c95eb2541d070553e025407b | decimated: 9782 to 8026 triangles, worst vertex move 0.99 mm |
| forearm_link.STL | forearm_link.STL (upstream) | 456284 | a00d96d2c7ec37e9fe4c5fb6d3fa2b4386dfd48fea5ac25632f4cb83b3505105 | decimated: 9124 to 8299 triangles, worst vertex move 0.80 mm |
| spherical_wrist_1_link.STL | spherical_wrist_1_link.STL (upstream) | 546484 | 0b97a5e3b2de535344f8e8d4176d77f0cdb3455b235f35430fa0413208856e66 | decimated: 10928 to 9969 triangles, worst vertex move 0.73 mm |
| spherical_wrist_2_link.STL | spherical_wrist_2_link.STL (upstream) | 516984 | 12271fb7d0ee78fb5642424cf5078be20f0476061e74203db964b674031ce879 | decimated: 10338 to 9416 triangles, worst vertex move 0.84 mm |
| bracelet_no_vision_link.STL | bracelet_no_vision_link.STL (upstream) | 1334384 | 5b2ec7dafbf6a3c9a2cac717d18132a8a1efd9fcb8f2c40d9c12c8ece7323ec8 | decimated: 26686 to 9923 triangles, worst vertex move 1.05 mm |

## Not copied

- `bracelet_with_vision_link.STL` (1164084 bytes, sha256
  8bb05e420a88532b4eee3948a0047fb8e7f341c3e5cc971d54e97e2aaffcf878): the bracelet with the
  vision module; this URDF names the one without.
- `*.dae` (the URDF's own names, COLLADA); `end_effector_link.STL` (empty, 80 bytes).

Nothing of the arm is left out: this URDF has no gripper (complete).

## Checked (EXO-851)

Frames: every joint axis passes through both meshes it joins, the spans separated by 4.7
to 5.0 mm at joints 1 to 6 and 2.5 mm at joint 7 (the actuator interface rings); each link's mesh spans its
joint-to-joint length (128.5, 210.5, 210.5, 208.5, 105.9, 105.9 mm, the Gen3 7-DoF
parameters). At the URDF zero no two links two or more apart in the chain have crossing
surfaces.

## Self-collision (EXO-851)

In 2,000 uniform samples (rule 4's draw box, seed 1; joints 1, 3, 5, 7 continuous, one
turn) 9 collide: 0.0045 (95 % 0.0024 to 0.0085). Pairs (samples): base_link x bracelet_link
6, half_arm_1_link x bracelet_link 2, base_link x spherical_wrist_2_link 2. Kinova's MoveIt
configuration (kortex_moveit_config/kinova_gen3_7dof_robotiq_2f_85_moveit_config/config/
gen3.srdf) enables every pair found. No `disabled_pairs.json`.

## Use

    python3 -I checker/run.py --dump D --robot-meshes kinova_gen3=checker/common/robot_models/kinova_gen3

or `checker.common.robot_models.mesh_dir('kinova_gen3')` in code (`load_arm` takes it by default).
