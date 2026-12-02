# Jaco2 6-DoF (j2n6s300) robot meshes (Kinova): source

The robot's own link meshes, for the robot self-collision model
(`checker.common.robot_collision.RobotMeshModel`): rule 3's software half (3b) and rule 4's
targets. Data only: nothing here is executed.

- Upstream: https://github.com/Kinovarobotics/kinova-ros, `kinova_description/meshes/*.STL`
- Commit: `924781d3dfe241b2b94b3c72a804b80d3658cf02` (2023-02-01), the commit the corpus entry `kinova_jaco2` names for `arms/kinova_jaco2/j2n6s300.urdf`.
- Licence: BSD-3-Clause, "Copyright (c) 2017, Kinova Robotics inc." (the repository's
  LICENSE, copied here as `LICENSE`). It permits redistribution with the notice kept.
- Fetched 2026-12-01 (EXO-851) from `https://raw.githubusercontent.com/Kinovarobotics/kinova-ros/<commit>/<path>`;
  byte for byte, nothing edited (2.2 MB, metres).
- `links.json` maps each URDF link to its STL file: the URDF names COLLADA files
  (`*.dae`). Kinova ships an STL beside each; their vertices span the same box as the COLLADA
  files' to 0.1 mm (all six compared; Z_UP, metres, identity node), and the URDF gives no mesh
  origin. Links 4 and 5 share `wrist.STL`, as the URDF's `wrist.dae`.

## Files

| file | bytes | sha256 | URDF link |
|---|---|---|---|
| base.STL | 853484 | 5889fe8e3c490dc41b8532c92deb7895dbf62ecd1544bd43942681efe0336b60 | j2n6s300_link_base |
| shoulder.STL | 410184 | 142067f7985c4fe9cdd94738a0fa8a7fa2d0ed713851d275c4491048b6157e99 | j2n6s300_link_1 |
| arm.STL | 410884 | cc77aeb83ea0e648fd4e028fa5dcca91c14af098cbd27a19c44befe4e5792a92 | j2n6s300_link_2 |
| forearm.STL | 350384 | 48cdf606a4d84b329bdb37508cc2aac522312ad61c216c3dbc8106f7df022256 | j2n6s300_link_3 |
| wrist.STL | 184384 | 8b71f21d669472de8b29eb08f296940a236f8fafd39165fb4d44aeeeba79c6bc | j2n6s300_link_4, j2n6s300_link_5 |
| LICENSE | 1545 | fa6e45356518c17cef29a3d570a64e48c4961af64f29a157dc41ee4e9382db14 |  |
| links.json | 295 | b58bab9c1f1d7a2a878ce2139bff630b3b8e91b673cf42674a2f557a8aac36d9 | every chain link: link to file map (EXO-851) |

## Not copied

- `hand_3finger.STL` (1395484 bytes, sha256
  7e1a0ecb85ee2c8213ec197e75e53c30dbfcca06ca114bef1a1a80c798349a22), the mesh of the chain's
  tip link `j2n6s300_link_6`, the three-finger hand: listed in `links.json` but left out as
  YAM's gripper was, so the model is PARTIAL (links without a mesh: j2n6s300_link_6). Same open
  question as YAM.
- `ring_big`, `ring_small` (visual-only trim rings; each link has a <collision> mesh), the
  finger meshes, the `*.dae` files and the other arms' meshes.

## Checked (EXO-851)

Frames: every joint axis passes through both meshes it joins, the spans meeting with no
gap; each link's mesh spans its joint-to-joint length (arm 410.0, forearm 207.6, wrist
74.1 mm, Kinova's D2, D3 and the wrist offsets). THE URDF ZERO IS NOT A POSE OF THIS ARM:
joints 2 and 3 are limited to 47 to 313 and 19 to 341 deg, and at zero the arm folds through
itself: eight pairs two or more apart cross (the base with links 2 to 5, links 1 and 2 with
links 4 and 5). The checker skips the
convex pieces overlapping at zero (65 piece pairs); in 2,000 samples that hides 2 of 31
colliding samples (0.0145 against 0.0155 with the pieces taken at the upright pose 0, 180,
180, 0, 0, 0, where nothing two or more apart touches).

## Self-collision (EXO-851)

In 2,000 uniform samples (rule 4's draw box, seed 1; joints 1, 4, 5, 6 continuous, one
turn) 29 collide as the checker counts them: 0.0145 (95 % 0.010 to 0.021). Pairs (samples):
link_2 x link_5 16, link_base x link_5 14, link_base x link_4 7, link_1 x link_5 3. Kinova's
MoveIt configuration (kinova_moveit/robot_configs/j2n6s300_moveit_config/config/
j2n6s300.srdf) enables every pair found. No `disabled_pairs.json`.

## Use

    python3 -I checker/run.py --dump D --robot-meshes kinova_jaco2=checker/common/robot_models/kinova_jaco2

or `checker.common.robot_models.mesh_dir('kinova_jaco2')` in code (`load_arm` takes it by default).
