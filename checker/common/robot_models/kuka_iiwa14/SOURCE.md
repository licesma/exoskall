# LBR iiwa 14 R820 robot meshes (Drake's model of the KUKA arm): source

The robot's own link meshes, for the robot self-collision model
(`checker.common.robot_collision.RobotMeshModel`): rule 3's software half (3b) and rule 4's
targets. Data only: nothing here is executed.

KUKA publishes no redistributable description; the corpus URDF is Drake's, and these are
Drake's collision meshes for it, not KUKA's own files.

- Upstream: https://github.com/RobotLocomotion/models, path
  `iiwa_description/meshes/iiwa14/collision/link_0.obj` to `link_7.obj`
- Commit: `a7ba22fa4f5488b494727e7a015acefd84befa9f` (2026-11-05), the commit the corpus entry
  `kuka_iiwa14` names for `arms/kuka_iiwa14/iiwa14_primitive_collision.urdf` (that URDF names
  `link_6.obj` and `link_7.obj` for links 6 and 7 and cylinders for links 0 to 5).
- Licence: BSD. `LICENSE.TXT` (Drake's note, copied): the files come from iiwa_stack (SHA
  2fa5bd5) under its licence, `iiwa_stack.LICENSE.txt` (copied: BSD-2-Clause, Orebro University
  2015, and BSD-3-Clause, TU Munich 2016), and Drake's changes are under Drake's licence,
  `drake.LICENSE.TXT` (copied from https://github.com/RobotLocomotion/drake, `LICENSE.TXT` at
  `d3e6f1be03c99502f9f19c5a6c25704400c2921e`: BSD-3-Clause, Robot Locomotion Group @ CSAIL).
  All permit redistribution with the notices kept.
- Fetched 2026-12-01 (EXO-794) from
  `https://raw.githubusercontent.com/RobotLocomotion/models/<commit>/<path>`.
- MODIFIED: each OBJ (MeshLab output, triangles) written as a binary STL, same triangles and
  vertices (float32), metres, in the link's own frame (2.2 MB).
- `links.json` maps each URDF link to its file, because the URDF's own <mesh> names are glTF
  (links 0 to 5, visual) and OBJ (6, 7): THE CHECKER AT 776266a CANNOT USE THIS FOLDER without
  reading that map (RobotMeshModel finds meshes by the URDF's file names and reads STL only;
  with this folder it finds none and reports "not computed, needs robot meshes").

## Files

| file | bytes | sha256 | URDF link |
|---|---|---|---|
| link_0.stl | 474784 | a3e4089c42e107e25722c1197b5b24a23283a5ca4df5dc1aca68b058fad72e9c | iiwa_link_0 |
| link_1.stl | 180884 | 08eff5ff63f2fe8e40cb14128f4f1d5173e465a3cabf579d7c302dfc4a31c3f0 | iiwa_link_1 |
| link_2.stl | 219884 | 9e762563fa7a7df7ec346e62d661a7f6423a1155130dfdf67fbad99cbe11d5e6 | iiwa_link_2 |
| link_3.stl | 230884 | f90df57e6a51fb7fce789016038f121e4ea271e59e0b729b4b847c4017aa166b | iiwa_link_3 |
| link_4.stl | 210984 | 410ca4f1b4505027f3f60eb09d0a9008b62fbc5c60ea19c2974cc65261df69ff | iiwa_link_4 |
| link_5.stl | 253284 | 4939f8f32b99fbae5a43ec43a73c41db962567fe96daf1c88c5bc84062e88c69 | iiwa_link_5 |
| link_6.stl | 164284 | 3882a5dc03c0a0552f272a23ee0443f59d5d167bb310aa155338ccbe77f6808f | iiwa_link_6 |
| link_7.stl | 569184 | d87c78f8346f29c11e1fdc02cc15d1d474fbff33f58a4dd875b14af1294a8b3e | iiwa_link_7 |
| LICENSE.TXT | 681 | 7428cdeae77bc2713e56fff8b195f0c611f9f325a2fe95707a3cd530acd9252e |  |
| iiwa_stack.LICENSE.txt | 3302 | c9ba722812a7dad9ae0da276a320b87b96fbb39e9a123835e14c9a67df2ba0cd |  |
| drake.LICENSE.TXT | 1698 | 68a284dd034413ae0b9c36b269c64e25d3dcf74c9356e0698e184a58ac2fd9e3 |  |
| links.json | 299 | 0082ca581953f1e89d2cdca95420d3b2453646a95a47639e921468372660ee41 | every link: link to file map (EXO-794) |

### Upstream files of the modified meshes

| file | upstream file | upstream bytes | upstream sha256 | change |
|---|---|---|---|---|
| link_0.stl | link_0.obj | 1035619 | 343ae078ae1b8a48d2d8defde289d0756f1aed777848313bdb274c68a8093efc | OBJ to binary STL, 9494 triangles, same vertices (float32) |
| link_1.stl | link_1.obj | 389418 | fd5560f181990e8a2db73ecc0bd94ea92e1e96e1c0f4c466619eb08063554cbd | OBJ to binary STL, 3616 triangles, same vertices (float32) |
| link_2.stl | link_2.obj | 471739 | 96ba10e674d192caaa6b9fabeb29c93be3765c317233219c8de9f874079b1fbb | OBJ to binary STL, 4396 triangles, same vertices (float32) |
| link_3.stl | link_3.obj | 494048 | 43d247bbf04d5a7e3c93df70ead8f2068c23b9548ab416cbe19f84288e2841e8 | OBJ to binary STL, 4616 triangles, same vertices (float32) |
| link_4.stl | link_4.obj | 453016 | 4d262aa9fe2b1bc980d2e2a0a7c60a0f151413244bd02f2ae6408869eb81c8a0 | OBJ to binary STL, 4218 triangles, same vertices (float32) |
| link_5.stl | link_5.obj | 541972 | 6a9131b35123b09e6d6d509b9b4098be2f33bc25c841f31aa54cc8ea3efafd2f | OBJ to binary STL, 5064 triangles, same vertices (float32) |
| link_6.stl | link_6.obj | 355862 | bfdba14c8462325caec427fe73ace2bbb24e4c604305840371c7b13ed1011ab1 | OBJ to binary STL, 3284 triangles, same vertices (float32) |
| link_7.stl | link_7.obj | 1241266 | cafe5f56d19435c9858398856ebb7fca04028bdd801b10bc1193fe0355826b4b | OBJ to binary STL, 11382 triangles, same vertices (float32) |

## Not copied

- `link_7_polytope.obj` (a 64-vertex hull of link 7, not named by this URDF).
- `meshes/iiwa14/visual/*.gltf` and `*.bin` (the URDF's visual meshes, glTF).

Nothing of the arm is left out (the URDF has no tool).

## Checked (EXO-794)

Frames: every arm joint's axis passes through both meshes it joins, the two spans meeting with
no gap and no overlap (each link's mesh begins 10 mm before its joint origin); each link's mesh
spans its joint-to-joint length (202.5, 204.5, 215.5, 184.5, 215.5, 81.0 mm), link 7's ends at
45 mm (the flange, `iiwa_link_ee_kuka`). At the URDF zero no two links two or more apart in the chain have crossing surfaces.
Drake's URDF filters links 5, 6 and 7 against each other (`iiwa_wrist`); the checker tests
5 x 7 (none found in 2,000 samples).

## Use

    python3 -I checker/run.py --dump D --robot-meshes kuka_iiwa14=checker/common/robot_models/kuka_iiwa14

or `checker.common.robot_models.mesh_dir('kuka_iiwa14')` in code (`load_arm` takes it by default).
