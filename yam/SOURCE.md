# YAM URDF source

- Upstream: https://github.com/i2rt-robotics/i2rt, path `i2rt/robot_models/arm/yam/v1/`
- Files: `yam.urdf`, `README.md`, copied byte for byte, nothing edited.
- Fetched 2026-11-27 at upstream `main` = `efd1e43186abfc5a9659d8d50823dbc900198447`
  (committed 2026-11-25). Last upstream commit touching `yam.urdf`: `120c3c81400171174604e503943f8d1ebc891058`
  (2026-09-17).
- Not copied: `yam.xml` (MuJoCo) and `assets/` (STL meshes); the generator reads joints only.
- Used by `BuildArmGen.YAM_SPEC` (EXO-471): joints `joint1`..`joint6`; the gripper and its
  prismatic `joint7` / `joint8` are not part of the arm.
