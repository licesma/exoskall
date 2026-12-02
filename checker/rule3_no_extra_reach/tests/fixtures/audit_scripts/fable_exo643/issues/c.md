Commit 7051a5b. The builder's named weak spot, measured. Question 2 of EXO-641.

**UR5e shoulder_lift (+-360).** `d = stored_dump('ur5e')`; `link_23` stop_block `centre_deg += x`.
- x = 164: contacts [-329, 1], passes.
- x = 166, 170, 180, 194: no contacts, `R3a stop travel undefined`.
- x = 196: [-1, 329], passes.

For every x the travel is one 330 deg arc inside +-360 (x = 180: [-345, -15]). A 30 deg band of placements fails for no mechanical reason. Should: PASS for all.

**A 400 deg joint.** UR5e URDF with shoulder_lift at +-200 deg (`urdf_with_limits`, `forget_urdf_hash`); `link_23` stop `half_deg = 82.5`, `centre_deg = 168.00225 - 280` (travel [10, 190]). Returns `R3a stop travel undefined`. Should: PASS.

**Sawyer right_j6 (+-270.001, 540 deg).** An end link with a single-turn stop on A7 (`plant_end_link`, in the W1 issue), `centre = 348.00225 + x`.
- x = 0: [-165, 165], passes. x = 104: [-269, 61], passes. x = 255: [-60, 270], passes.
- x = 106: [-271, 59], fails by 1 deg. x = 200: [-5, 325], fails. Correct: no turn holds those arcs.
- x = 180: `R3a stop travel undefined`. Right verdict, wrong reason: the travel is [15, 345], 75 deg past +270.

**Panda gen-v2 joint7 (capped, +-166.003), no window.** Stop turned 1.003 deg: passes; 1.004: fails by 0.00094 deg. Correct.

Cause: contacts are searched from mid-range, then zero (stops.py:140); when both lie in the dead wedge there are none. With gen-v3's stated window the right turn is found, but then a claim decides (W6 issue). Fix: the closed form there.
