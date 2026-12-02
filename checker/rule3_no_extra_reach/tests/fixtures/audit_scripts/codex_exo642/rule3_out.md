**Verdict: needs rework.** Rule 3 can certify an unstopped finite joint and reject a stop whose entire travel lies inside the URDF limits. All 33 rule tests pass.

## MUST FIX

The cases below use `checker.common.testing.stored_dump` and `check(arm_of(d))`. Indices are zero-based.

| Defect | Reproduction, actual result, and expected result |
|---|---|
| The dump chooses the axis sign | On gen-v2 `yam`, set `modules[0].axis_sign=-1`. Unchanged geometry now **FAILS** by 30.00007°. It should **PASS**. Keeping that edit, set `links[0].stop_block.centre_deg=363.00228507652495`. The arm now **PASSES**, although its measured lower contact is −179.99985° against a limit near −150°. It should **FAIL**. Use the sign measured in `common/model.py:69` for the contact calculation in `common/stops.py:142`. |
| A label can hide a missing stop | On gen-v0 `kinova_gen3`, set `links[1].stop_block=None` and `modules[1].joint='joint_1'`. **PASS 7/7**. Finite `joint_2` has no stop and should **FAIL**. Independently, set `links[3].stop_block=None` and `modules[3].label='A2'` on a fresh dump. **PASS** again, because A4 borrows A2’s `link_23`. Bind rows to corpus joint order, look up carriers by module index, and validate the mapping. `common/stops.py:31,117`. |
| A block can have no material or no attachment | On gen-v0 `ur3e`, set `links[0].stop_block.half_deg=0`. **PASS 6/6** with a zero-volume stop. On gen-v2 `yam`, set `end_link.stop_block.z=[-3.6,-1]`. **PASS 6/6** with a block floating 1 mm below its pad. Both should **FAIL**. The second block overlaps the stator by 2.6 mm axially, but nothing carries it around with the rotor. Check positive solid volume and attachment as well as stator overlap. `common/stops.py:48`, `common/module.py:25`. |
| Two blocked reference angles are mistaken for zero travel | On gen-v2 `franka_panda`, set `links[3].stop_block` fields `centre_deg=138.00225` and `half_deg=162.5`. **FAIL**, `stop travel undefined`, reported travel 0°. The checker’s own `stop_contacts` from −150° returns **[−160°, −140°]**, uniquely inside **[−176.001°, −3.999°]**. This should **PASS**. Derive the free arc before selecting its unwrapped turn. `common/stops.py:134`, `check.py:308`. |
| Missing bounds masquerade as continuous rotation | On gen-v0 `yam`, use `forget_urdf_hash` and an edited URDF deleting only `joint6`’s `lower` attribute. **PASS 6/6**, despite the unstopped revolute joint’s explicit upper bound of 2.0944 rad. It should **FAIL** that bound. Also, changing gen-v0 Gen3 `joint_2` to `prismatic` produces **PASS** with metre limits reported as ±128.34°. Dispatch on joint type, preserve individual bounds, and return `NOT_CHECKED` for unsupported motion. `common/urdf.py:44`, `common/stops.py:120`, `check.py:124`. |
| Optional data can erase the mechanical verdict | Give passing gen-v2 `yam` a mesh directory containing `base.stl` with `vertex BAD 0 0`. `check()` raises `ValueError` and the runner returns `ERROR`. Expected **PASS**, with 3b unavailable. Handle mesh-input errors inside 3b. Separately, setting the dump’s `urdf_sha256` to 64 zeroes yields `FAIL/no plan` with zero joints judged. A mismatched reference warrants `NOT_CHECKED` under the package contract. `check.py:89,102`, `common/results.py:4`. |

[Mechanical reproduction script](/tmp/codex_exo/scratch_rule3/probe_mechanical.py) · [Reporting reproductions](/tmp/codex_exo/scratch_rule3/reporting_repros.py) · [Additional fixture probes](/tmp/codex_exo/scratch_rule3/review_edges.py)

## SHOULD FIX

- **Give 3b an explicit sampling population.** On gen-v0 `sawyer`, set `links[0].stop_block.half_deg=173`. The two sectors occupy 361° combined. Four draws nevertheless produce four device-free poses and a share of **3/4**. Expected zero feasible poses and an undefined share. Setting `r_out=20.5, half_deg=160` instead restricts a disengaged stop to ±12.5°. Setting only the URDF `right_j0` limits to [170°,175°] produces a reversed sampling interval [170°,165°]. Distinguish free, bounded, blocked, and unresolved travel. Reject empty intersections. Label any share conditioned on staying inside robot limits, especially when 3a fails. `check.py:246`, `common/stops.py:152`.
- **Preserve robot collision geometry and adjacency.** On Sawyer, move the three identity-fixed `<collision>` elements from `right_l{1,2,4}_2` to their respective parents. Identical geometry changes the seeded 80-draw result from **76/79 to 75/79**. On gen-v2 YAM, supply only the vendored `base.stl` and `link4.stl`. The known base/link4 collision disappears and 3b reports **19/19**. Omitting intermediate links makes these two appear adjacent. Fold fixed geometry into its rigid body, preserve original adjacency, and identify partial models. `common/robot_collision.py:40,184,245`, `arms/sawyer/sawyer.urdf:395`.
- **Keep the mechanical rule readable at its entry point.** `joint_fault` at `check.py:113` already reads in rule order. Keep it. Move `robot_also_reaches` and its sampling policy to `software.py`, and `joint_information` onward to `joint_report.py`. Put the measured travel state in `common/stops.py`, reuse it for verdict and sampling, and compute overtravel once per joint. Rename `no_travel` to `unresolved_contacts` wherever travel has not been established. `check.py:91,193,246,277,292`.
- **Make the implementation choices explicit.** The first failing check wins per joint. Carrier lookup takes the first matching planned link, then the end link, with a label fallback for legacy geometry. Rotor placement allows 0.001 mm and an axis-dot shortfall of `1e-9`. The fixed stator sector is 15°. Both overlaps must reach 1 mm. On gen-v2 YAM, `links[3].stop_block.r_out=22.04` gives 0.99 mm of actual overlap, contacts on both limits, and **FAIL**. Obtain owner agreement for that strength allowance. Window admission allows 0.01°, then tries midpoint and zero. Contact search uses 0.25° steps and 60 bisections. Each endpoint independently allows `1e-6°` overtravel. `common/model.py:101,168`, `common/stops.py:23,31,76,135`, `check.py:175`.
- **Document what the share measures.** It uses 1,000 independent uniform joint-vector draws, seed 5353, one turn for free continuous joints, URDF clipping below 360°, and the stop interval at or above 360°. It filters device collisions, ignores the table, and rounds up to five witnesses to 0.01°. Collision proxies use 0.1 mm erosion. Robot meshes can fall back to visual geometry and exclude home-overlapping piece pairs. The 330°/360° classes and 0.001 mm pad-edge tolerance are informational. `check.py:37,216,246,336`, `common/joint_ranges.py:31`, `common/robot_collision.py:166,230`.

## COULD

Use `mesh_dir(key)` as the runner default and parity fallback. YAM’s normal invocation ignores the vendored meshes, while parity depends on the historical `/tmp` directory. `checker/run.py:131`, `checker/parity.py:80,169`.

## Mutation tests and parity

**4/9 mutations caught (44%).** The tests caught unconditional joint success, removal of engagement, removal of overtravel, and changing the endpoint comparison from `and` to `or`. Five survived all 33 tests: tolerance `1e-6 → 1e-3`, default draws `1000 → 1`, witness cap `5 → 0`, disabling device-collision filtering, and hardcoding every nonempty share to `0.5`. Pin the seeded counts, ratio, witnesses, default draws, and tolerance boundaries. [Mutation log](/tmp/codex_exo/scratch_rule3/mreview/mutations.log)

Checklist IDs exist, but R3-22 omits the listed UR5e end-stop control, R3-23 checks a 40-draw inequality instead of 214/2,000, and R3-24 checks one of 23 witnesses. R3-21 tests the 1 mm boundary only radially. The separate stub test still fails. `tests/test_check.py:292,301,332,344`, `checker/tests/test_package.py:170`.

Parity matched verdicts and compared numbers on **all 28 comparable gen-v0 arms**. All 12 differences were justified last-joint relabels. The old scorer obtained that label from range-class-dependent prose. PiPER’s stored card was a scorer failure. `tools/score_arm.py:2377,3915`.

## Owner questions

1. **Print margin:** Yes, in the planner. Derive it from measured manufacturing error and retain a separate numerical comparison tolerance.
2. **Turn choice:** Accept a fitting arc when assembly and recorder calibration establish that turn. Report ambiguity when several assignments remain possible.
3. **YAM gripper:** Include the installed gripper and version the model so historical shares remain reproducible.
4. **Pad chord:** Overhang alone should stay informational. The builder sketches the chord on the pad, then joins the full stop sector. Fail a detached stop or actual loss of contact. `fusion_scripts/BuildArm/BuildArmGen.py:973,986`.

## What I could not check

The export contains three gen-v2 dumps but no gen-v2 scorer-3 card pairs, so the reported 31-pair parity result cannot be reproduced from this commit alone. Gen-v3 windows were planted fixtures. Physical print margins, assembly turn calibration, and Fusion output remain unverified.