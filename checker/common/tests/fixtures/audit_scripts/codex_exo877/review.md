Not ready: the checker marked an unmountable arm REPRODUCED and passed coverage on a joint with stop interference at every angle in the dump (**RAN**, Rule 4 at CHEAP).

`P name.py` means `PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -I _review/name.py` from the scratch root. Rule 4 ran separately. Source paths default to `checker/`.

## MUST FIX, ranked

1. **Built stop contact is more than 22° late. RAN** `P st_cad.py` on the unedited round-4 iiwa. R3 PASS, zero reasons, on A2/A4/A6 with ±120° limits. Each built stator spanned 15°, its link stop 60°. Boolean overlap was 0 mm³ at +130° and +142°, then 3.251863 mm³ at +143°. Expected mechanical FAIL. **NOT RUN** on Fusion. The headless builder reuses one module at `solids/exosolid/build.py:417` and `solids/exosolid/parts.py:274`. The checker uses the declared arc at `common/stops.py:222`. Build each module from its own record and check its actual stop faces. New.

2. **The gripper cannot be fastened. RAN** `P mat_flange.py`, `P mat_flange.py 4`, `P flange_card.py`. Four M6 insert bores reduced to **0.02 mm diameter** yielded five PASS, zero reasons, 24/24 covered, REPRODUCED. Expected R2 FAIL. **RAN** `P kuka_holes.py` measured seven 5 mm bores and one 6 mm dowel bore on the vendored 50 mm circle. `P st_pattern.py` passed the unmodified four-hole face. `P st_good.py` restored the seven stations and ±120° stop travel. R1/3a/5 passed. Only R2 failed, `R2c flange holes not at the pattern`, with 0.000 mm position error. `P st_good_brep.py` built one end link and verified 168/168 material and clearance probes. All three corrected stop pairs had zero intersection at ±119° and 6.503725 mm³ at ±121°. `P st_good.py r4` passed 24/24. Expected all five PASS. **NOT RUN** `rule2_matches_robot/iso9409.py:24` defaults to four, `gripper_mount.py:338` accepts any nonnegative radius. Enforce maker station count and fastener fit (`arms/corpus.json:997`). New.

3. **Rule 4 turns through solid stops. RAN** `P st_jam.py` passed 24/24 on dump sectors totaling 380° with at least 23.82534 mm³ interference at every angle. `P st_jam_both.py` widened the rotor to 350°. Minimum interference was 59.563340 mm³ in the dump and 5.956334 mm³ on the headless solids, confirmed by Boolean intersection. `P st_jam_both.py r4` passed 24/24, zero reasons. Expected jammed, zero coverage. `P st_stops.py` also got R2/R3 PASS for an unsupported fixed stop inside the bearing seat. **NOT RUN** Subminimum engagement frees the joint and exempts the pair. The foot calculation includes the bore (`rule4_coverage/device.py:30`, `common/model.py:279`, `common/module.py:195`). Measure interference separately from load-bearing engagement. Intersect the foot with printed material. New.

   **RAN** `P swept_leaf.py` planted two PiPER spheres. At 1.234567° R4 detected their 0.1003 mm penetration, above its 0.1 mm threshold. Its path test cleared 0° to 10° and R4 passed 24/24. Expected FAIL, at most 1/24. **NOT RUN** `rule4_coverage/contacts.py:183` samples only the far endpoint of the last interval. Refine unresolved intervals or withhold certification. C4-1 partly fixed.

4. **The robot collision model can erase every robot collision. RAN** `P lib_tetra.py` and `P lib_tetra.py r4`. Eight closed tetrahedra loaded as COMPLETE with 32/32 eroded pieces missing. Two nonadjacent inscribed balls have combined radii 2,309.4 mm against ≤360 mm centre separation. Actual 3b 1.0 and R4 PASS 24/24. Expected 0.0 and NOT CHECKED, zero robot targets. **RAN** In `P lib_scale.py`, an invalid two-component mesh scale changed YAM's mechanical PASS to ERROR. **NOT RUN** Use solid collision with containment, validate scales and surviving pieces, and isolate optional 3b from 3a (`common/robot_collision.py:413,427`, `common/collision.py:102`, `rule3_no_extra_reach/check.py:169`). New geometry case. C3-6 partly fixed.

5. **Home search can decide coverage incorrectly. RAN** In `P home.py`, the modified one-joint iiwa covers every feasible robot target from a shared home. The path from 155.9° to 157.1° checked clear and 156.5° cleared both models. CHEAP returned FAIL, zero, before drawing a target, and the STORED home search returned no shape. **RAN** In `P home_robot.py`, Panda passed 24/24 from a home moved 38.86° that the supplied robot model itself rejected. **NOT RUN** `rule4_coverage/reach.py:95` tests device contacts only and line 100 searches finitely many directions. Search the active dimensions for a jointly feasible start. Return NOT CHECKED on search exhaustion. Require an assembled starting pose when zero collides. New.

6. **One body is misjudged both ways. RAN** `P mat_body.py`. YAM's end mount above an empty screw counterbore passed R1. OpenCascade built two solids, 21,584.8635 and 69.4819 mm³. Conversely, dividing one 1.44 mm² footprint into two rectangles changed PASS to `R1 link not one connected body`. Both builds produced one 21,613.2993 mm³ solid. **NOT RUN** `common/model.py:403` omits the screw cuts and `common/material.py:169` thresholds each convex pair. Judge connectivity after all cuts and sum adjoining contact patches. C1-1/C1-2/C1-3 partly fixed.

7. **An assembly witness lies outside its stops. RAN** `P mat_heads.py`. Rule 5 passed a covered Unitree screw head by turning J3 to −9.5°. Its held interval was [−0.50005°, −0.49995°]. The obstacle hit a head shrunk by 0.01 mm despite a maximum possible movement of 0.001977 mm. Expected `R5 plate or wall on a screw head`. **NOT RUN** `common/joint_ranges.py:75` replaces a narrow intersection with the full URDF range and `rule5_printable/parts.py:188` samples it. Use the physical interval and require a feasible clearance pose. New.

8. **Declarations change verdicts without physical evidence. RAN** In `P st_stops.py`, a link without a stop passed R2 with the index kind “no notch on the pad rim is cut”. Adding 360° to one stator centre failed R1/R2/R3 with identical geometry (`P states.py wrapped`). An empty Unitree rescue record changed R1 FAIL to PASS despite the recorded crash (`P mat_seed.py`). R1 passed three dumps refused by builder preflight, including incompatible units and an unknown endpoint (`P mat_preflight.py`). **NOT RUN** Verify a cut notch at `rule2_matches_robot/encoder_zero.py:124`, compare angles modulo a turn at `common/module.py:151`, require populated evidence at `rule1_builds/run_records.py:45,54`, and validate units and references at `common/dump.py:153` against `solids/exosolid/dump.py:163,240`. Notch and seed recur. Wrap and preflight are new.

9. **The public aggregator can reverse a failure. RAN** In `P runner.py`, an iterator containing one FAIL yielded REPRODUCED. The identical tuple yielded FAILED. A missing rule result escaped as AttributeError. Swapped result IDs produced REPRODUCED. All-pass gave REPRODUCED, passing subset NOT CHECKED, failing subset FAILED, exception ERROR, stub NOT CHECKED. **NOT RUN** Materialize the iterable once at `common/results.py:96` and validate one result per requested ID inside the exception boundary at `run.py:53`. New. The normal runner uses a list.

## SHOULD FIX and COULD

- **RAN** In `P lib_loader.py`, identical eight Panda meshes changed from PARTIAL to COMPLETE after adding a file map, still missing the hand. Unknown map keys were accepted. JSON `null` silently enabled the disabled pair, increasing eligible pairs from 20 to 21. **NOT RUN** Validate keys, literal null and expected fixed-link geometry at `common/robot_collision.py:85,386`.
- **RAN** In `P parity_gate.py`, strict parity exited 0 for an unimplemented rule and for a mismatched dump. Require a nonempty comparison for every requested cell at `parity.py:180,209`. **RAN** `/usr/bin/python3 -I checker/parity.py --rules 1,2,3,5 --details` compared all 156 cells on 39 dumps. Of those, 110 matched, 35 differed in numbers, one in codes and ten in verdict.
- **NOT RUN** Failed sampled paths and colliding IK candidates count towards FAIL while alternatives remain (`rule4_coverage/covered.py:57`, `estimate.py:56`). Report unresolved targets at the 95% boundary. Keep 3b, budgets, tool-box coverage and bed fit informational. **COULD, NOT RUN** Give R1 ownership of the post-cut body measurement and pass its measured geometry to R2. The retired 330° class label can go from `common/joint_ranges.py:26`.

## Earlier findings

| IDs from section 2 | Status and replay |
|---|---|
| C1-1, C1-2, C1-3, C1-6 | **RAN partly fixed.** Original edits corrected. Counterbore, segmented mount and empty seed still defeat them. |
| C1-4, C1-5, C1-7, C1-8 | **RAN fixed on original cases.** `P mat_prior1.py` recorded 20 verdicts, including a 100-segment straight PASS, 16.9883° kink FAIL. |
| C2-1 to C2-3, C2-5, C2-7, C2-8 | **RAN fixed.** `P st_earlier.py` showed 30° flange rejected, same −175°/−125° contacts with or without window. |
| C2-4, C3-3, S-1 | **RAN partly fixed.** Detached moving stops failed the original tests. The unsupported fixed stop still passed. |
| C2-6 | **RAN partly fixed.** Invented dictionary rejected, text-only notch accepted. |
| C3-1, C3-2, C3-4, C3-5, C3-7 | **RAN fixed on originals.** `P st_earlier.py` showed mirrored stop FAIL, narrow travel −160° to −140°, grouped Sawyer samples identical, 63/79. |
| C3-6 | **RAN partly fixed.** Bad STL and hash handled. Malformed mesh scale still overrides 3a. |
| C4-1 | **RAN partly fixed.** Original 0.2 mm spheres caught. Smaller above-tolerance contact missed. |
| C4-2 to C4-6 | **RAN fixed on originals.** `P suite.py r4` gave PiPER tunnel 1/24 FAIL, flipped Panda 24/24 PASS, mirror FAIL, empty targets NOT CHECKED. `P mutations.py r4` caught threshold and tool mutants. |
| C5-1 to C5-8 | **RAN fixed on originals.** `P mat_prior5.py` recorded 16 verdicts and 1.000 mm wall control, 1.999741 mm web FAIL, duplicate names preserved eight head hits. |
| S-2 to S-4, S-6 | **RAN fixed on originals.** Above replays and `P lib_loader.py` found missing hash unverified, two-link YAM retained its one eligible collision pair. |
| S-5 | **RAN partly fixed.** Split straight and arc endpoints corrected. Screw cuts still missing from connectivity. |

## Verdict consistency

**RAN** `P states.py CASE` and `P states.py CASE 4`. P, F and N denote PASS, FAIL and NOT CHECKED. R2 and R5 called a hash mismatch “no plan” despite present geometry.

| Case | R1 | R2 | R3a | R4 | R5 |
|---|---:|---:|---:|---:|---:|
| No plan | F | N | N | N | N |
| Missing hash, otherwise passing iiwa | N | N | N | N | N |
| Wrong hash, same iiwa | N | N | N | N | N |
| Missing hash, gen-v0 YAM | N | F | N | N | F |
| Stale gen-v0 ARX hash, rescue recorded | F | N | N | N | N |
| Koch placeholder and absent last stop | F | F | F | N | F |
| Malformed iiwa stator radius | F | F | F | N | P |

**RAN** `P partial.py partial 4` and `P partial.py missing 4` both returned PASS, 24/24, on SO-101. Two adjacent bodies yielded zero eligible pairs. With 90 covered and 10 colliding, the partial model produced FAIL, the missing model NOT CHECKED. Use completeness at `rule4_coverage/check.py:277`. 3a passed both. 3b reported 1.0 for partial, no value for missing.

**NOT RUN** Module dimensions are shared at `common/module.py:31`, stop engagement at `common/stops.py:68`, placement at `common/model.py:78`. R1 requires 1.0 mm interpenetration for a volumetric join. R2 measures the same mount at 0.5 mm, so R1 can veto R2 (`rule1_builds/check.py:49`, `rule2_matches_robot/gripper_mount.py:41`). The 0.01 mm flush tolerance is duplicated in `common/material.py:38` and `rule5_printable/check.py:48`. Seeds 536 and 5353 recur in `axes.py:29`, `software.py:36` and `rule4_coverage/check.py:55` despite `common/sampling.py:16`.

## Standard tools

**RAN** `P inventory.py` counted candidate source lines. **NOT RUN** net deletion estimates and migration risks below assume the supplied native-library environment replaces the 3.9 standard-library runtime.

| Own code | Replacement, approximate lines removable | Main risk or measurement |
|---|---|---|
| `common/urdf.py:39` | yourdfpy or urdfdom, 50 | Preserve default bounds, unit conversion and identity. |
| `kinematics.py:19`, `transforms.py:17` | Pinocchio/NumPy, 175 | **RAN** `P lib_compare.py frames` compared 250 link frames on seven arms, maximum 2.6e−13 mm, and 280 mesh placements within 1e−15 per matrix entry. `P kuka_frames.py` measured at most 0.100 mm endpoint shortfall on eight KUKA segments. `P lib_speed.py` timed 200 UR5e flange poses, five repeats, median 18.899 ms Python vs 0.145 ms Pinocchio. |
| `rule4_coverage/search.py:45` | Pinocchio Jacobians, SciPy bounded least squares and spatial index, 55+ | Different seeds, convergence and runtime can change coverage. |
| `common/collision.py:48`, `robot_collision.py:256` | Coal distance/BVH, trimesh loading and solid containment, 235 + 130 | **RAN** 14/14 primitive decisions agreed, with penetration 1.99945 vs 2.00000 mm. In `P lib_compare.py meshes`, 192/192 random mesh poses agreed. In `P lib_gap.py`, three boundary probes missed Coal contacts. **RAN** In `P mesh_volume.py`, manifold3d measured 0.094, 41.082 and 1.037 mm³ overlaps. Bisection on WidowX’s eroded base/child-2 hulls gave 25.298 mm clearance. Coal triangles gave 27.200 mm. |
| `geometry2d.py:15`, `boundary.py:126` | GEOS/Shapely or manifold3d sections, about 330 | Preserve arcs, holes, tessellation error and physical dimensions. |
| `proxies.py:46`, `ribbon.py:196`, `material.py:90` | OpenCascade sweeps and booleans or manifold3d, about 180 | Judge final solids and connected components. Retain design-specific sweep orientation and fit thresholds. |
| `common/sampling.py:30` | NumPy/SciPy, 30 | Random streams change. **RAN** Wilson endpoints at 95/100 agreed within 1.12e−16. |

**NOT RUN** Keep dump and module semantics, material/contact exemptions, flange policy, population and state aggregation. Retain the articulated sweep bound (`rule4_coverage/contacts.py:158`) until a replacement bounds intermediate coordinated rotations. Replay frozen targets before switching kernels.

## Printed stop chord

**RAN** In `P st_stops.py`, an independent angular scan and closed form agreed at 240.00°, 330.00° and 357.60°, including r33 and false planner windows. At r20, two 1.8 mm chords allow **349.683°**. Two 3 mm chords allow 342.795°. **RAN** In `P chord.py`, the 1.8 mm carrier sector has 12.42 mm² of base against a 15.84 mm² nominal contact face. **RAN** In `P st_strong.py`, a requested r33 strong stator built to r27. The rotor flank measured 30.000000° at all eight sampled radii/heights. The strong/plain rotor symmetric difference was 0.0 mm³.

**NOT RUN** I recommend **1.8 mm minimum printed root chord** in R5 for both blocks, measured where each attaches to printed material. Root bending or shear on impact is the first structural concern. A radial face can retain its height as the root narrows. Extrusion resolution depends on the printer. Use a separate face-overlap check. Include printed stators in R5. `rule5_printable/parts.py:137` enumerates links and end links. In the supplied 340°/350° stop-only results, WidowX gained 1.5 percentage points, ViperX 2.2 and UR5e 0.8. Confirm the provisional floor with printer and impact coupons. See `_context/exo-joint.md:268` and `fusion_scripts/BuildArm/armgen.py:1409`.

## Tests, mutations and limits

**RAN** On Python 3.9.6, `P suite.py other` and `P suite.py r4` reported **543 discovered, 540 passed, two failures, one error, 531.074 s** (489 in 367.447 s, 54 in 163.627 s). All three use stale ARX data. R3-20/R3-39 expected the old limits. R4-12 constructed a device without stop rows. Refresh the fixture and use Koch for placeholders. Initial non-R4 run on shell-default 3.15.2 had 13 failures and one error. **RAN** The commands `P mutations.py other`, `P mutations.py r4`, `P mat_mut.py`, `P st_mut.py` caught **43/44** mutants with targeted tests. Shared 12/12, runner, results and registry 4/5, R1 5/5, R2 5/5, R3 6/6, R4 6/6, R5 5/5. The sole survivor was `rules.py:13`, `return RULES[k - 1]` changed to `return RULES[k % 5]`. The registry-order test never calls the lookup. Add assertions for each ordinal. **RAN** `P inventory.py` found zero static planner/scorer imports across 70 production files. `P verify_export.py` confirmed all 2,286 exported blobs match the commit, including 664 checker blobs.

**NOT RUN** fresh v4 generation, STORED coverage verdicts, full-corpus Rule 4, Fusion, printed hardware, impact loading, or physical tests of tapered flanks. CAD used the default headless solids. Physical registration of the substituted KUKA meshes remains unverified.
