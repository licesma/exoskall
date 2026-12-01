**Send 50532db back. At a 120 s CPU budget, v2 reproduced 0/3 headline arms and 0/1 development arm.** All four returned chains had a gap. Even a complete plan loses its end link in the current build path. YAM came closest. Its 900 s plan routed all six parts and reached **563/563 robot-feasible bare-flange targets** in the independent sample. It still fails the mount, recorder and assembly requirements.

## 1. Earlier findings

| EXO-575 reproduction | V2 result |
|---|---|
| Missed Y6 screw at (42,28,−93,−18,−91) | **Partial.** With the original six signs, the end is refused and the ordinary gate reports clear. Add the four omitted Y6 heads and it detects the Y2 stator hit. The author's regression changes Y4/Y5 signs and injects the heads. |
| False stator hit at (203,24,−73,51) and four-joint fold at (155,10,−35,−45) | **False hit fixed. Fold persists.** Y12 ribbon hits Y56 plate. All 15 proper subsets clear. Singles, pairs and triples miss it. |
| Alternative YAM slides | **Confirmed for the interlinks.** Y4 at −95 mm restores all 43.98° lost on Y2. Adding Y5 +35 and Y6 +70 clears all six single-joint sweeps. The end is refused and (60,15,−75,30) still hits. |
| Square plate across screw head, thin web | **Fixed on witnesses.** The square pair is refused by volume. At 0.05° tilt I measured 3.033 mm of web across the two plate faces. |
| Selection, rotation, legacy entry and 9 mm pad | **Fixed on replay.** (87,180,0,60) takes 158.01 mm. The switch gives 28.50 mm before and after rotation. The legacy spec and mismatched pad are refused. |
| Twist, checker and route families | **Partial.** The 265 mm, 10–30° twists finish flush at 1% outer-fibre strain and export the roll. Adding 2° pitch to 10° roll takes 439.14 mm. The 60 mm probes and the 110°/160° cases still refuse. The checker caught 3/7 mutations. A reflected plate, 5 mm pad, 0.2 mm width and 80° orientation jump passed. |

All rows were replayed on the export. [Pair and twist probes](previous/pair_review.py) · [Gate witnesses](results/coverage_gate.log) · [Slide sweeps](results/old-slides.log) · [Mutation results](results/mut.log)

## 2. Findings ranked by severity

1. **The builder drops the final part, stop and gripper interface.** Read the current build path. It keeps signs and slides from `plan_arm`, then builds an end only from `spec.get('end_link')`. Generated specs omit that field. Even in the plan, the tool bolt pattern is text on a blank extrusion. UR5e specifies four M6 holes on a 50 mm circle. A 26 mm blank radius cuts through a 3 mm radius thread centered at 25 mm. Across the four selected plans, independent URDF FK puts the *declared* flange within 1.2 × 10⁻¹³ mm and 1.3 × 10⁻⁶°. The blank supplies no angular key for that frame. [Builder](export/fusion_scripts/BuildArm/BuildArmGen.py:1496) · [End dispatch](export/fusion_scripts/BuildArm/BuildArmGen.py:1796) · [Blank geometry](export/fusion_scripts/BuildArm/sweepgen.py:3304)

2. **A legal sign points the tool into its own mount.** Ran a complete Panda with A7 sign −1 and slide −123 mm. All seven parts are accepted. The outward face is 180° wrong and the tool enters 8 mm of its own block. All 470 seed combinations had right-handed frames. On the four selected wrists, the measured stator sector and moving stop overlap **4.950 mm radially and 3.200 mm axially**. YAM engages at ±120.00028° and SO-101 at −157.21102°/+162.78934°, both within 0.000003° of the URDF limits. UR5e engages at ±165° versus ±360°, and Panda at ±165° versus ±166.003°. The sector geometry prevents wrist overtravel when the two parts are installed. Continuous Gen3, Jaco2 and UR3e wrists have no lower-stop zero reference. [Reversed Panda](reverse_full.py) · [Face direction](reversed_panda.py) · [Mesh and stop measurement](end_review.py)

3. **The gripper hits on all four arms.** Ran a centered **60 × 80 × 100 mm box**, extending 100 mm along flange +Z on Panda/YAM, +X on UR5e and −Z on SO-101. For the 120 s placements, detected hits on the wrist-only sweep and on 512 whole-arm samples were YAM **0/50, 17/512**, UR5e **0/67, 28/512**, Panda **10/67, 6/512**, and SO-101 **0/66, 39/512**. These are lower bounds with the parts at their intended transforms. Even on the complete published YAM, q = (157.594,106.042,27.665,−88.714,−8.260,118.764)° puts a stator vertex 1.56 mm inside the tool at an otherwise clear, robot-feasible configuration. Read the author's ten-arm sweep. It excluded every home-contact pair by name. Its bare Panda had three missing interlinks and 12 home-contact pairs. [YAM witness](results/yam-claim-end-final.log) · [Panda sweep](results/franka_panda-end.log) · [Author's exclusions](/tmp/exo578/flange_check.py:26)

4. **More time can return a worse plan, and the deadline discards completed work.** See SO-101 below. On a real six-piece YAM, moving Y1 −60 mm raised screening coverage from 184/200 to 188/200. I triggered expiry immediately after the better score was computed. Repair returned 184/200. A one-joint fixture with its flange 30 mm off-axis exhausted both sign choices, returned the end refusal and reported 100% coverage. Final coverage and the range gate run outside the deadline. A refused interlink still contributes a pad, stop and screw heads to the gate. The disconnected 120 s YAM reports the same 556/600 as the complete published placement. [Refused-link proxies](export/fusion_scripts/BuildArm/rangegate.py:443) [Controlled cutoff](real_cutoff.py) · [Impossible flange](no_complete.py) · [Final evaluation](export/fusion_scripts/BuildArm/sweepgen.py:3509)

5. **The coverage number measures joint configurations and can rank the weaker arm first.** Ran the same 600 targets at **1 mm and 0.5°**. A constructed complete UR5e scored **10/600** natively. Independent FK certified **311/600**, including 199 winding changes and 102 other IK solutions. The denominator here is the unfiltered URDF box. In two complete UR5e variants, A1 slides −68 and −118 mm tied at 3/200, so shorter travel won. Independent FK/IK witnessed 111 versus 124 successes. Winding changes alone gave the longer slide 10 extra successes and zero losses. Ranking did pick the better of two complete YAMs, 543/563 versus 536/563. The published YAM placement reproduced 556/600 configurations, yet reached 543/563 robot-feasible targets after IK. The actual 900 s plan reached all 563 and also cleared **23 device configurations where the robot hit itself**. At (−77.155,136.863,4.917,13.400,−14.639,−6.728)° the robot's base intersects link4. I found no per-frame recorder filter in the export. [Independent geometry and FK](coverage_ind.py) · [Ranking experiment](rank_ur.py) · [Robot witness](results/robot_witness.log)

6. **The print and collision geometry still contain measurable errors.** Ran the end outline. All four upper screw annuli measure **1.90 mm** against the required **2.00 mm**. On the complete YAM, Y56 plate point (19.9754,−16.6429,−28.5) mm lies 0.999 mm inside material and 0.237 mm outside every gate wedge. A 60° lateral departure rising 60 mm on 15 mm bends produces a **60° section-normal jump** on the vertical straight. [Annulus rule](export/fusion_scripts/BuildArm/armgen.py:182) · [End measurement](end_adversarial.py) · [Plate gap](plate_gap.py) · [Section witness](sections.py)

The finite keep-out also admits plate material into a plausible cable path. Ran parallel modules at (45,0,−15) mm. At 66.80° the plate occupies (0,22.85,−46) mm, inside an assumed 8 × 6 mm cable envelope extending 10 mm below the motor on +Y. The former infinite keep-out refuses the pair. Actual plug and cable dimensions are unavailable. On YAM, adjacent Y12/Y23 ribbons intersect at Y2 = 204–210°. I did not establish that the cutoff caused that collision. [Cable reproduction](under_pair.py) · [Previous-link sweep](locked_range.py)

## 3. Verdict on the seven claims

| Claim | Verdict |
|---|---|
| 1. End link on every arm | **Fails physically.** The 16 mm stand-off is a minimum. The published complete YAM measures 27.747 mm. |
| 2. Vertical seed and derived specs | **Holds.** 470/470 combinations seeded. The corpus has 29 in-scope arms **including** YAM. [Census](census.py) |
| 3. Time and anytime search | **Speedup holds on my smaller gate.** At 10°/45°/70° resolution the old contact loop took 16.13 CPU s and the new one 2.21 s, with identical full output. The hard budget and best-complete guarantee fail. Default repair runs at most once. The 919 s transcript predates the 25% repair reservation in f00c038. [Timing reproduction](gate_time.py) |
| 4. Collision-aware ranking | **Partial.** Heads, the stator sector and home interference enter configuration coverage. The range summary suppresses home pairs and reports the UR5e wrist free over 720° despite its 330° stop. Other joints are held inside their URDF limits. [Range sweep](export/fusion_scripts/BuildArm/rangegate.py:620) |
| 5. Print rules | **Partial.** Both solvers use head-volume tests, the checker samples the head interior, and the general solver enforces 135°. The end misses the annulus rule. |
| 6. Swept section normal | **Partial.** Ordinary pitched straights are corrected. The vertical-riser reproduction breaks the general claim. |
| 7. Plain data | **Holds for serialization.** A nonexistent flange name still returns a planned mount at the root and round-trips through JSON. [API reproduction](valid_tip.py) |

Fresh default-gate calls, one CPU-heavy process at a time. Each cell gives first run / repeat. The end was planned in every row. “Complete” here means every virtual route exists.

| Arm | Budget (s) | CPU used (s) | Missing interlinks | Native clear /600 | Same geometry? |
|---|---:|---:|---|---:|---|
| YAM | 120 | 134.8 / 143.8 | Y56 | 556 / 556 | Yes |
| YAM | 300 | 295.7 / 318.7 | complete / Y56 | 586 / 576 | No |
| YAM | 900 | 738.1 / 827.1 | complete | 586 / 586 | Yes |
| SO-101 | 120 | 133.3 / 136.1 | A12, A45 / A45 | 446 / 515 | No |
| SO-101 | 300 | 275.3 / 315.6 | A45 | 550 / 536 | No |
| SO-101 | 900 | 768.6 / 807.0 | A45 | 525 / 525 | Yes |

SO-101 at 900 s lost to its 300 s result on the first runs, 172/200 versus 182/200 on the actual ranking sample with the same four pieces. The longer search selected a different candidate before the single repair. YAM at 300 s screened all 32 quick candidates on both runs, but completed four full candidates on the first and zero on the repeat. UR5e and Panda took 211.9 and 153.7 CPU s at a 120 s budget. [Planner reproduction](bench_runner.py) · [Run records](results)


I found no new arm-name branch in the search. The fixed r26 blank and axial extrusion restrict every arm. There is a new YAM dependency in the application. Hide only the corpus file and importing G1/Luna succeeds on 47ec39b but fails on 50532db. [Import reproduction](legacy_dependency.py) Frozen planner sources and tracked legacy reports are unchanged. My fresh Luna report matched all 27,584 bytes.

## 4. The owner's criteria on the first 120 s run

R1 includes the end piece. R3 counts missing carriers even in the virtual plan. The build path also drops the terminal carrier. A disconnected chain has zero usable flange coverage. Each row has independent failures, so a single overall fix would be misleading. The last column gives a demonstrated way to pass the **routing** requirement.

| Arm | R1 routed | R2 axes matched / physical mounts | R3 missing stops | R4 assembled | R5 upper ring | Routing change |
|---|---|---|---|---|---|---|
| UR5e | F 4/6 | F 6/6, 0 mounts | F 2 | F 0% | F 1.90 mm | Reuse prior slides with A5 −40 and A6 −16 mm. |
| Panda | F 4/7 | F 7/7, 0 mounts | F 3 | F 0% | F 1.90 mm | Seed the prior placement with the outward wrist. |
| SO-101 | F 3/5 | F 5/5, 0 mounts | F 2 | F 0% | F 1.90 mm | Move A2 +30 mm in the constructed placement. |
| YAM, development | F 5/6 | F 6/6, 0 mounts | F 1 | F 0% | F 1.90 mm | Keep the complete sign combination 14 wrist placement. |

On the constructed complete Panda, I independently matched **322/575** robot-feasible targets. Complete SO-101 matched **71/600** unfiltered targets. Remaining IK searches are unresolved. [UR5e and Panda placements](results/target_complete.log) · [SO-101 placement](results/so_complete.log)

## 5. Top five next steps

1. Build the accepted terminal part with rotor attachment, flange holes and a keyed zero. Reject a backwards or unsupported tool face.
2. Seed complete placements, retain improvements immediately and budget final evaluation. Require a connected chain before publishing coverage.
3. Rank by matched, robot-feasible flange poses. Validate every recorded frame against robot collision geometry and unwrapped limits.
4. Include the tool, measured cable envelope, plate openings and adjacent-link contacts throughout the working ranges.
5. Transport the section frame through joins and apply the same print and assembly checks to every emitted part.

## 6. What I could not verify

Pure Python from the commit export, with one CPU-heavy process at a time. I did not run Fusion, slice parts, test hardware, prove continuous paths to all matched poses or rescore all 20 arms. YAM's robot filter used six available meshes and lacks the gripper mesh. Panda used the pinned collision meshes. Exact UR5e and SO-101 meshes were unavailable. I stopped the optional G1 full report replay at about 480 CPU seconds.
