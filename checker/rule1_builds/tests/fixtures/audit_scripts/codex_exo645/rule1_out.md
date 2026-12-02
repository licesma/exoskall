**Needs rework.** Rule 1 passes a link whose landing plate is entirely cut away and fails a valid link when the same straight is split into shorter records.

## MUST FIX

Each edit below starts from a fresh `stored_dump('yam')`, gen-v0 unless specified, and runs `check(arm_of(d))`. The script contains the exact edits, including both representations of each changed outline. [Runnable reproductions](/tmp/codex_exo/scratch_rule1/rule1_review_probes.py)

| Finding | Reproduction and required verdict |
|---|---|
| **Connectivity uses material that will be removed and ignores detached pieces.** `link_body.py:94–115` | On `link_23`, replace the plate outline with the square `(±1, ±1)`. The checker’s own model has **zero plate primitives** after the actuator cut. Actual PASS, required FAIL. Independently, adding 1,000 mm to both endpoint z coordinates of `link_12`’s sole straight passes because pad and plate touch directly. Moving `link_34.stop_block.z` to `[500,505]` also passes. Require one connected component containing all printed pieces and both interfaces after cuts. |
| **Connectivity depends on segmentation.** `common/collision.py:260–276` | Split `link_56`’s 35.501 mm straight into 100 equal collinear records, preserving normals and endpoints. Actual FAIL, `R1 link not one connected body`. Required PASS. Eroding each 0.355 mm box independently erases the ribbon. Coalesce equivalent straights and measure overlap at physical joins. |
| **End-mount containment misjudges contact in both directions.** `link_body.py:195–201`, `check.py:419` | Gen-v2 YAM, pad z `[0,8]`. Set mount z to `[-30,-20]`, or replace its footprint with the square `(±1, ±1)` directly above the 6.9 mm bore. Both PASS and should FAIL. Conversely, scaling the original mount’s xy coordinates by 1.05 leaves broad pad contact but FAILS solely for 1.300 mm overhang. It should PASS. Test contact with actual annular material across the two z intervals. |
| **Sharp corners can disappear.** `link_body.py:69–75`, `common/ribbon.py:32–39` | In `fable_B4.patch.json`, insert a copy of the first straight at index 1 with `p0=p1` at the corner. The same 90° corner changes from FAIL to PASS. Both tangent comparisons skip it. A nondegenerate `link_45` arc also passes with a measured minimum entry kink of **16.988°** because the proxy reconstructs the arc without using `p1`. Validate all three defining points and compare adjacent nonzero tangents. |
| **A complete chain masks a refusal.** `check.py:242–249` | Append `dict(name='link_12', a='A1', b='A2', status='refused', reason='bad')` to YAM’s five planned records. Actual PASS, required `R1 link refused`. Report every refused record independently of missing pairs. |
| **Missing evidence becomes a successful native run.** `common/arm.py:50`, `provenance.py:25–33` | Change YAM’s `arm` to `piper` and delete `urdf_sha256`. PiPER shares the six joint names. The YAM plan passes against PiPER’s URDF. Separately, delete only `seed` from gen-v0 `unitree_z1`. Its sole seed-rescue failure becomes PASS despite the surviving adapter record naming the seed crash. Require the identity and seed evidence these adapters write. Both cases should FAIL. |
| **Budget enforcement tests the wrong event.** `check.py:149`, `tools/plan_dump.py:232–257` | Give YAM one tried combination, selected `k=0`, taking 61 CPU seconds against 60, with `status='partial'`. Actual PASS. The adapter first writes that candidate after the combination returns, so FAIL is required. Conversely, gen-v2 YAM returned its valid plan in 1,677.14 CPU seconds against 1,800. Supplying `timeout_s=4050` produces only `R1 timeout`. That saved plan should PASS. Record when the judged candidate was returned. |
| **Labels and invalid numbers change verdicts.** `link_body.py:177–179`, `common/model.py:111–113`, `common/module.py:90` | Give module 3 module 2’s display label. Unchanged geometry FAILS because the landing check selects another stator. Select by module index and part role. Double every entry of `links[0].frame_a.R` and the determinant-eight frame passes. Set `module.stator_r` to the JSON string `"NaN"` and it passes against 27 mm. Both should FAIL. Validate finite dimensions and proper rotations before placement. |

## SHOULD FIX

**Make `check()` read in execution order.** Its eight names are clear, but `survey_links()` performs the body checks before steps 4–6, `each_link_one_body()` only formats reasons, and `joint_pairs()` runs twice. Have `locate_links()` return placements, build the pair index once, then call `check_link_body()` and `check_end_link()` in order. Rename `one_module_per_arm_joint()` to `module_count_matches()` to describe what it proves. Put reusable post-cut part selection and rotation validation in `common`. Keep `scorer3.py` as the card adapter. The historical rule logic lives in `tools/score_arm.py:1535`. (`check.py:96–112,188–213,259–277,439–448`)

**Document the implementation choices together.** These determine borderline verdicts and are separate from the owner’s decisions.

| Choice | Effect |
|---|---|
| Path and interfaces | 0.001 mm for endpoint gaps, arc radius and pad seating. Corners allow 0.5°. Section error allows 0.1° at both segment ends, treats opposite normals as equivalent and transports recorded roll. Plate seating allows 0.1 mm at three insert positions. Rotation error and determinant error each allow `1e-6`. (`check.py:36–43`, `link_body.py:37,132–145`) |
| Placement and dimensions | First matching frame wins within 0.001 mm. Each pad-axis dot product must reach `1−1e−9`. Plate normal allows 1°. Missing `frame_a` falls back to a label. Documented dimension fields allow 0.001 in their respective units and extra fields are ignored. (`common/model.py:101–124,168`, `common/module.py:66–90`) |
| Material and collision | Joins erode each convex piece by 0.25 mm. Landing collisions erode each side by 0.05 mm and test at home against stator, stop and actuator below the plate. Proxies use 40 mm straights, 3° arcs, 1° roll increments, 10° stop sectors, 15° pad sectors with four outer subdivisions, and 0.05 mm outline simplification. Clipped pad radius gains 0.5 mm. Failed plate-cut area balance can restore a solid plate. GJK counts an undecided result after 80 iterations as contact. (`common/ribbon.py:23,143`, `common/proxies.py:19,73,116`, `common/model.py:196,256`, `common/collision.py:186,266`) |
| Run classification | `complete` and `partial` qualify with modules and a link list. Seed rescue and crashes decide the verdict. Search completeness belongs in information. Missing combination counts currently become “stopped by budget”; report “unknown.” Deleting `links` yields `R1 no plan` while provenance still says “native, finished” and counts it in the headline. Use one plan-presence predicate. (`check.py:122`, `provenance.py:46–67`) |

## COULD

Report the actual combination errors. Two entries in `solve.crashes` with an empty `failures` list produce “crash: status complete” and `crashes=1`. (`provenance.py:32–38`, `check.py:145–148`)

## Mutation and checklist coverage

**63/63 baseline tests passed. Four of 12 independent mutations were caught (33%).** Tests caught disabling arc-radius validation, partial-status acceptance, pair counting and end-link checking. [Mutation results](/tmp/codex_exo/scratch_rule1/mutations.log)

Eight survived in `check.py`: corner tolerance 0.5°→5° (38), section 0.1°→1° (40), overlap 0.5→0.05 mm (41), accepting absent module dimensions (162), determinant-only validation (347), dropping `abs` on pad height (370), selecting the last dumped module (400), and ignoring mount overhang (419).

All 45 checklist IDs have tests. R1-07 asserts the next rotor-pad failure but leaves its stated plate effect untested. R1-37 covers refusal only with an empty pair. R1-44 asserts the corner but leaves the documented section jump and landing collision untested. (`tests/test_check.py:182,356,547`)

## Parity

`checker/parity.py --rules 1 --details --strict` matched all **28 comparable gen-v0 cards**. PiPER’s stored scorer failed. Direct comparison with scorer-3 also matched verdicts, numbers and codes on all three archived gen-v2 dumps. I reproduced all four deliberate differences. Each is a fix: rejecting a reflected rotation, rejecting an absent link list, reporting an out-of-corpus pair instead of raising `KeyError`, and checking the end pad against the last corpus rotor and its face.

## Owner questions

- **Missing `frame_a`:** Require measured placement for PASS. A display label cannot establish rotor contact. (`common/model.py:168–171`)
- **Crash evidence:** Use `status` and `solve.crashes` for crashes, the seed record for rescue, and failure-list messages for explanation. Reject missing required provenance. (`tools/plan_dump.py:243,276–297,621,653`)

## What I could not check

The export lacks the gen-v2 scorecards, a real gen-v3 dump and the nine historical gen-v1 inputs used in the builder’s 124-input comparison. The findings concern plan geometry. Fusion behavior and printed parts were unverified.