**Needs rework.** Rule 5 passes undersized webs and obstructed screw heads, and can fail an unchanged solid solely because of how the dump describes it.

## MUST FIX

I ran these cases through `check(arm)` on the export of `369c29d`. PiPER cases use gen-v0. The script includes the exact edits and asserts the observed verdicts. [Runnable reproductions](/tmp/codex_exo/scratch_rule5/reproduce_rule5.py) · [Results](/tmp/codex_exo/scratch_rule5/reproduced.log)

| Finding | Reproduction and correction |
|---|---|
| **The rotor ring omits an inner edge.** | Stock PiPER **passes**, reporting 7.4 mm on `link_23`. Every rotor counterbore is only `11 − 3.1 − 6.9 = 1.0 mm` from the central through-bore. The generator explicitly documents that wall. Under the builder’s counterbore interpretation this must **fail**, unless the owner exempts this fixed interface. Add the bore to the bounds in `rings.py:105`. See `common/module.py:39` and `armgen.py:211`. |
| **A perpendicular ribbon disappears from the web measurement.** | On PiPER, translate A4 and everything downstream, including `link_34`’s plate, by +5.9 mm along that plate’s Y axis. Leave its ribbon in place. **PASS**, with 13.0656 mm to the outline and no ribbon crossing. The ribbon crosses the free face and leaves **1.99974 mm** to the opening. Expected **FAIL**. `footprint.py:32` requires one cross-section to straddle the plane. Intersect the swept volume with the face, then clip the intersection to the plate. |
| **Different checks see different solids.** | Gen-v0 YAM **fails** on two heads. Set `link_12.plate.outline_xy=[]`, retaining every exact segment. Both hits vanish and it **passes**. Gen-v2 YAM likewise goes from **FAIL at 1.9 mm** to **PASS at 7.4 mm** after deleting only `end_link.mount.outline_xy`, retaining every convex piece. Both original failures should survive. Generate collision and measurement geometry from one boundary. `common/model.py:191`, `rings.py:99`. |
| **The outline agreement test misses large gaps.** | On PiPER `link_23`, remove polygon vertices satisfying `x < -1 and y < -1`, retaining the exact arc. **PASS**. Reported gap **0.00049 mm**. The exact 225° point is **8.04871 mm** from the polygon. `outline.py:50` checks vertices, ends and middles. Bound the deviation along entire edges and arcs. This input must at least be **NOT CHECKED**. |
| **Coincident flange features get independent passing rings.** | Use `yam_v2_channelled([(12,12,2)], (12,12,1.5))` and rebuild `pieces_xy` from the widened outline. **PASS**. The flange hole and dowel occupy the same centre, yet report 6.3 and 6.8 mm. Expected **FAIL**. `rings.py:134` excludes every feature with equal coordinates. Exclude only the current feature by index. |
| **Names change collision and placement verdicts.** | On PiPER, delete `link_34.frame_a`. Label `a=A3` gives **PASS**, `a=A1` gives **FAIL** with eight head hits. Both placements are **NOT CHECKED**. Separately, the reproduced coincident-pad case gives eight hits with distinct names and **PASS** when the end link is renamed `link_12`. Both should **fail**. Remove the label fallback at `common/model.py:168` and key collision exemptions by part identity at `common/model.py:406`. [Exact coincident-pad construction](/tmp/codex_exo/scratch_rule5/reproduce_rule5.py:51) |
| **A head collision can have positive air clearance.** | Apply `clip_halfplane(outline_xy, 0, -1, -271.23142221511555)` to `link_23`’s plate in `codex_buried_head_own_plate`. **FAIL**, solely on the 180° rotor head. The plate ends 2.90 mm from its axis. The physical head radius is 2.75 mm, leaving **0.15 mm clear**. Expected zero hits. `screw_heads.py:74` tests the 3.1 mm counterbore radius. Use the head radius for contact and report any additional clearance separately. |
| **Equivalent geometry can acquire a section or bend failure.** | On PiPER `link_23`’s sole straight, exchange 52 × 8 for 8 × 52 and set both normals to `tangent × old_normal`. Every solid corner is unchanged. **PASS becomes FAIL**, solely on section (`check.py:179`). Compare physical side lengths. On `link_34`, changing only the arc’s `r` from 31 to 14 also turns **PASS into FAIL**. CAD draws the unchanged three points. Derive the radius and sweep from those points, or flag contradictory data (`common/ribbon.py:32`, `BuildArmGen.py:503`). |

## SHOULD FIX

- Put `check()` immediately after the public constants. Keep the six named checks. Move card formatting and driver-path reporting out of them. `screw_heads()` currently mixes contact and access at `check.py:215`. Put shared outline construction and swept-solid intersection in `common/`. Keep `scorer3.py` as the parity adapter.
- Run part-local checks before requiring placement. Move PiPER `link_34.frame_a.t[0]` by 1 mm and set its width to 0.2 mm. **NOT CHECKED** hides a directly measurable section failure because `check.py:243` drops the entire part. No model currently means FAIL, while zero planned links with a model can pass. Fixed stators and rotor bottoms are counted but excluded from inspection (`check.py:96`). Document or verify that exemption.
- Record the choices needing owner agreement. The implementation enforces a 25 × 7.8 mm section, 15 mm centreline radius, 5 mm inside radius and 135° per arc. Raised features are measured from the 1.6 mm hole radius, outer walls from the 3.1 mm counterbore. Insert heads get 0.25 mm extra radius. All parts are installed at one reference pose, with a 0.5° joint-limit inset. Sharp corners correctly stay in rule 1.

## COULD

- Consolidate the numerical assumptions. Threshold slack is `1e-6`, also applied in degrees. Flush tolerance is 0.01 mm, outline tolerance 0.05 mm, opening sampling nominally 0.1 mm and ribbon sampling 0.05 mm. Placement uses 0.001 mm, pad-axis dot products of at least `1−1e-9`, and 1° plate tilt. Head tests erode only the obstacle by 0.05 mm where possible. Proxies use 40 mm straights, 3° bends, 1° roll, 10° stop sectors and 15° annulus pieces. GJK counts an unresolved 80-iteration query as contact.
- Bed fit and driver access correctly remain informational. Bed fit tries pad and plate frame axes, 16 points per cylinder end, 1° footprint and 0.5° bed turns. Mass assumes solid PLA at 1.24 g/cm³ with 1 mm ribbon sampling. The nominal 3.5 mm radius, 30 mm driver probe actually ends **32 mm from the rotor seat** (`screw_heads.py:100`).

## Mutation catch rate

**8 of 15 caught (53%).** All 32 baseline tests passed. All 28 checklist IDs have tests. Seven mutations survived all 32: omit pad outline agreement, omit mating-face web, omit mating-face insert rings, disable the centreline-radius minimum, lower minimum width to 24 mm, raise the turn cap to 149°, and return PASS with web-only failure reasons. Add isolated faults on each face and threshold, and assert the verdict alongside the reason. R5-25’s valid fixture also widens only the outline, leaving the collision pieces at their original width (`tests/test_check.py:105`). [Mutation log](/tmp/codex_exo/scratch_rule5/mutation/summary.log)

## Owner questions

1. **Counterbore wall:** Yes, measure remaining material from the counterbore edge. Decide explicitly whether the documented 1.0 mm central wall is exempt.
2. **Own plate inside the pad slab:** Judge material remaining after the cut. The builder joins the plate before cutting the counterbores (`BuildArmGen.py:1113`, `:1121`). R5-19’s new failure on pre-cut material is a regression.
3. **Conflicting outlines:** **NOT CHECKED** when the intended solid cannot be recovered. Retain FAIL for an independently established defect.
4. **135° cap:** Information only pending an owner decision. Radius and inside-wall thickness already measure the bend. Splitting one arc into two changes this cap’s result.

## Parity and limits

`parity.py --rules 5 --arms yam,so101,franka_panda,piper --details` matched all three comparable gen-v0 verdicts and code lists. PiPER’s stored card is a scorer failure. Direct scorer-3 replay on the three archived gen-v2 dumps also matched verdicts and codes. The exact stop distance is a real improvement. I reproduced the radius-15 pad correction from 2.4 to 0.9 mm. Dropping the driver-path veto follows the owner’s decision.

The export lacks gen-v2 scorecard pairs and a real gen-v3 dump. I did not independently verify the builder’s 31-arm tally, Fusion solids or physical prints.