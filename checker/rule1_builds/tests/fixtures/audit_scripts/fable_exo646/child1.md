## Wrong verdicts of rule 1 at ea240ee, each with a reproduction

Helpers are those of `checker/rule1_builds/tests/test_check.py` (`stored_dump`, `fixture`, `link`, `judge`). Every case was run on an export of ea240ee (scratch /tmp/exo646). "Others silent" means scorer-3's rules 1, 2, 3 and 5 (tools/score_arm.py) give no reason beyond those of the unedited dump.

### Clearly bad, passes

1. **A ribbon that touches nothing.** `link_body.pad_joins_plate` (link_body.py:113) accepts `pad_plate` alone, so when pad and plate share material directly the ribbon decides nothing. Stored gen-v0 YAM `link_12` is such a link.
   Edit: `for sg in link(d, 'link_12')['centre_line']: sg['p0'][0] += 500.0; sg['p1'][0] += 500.0`. Result: PASS, 5 of 5. Should be `R1 link not one connected body`. Others silent. Fix: all three pieces in one component (with a ribbon: at least two of the three joins).
2. **A sharp corner behind a zero-length straight.** `corner_turns_deg` (link_body.py:67) skips a joint when either tangent is None, so the 90 deg corner of fixture `fable_B4` passes once a zero-length straight sits in it.
   Edit: `cl = link(fixture('fable_B4.patch.json'), 'link_45')['centre_line']; c = list(cl[0]['p1']); cl.insert(1, dict(cl[0], p0=c, p1=list(c)))`. Result: PASS. Should be the B4 reason (sharp corner, 90 deg). Others silent. Fix: compare the last defined tangent with the next defined one. Same weakness, lower priority: the corner written as 199 straights of 0.001 mm turning 0.45 deg each passes too (no length is attached to TANGENT_TOL_DEG).
3. **A link hanging by a sliver.** "Share material" is any two convex pieces that still meet after each loses 0.25 mm. Edit: move the whole centre line of `link_56` 51.3 mm along its width direction (`w = cross(t, n0)` of segment 0; add `51.3 * w` to p0 and p1). The 52 mm ribbon then overlaps the r 26 pad by a cap 0.7 mm high. Result: PASS (fails from 51.5 mm). Others silent. Fix: measure the width of each join (for example the length of the ribbon's end section inside the pad or plate) against a stated minimum. Raising CONNECT_OVERLAP_MM is not the fix: the stored YAM already fails at 3 mm.
4. **An end link whose mount is not on its pad.** `mount_on_pad_mm` (link_body.py:191) tests `min(mount z) - max(pad z) <= tol` (one sided) and the vertex radius, never contact.
   a. `sq = [[-4,-4],[4,-4],[4,4],[-4,4]]; d['end_link']['mount'].update(pieces_xy=[sq], outline_xy=sq)` on gen-v2 YAM: the block stands inside the 13.8 mm bore. PASS, `end_link` 'planned and valid'; `share_material(pad, mount)` of the model's own parts is False even at overlap 0. Others silent.
   b. `d['end_link']['mount']['z'] = [-50.0, -40.0]`: PASS, 'planned and valid' (rule 2c alone notices, by the face height).
   Fix: one contact test on `model.link_parts[id(E)]` (roles pad, mount), the same notion as for links.
5. **A stop block detached from its link.** `link(d, 'link_34')['stop_block']['z'] = [-3.6, -1.0]` (1 mm of air under the pad). PASS. Others silent (rule 3 only asks whether the blocks engage). The stop block is printed as part of the link: sub-check d should include it (top face on the pad underside, r_in below the pad radius). Same for the end link's.
6. **The planner process died, its last interim plan passes.** The gen-v0 adapter writes the best plan so far with status `partial` during the sweep (tools/plan_dump.py:256); `solve.stopped_by_budget` is only written after the loop (258). `load_arm` reads `killed_at_s` only.
   Edit: `d['status'] = 'partial'; d['solve'].pop('stopped_by_budget'); d['solve']['combos_tried'] = 1`, saved beside `yam.run.json` = `{"returncode": -9, "killed_at_s": null}`, loaded with `load_arm`. Result: PASS, provenance 'native, stopped by budget'. Should be `R1 crash` (the generator did not return). From gen-v2 on the interim status is `running`, which is `R1 no plan`: the hole is the gen-v0 style run only. Fix: `load_arm` keeps `returncode`; rule 1 fails a non-zero one, and a plan whose `solve` has no `stopped_by_budget` key.
7. **Planted fault E4 (CHECKLIST R1-27) on another link.** `P = link(d, 'link_12')['plate']; P['z'] = [P['z'][1] - 1.0, P['z'][1]]` (plate 1 mm thick). PASS. Others silent. R1-27 fails only because link_23's ribbon happens to cross the opening. Nothing compares a link's pad top or plate free face with the checker's `rotor_pad_t` 8.0 and `plate_z` -32.5. A 1 mm pad passes rule 1 too (on link_34 scorer-3's rule 5 notices it through a screw ring); an end link pad 1 mm thick passes, others silent. Fix: sub-checks f and g compare both faces.

### Fine, fails

8. **Same slab, z written top first.** `P['z'] = [P['z'][1], P['z'][0]]` on a plate (or a pad): FAIL "no material joins". `plate_seat_offset_mm` and `pad_on_rotor_face` read min and max, the prisms read z[0], z[1]. Low priority (no adapter writes it); sort once or name the fault.
9. **A mount block wider than its pad** (pieces scaled by 1.02, 0.52 mm beyond r 26): FAIL `R1 link not one connected body`. It is connected. The decision says "refused, disconnected or not on its rotor"; an overhang is none of these (rule 5 or information).

### Right verdict, wrong reason
- Section thickness or width 0 (also plate or pad thickness 0): FAIL "no material joins the rotor pad to the landing plate". The cause is the erosion in `share_material` (pieces thinner than 0.5 mm vanish), not a named check. Thickness 0.6 or width 1.0 pass rule 1 (scorer-3 rule 5 has "under the smallest printed link body 25.0 x 7.8"; confirm rule 5 keeps it).
- One link refused and another absent: both empty pairs read `R1 link refused` (check.py:246).
- A refused record beside a valid planned link of the same pair: PASS. The owner's words are "none refused"; say which it is in the README.

### Raises instead of judging
- A crash record without `message`: `KeyError` in provenance.py:38.
- A planned link without `centre_line`, with `plate` None, or without `name`: the Model raises in `LoadedArm`; `run.py` catches KeyError and ValueError only, so `plate: None` (TypeError) stops a whole `--dumps` run. `checker.common.dump.schema_problems` exists and no rule calls it: rule 1 step 1 should (a planned link without geometry is not built).
