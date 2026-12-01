# Rule 5: Printable and assemblable

## The rule, in the owner's words

"Printable and assemblable: web at least 3 mm, 2 mm of material around screws, bend radius,
nothing on a screw head." (Esteban, criteria v1, EXO-528: "Every part passes the print and
assembly rules.")

## Decisions taken

Owner (2026-12-01, EXO-529, EXO-528):
- Every part the plan emits is judged, the end link included.
- Screwdriver access is NOT a rule (an L-shaped hex key is fine): material on a screw head
  counts, a blocked straight driver path above it is information.
- Bed fit is information (Bambu P1S 256 x 256 mm, Bambu H2S 340 x 320 x 340 mm).

This builder (EXO-640), each a question for the owner if he sees it otherwise:
- A sharp corner (no arc) is rule 1's: rule 5 does not count it again (CHECKLIST R5-13).
- The rotor pad's outer face is opened by the counterbores (r 3.1): the wall from a counterbore
  to the pad's edge is the material round that screw (Codex R5-08: a pad of r 15 leaves 0.9 mm,
  which scorer-3 passed as a 2.4 mm ring from the hole). What rises from the face is measured
  from the hole's edge, as the planner's HOLE_FLAT_RING is (gen-v2's 1.90 mm, gen-v3's 2.1).
- The link's own plate, stop and insert heads count over a rotor head's whole volume; only the
  link's own ribbon, which joins the pad inside its slab where the counterbore is cut through
  it, counts above the pad face alone (Codex R5-19, which scorer-3 passed).
- A dump whose two descriptions of one outline disagree fails (`R5 outlines disagree`): the
  printed plate is then undefined (Fable E3, E3b; CHECKLIST R5-04).
- The planner's bend cap (135 deg) is part of the bend rule.

## The rule as code

`check(arm)` in `check.py`, for every printed part (`parts.printed_parts`: each planned link and
the end link, placed by measured geometry, never by the labels a, b, attach):

```
check(arm)                no plan geometry for this URDF: FAIL, R5 no plan
  outlines(part)          the plate's (and pad's) outline is one geometry
  web(part, faces)        WEB_MIN_MM round the actuator opening, both plate faces
  screw_rings(part, faces)  RING_MIN_MM round every screw hole
  section(part)           the ribbon at least the smallest printed link body
  bends(part)             every arc: radius, inside wall, turn
  screw_heads(part, pose) no solid in a screw head's volume
```

Each sub-check returns a `Finding` (numbers, named reasons, details); the thresholds and the
judging are in check.py, the measurements in the sibling modules: `outline.py` (one geometry per
outline), `footprint.py` (where the ribbon crosses a face), `web.py`, `rings.py`, `bends.py`,
`screw_heads.py`, `information.py` (bed fit, mass, part count). A part that is not on its
modules is not measured: the rule is then NOT CHECKED (never a pass) unless something else fails.

## Exact definition

Rule 5 PASSES when every printed part is placed and, for each:

1. **Outlines.** Where the dump gives a plate (or pad) outline both as exact segments and as a
   polygon, the two lie within OUTLINE_AGREE_TOL_MM of each other (two sided: every polygon
   vertex to the segments, every segment's ends and middle to the polygon). The exact segments
   are what is measured, distance and inside test alike (`outline.Outline`).
2. **Web.** On both plate faces (free, the plate's lowest z; mating, its highest), the actuator
   opening (the checker's XL330 box plus the opening margin, projected along the landing
   module's axis onto that face) lies inside the outline with at least WEB_MIN_MM to it
   (the opening's edges walked every WEB_SAMPLE_MM, corners included); and where the ribbon
   crosses that face inside the outline (its section cut by the face every FOOTPRINT_STEP_MM; a
   section within FLUSH_TOL_MM of the face lies in it), at least WEB_MIN_MM to that footprint.
   The end link has no plate.
3. **Screw rings.** At least RING_MIN_MM for every ring (`rings.py`), each the smallest of its
   bounds:
   - the 3 insert holes (r 1.6 at r 19.25), each plate face: plate outline, actuator opening,
     the other inserts, the ribbon crossing that face; all from the hole's edge;
   - the 4 rotor holes (r 1.6, counterbore r 3.1, at r 11), pad outer face: the pad's edge
     (rim, or chord outline) and the other counterbores from the counterbore's edge; the ribbon
     leaving the face (outside the r 6.9 bore) and the end link's mount block from the hole's
     edge;
   - the same holes, pad rotor side: the pad's edge, the other holes, the part's own stop block
     (exact distance to its annular sector), from the hole's edge;
   - the tool's flange holes and dowel pin on the end link's mount face (gen-v3 `mount.holes`,
     `mount.pin`): the block's outline and each other.
4. **Section.** The ribbon at least SECTION_MIN_W_MM wide and SECTION_MIN_T_MM thick.
5. **Bends.** Every arc of the centre line: radius at least BEND_R_MIN_MM; inside wall at least
   BEND_WALL_MIN_MM, the wall being the radius less the swept section's reach toward the bend
   centre, T/2 |n . e1| + W/2 |w . e1| (checker.common.ribbon's transported section); turn at
   most BEND_TURN_MAX_DEG.
6. **Nothing on a screw head**, at the reference pose (each joint at its URDF zero or the
   nearest angle inside its swept range): no solid of the arm in a head's volume, tested by
   GJK against every part's convex proxies (each eroded by the 0.1 mm overlap tolerance):
   - each rotor M3 head, the counterbore cylinder r 3.1 from the seat z 6 to the head top z 9
     (pad module frame): against every part except the part's own pad, fused top and rotor
     heads; the part's own ribbon only from the pad face (z 8 + FLUSH_TOL_MM) up;
   - each insert M3 head, r 2.75 + INSERT_HEAD_CLEAR, 3 mm under the plate's free face (up to
     FLUSH_TOL_MM under it): against every part except that plate and its own insert heads.

Module dimensions (holes, counterbores, heads, the opening, the pad face) are
checker.common.module's (exo-joint.md); the dump's module record is never read.

## Constants

| Constant | Value | Why |
|---|---|---|
| WEB_MIN_MM | 3.0 mm | the owner's rule |
| RING_MIN_MM | 2.0 mm | the owner's rule (the planner's HOLE_FLAT_RING) |
| BEND_R_MIN_MM | 15.0 mm | the bend radius rule, centre line (the planner's BEND_R) |
| BEND_WALL_MIN_MM | 5.0 mm | the bend radius rule, inside wall (the planner's WALL_R_MIN) |
| BEND_TURN_MAX_DEG | 135 deg | the planner's bend cap (pairgen.BEND_MAX_DEG, EXO-578: a 177 deg hairpin was taken) |
| SECTION_MIN_W_MM | 25.0 mm | the smallest printed link body, Link 23's 25 x 7.8 bar (exo-link.md) |
| SECTION_MIN_T_MM | 7.8 mm | same |
| INSERT_HEAD_CLEAR | 0.25 mm | radial clearance asked round an insert screw head |
| MEAS_TOL_MM | 1e-6 mm | numerical tolerance on every threshold (YAM webs of 3.0001 mm pass) |
| FLUSH_TOL_MM | 0.01 mm | a ribbon face this close to a plate or pad face lies in its plane (gen-v2 absorbs 7e-5 mm tilts) |
| OUTLINE_AGREE_TOL_MM | 0.05 mm | the proxy model simplifies outlines to 0.05 mm; the stored dumps differ by 0.0016 mm at most (the polygon's chords on the arcs) |
| WEB_SAMPLE_MM | 0.1 mm | the opening's edges walked this finely (scorer-3's, validated against the solids, R5-06) |
| FOOTPRINT_STEP_MM | 0.05 mm | the ribbon's section cut by a face this often (scorer-3's) |
| DRIVER_PATH_R_MM | 3.5 mm | information: the planner's report-only driver path (pairgen.DRIVER_R) |
| DRIVER_PATH_L_MM | 30.0 mm | information: its length from the seat face (pairgen.DRIVER_L) |
| BEDS | P1S 256 x 256 x 256, H2S 340 x 320 x 340 | information: the owner's two printers |
| BED_FOOTPRINT_STEP_DEG | 1.0 deg | information: a part's smallest footprint searched in these turns |
| BED_TURN_STEP_DEG | 0.5 deg | information: its fit on a bed searched in these turns |
| PLA_G_CM3 | 1.24 g/cm3 | information: printed plastic, solid, so the mass is an upper bound |

NOT_COVERED (check.py) lists what a PASS does not cover (below).

## Failure reasons

The keys of `REASONS` in `check.py`; one reason per web, ring set (the worst ring, with the count
under the threshold), section, bend and covered screw, each with its numbers (part, measured
value, threshold):

- `R5 no plan`: no model of the plan (no geometry, or a plan for another URDF).
- `R5 part not on its modules`: NOT CHECKED, a part whose pad is on no module rotor or whose
  plate is under no module cannot be measured (rule 1 fails it).
- `R5 outlines disagree`: a plate's (or pad's) exact segments and polygon more than
  OUTLINE_AGREE_TOL_MM apart.
- `R5 web under 3.0`: a plate face leaves less than WEB_MIN_MM round the opening.
- `R5 screw ring under 2.0`: a ring under RING_MIN_MM.
- `R5 section under the smallest printed link`: a section under 25 x 7.8.
- `R5 bend radius`: a bend's radius or inside wall under its minimum.
- `R5 bend over 135 deg`: an arc turning more than BEND_TURN_MAX_DEG.
- `R5 plate or wall on a screw head`: a solid in a head's volume.

## Numbers reported

Each by part name, the end link included where it applies: `web_min_mm` (links), `ring_min_mm`,
`bend_r_min_mm`, `bend_wall_min_mm`, `bend_turn_max_deg` (parts with an arc), `screws_covered`
(count).

## Information only (never the verdict)

- Per part (`information.parts`): the webs per face, every ring with its bound, the section,
  every bend, the outline gaps, the covered screws, and the screws whose straight driver path
  (DRIVER_PATH_R_MM about the axis, from the head out to DRIVER_PATH_L_MM from the seat face) is
  blocked, and by what.
- `bed_fit`: per part the extent laid on its largest face (its proxies, fused top included,
  screws left out) and its fit on each bed lying straight or turned on it; the longest part;
  the parts no printer takes (UR5e, UR10e, Jaco2 in gen-v0).
- `printed_mass`: grams per part and in all, with each module's printed stator and rotor
  bottom, solid.
- `part_count`: printed parts (links, end link, a stator and a rotor bottom per module) and M3
  screws.

## What a PASS does not cover

NOT_COVERED, on every result: plan level (convex proxies, not solids; no slicing, no print;
fillets, labels and the counterbores themselves are not modelled); no support, overhang, plate
thickness or orientation rule (Fable E4: a 1 mm plate has no threshold of its own); no
assembly order (each screw judged with every part in place at the reference pose); no stiffness
or strength; screwdriver access (information); bed fit (information); the module's own printed
parts (the documented module, not judged here). Whether the flange bolt pattern is the robot's
is rule 2's question; only its rings are judged here.

## Inputs

`arm.model` (placement, frames, proxies, `link_parts`, the end link, `opening_quad`, `body_T`),
`arm.dump` through it (links: plate outlines, centre lines, sections, pads, stop blocks;
end_link: pad, stop, mount), `arm.urdf` (reference pose). Shared code: checker.common.geometry2d,
proxies (face_point, Part), ribbon (section_walk, transported, arc_info, centre_samples), model
(envelope_hits), collision (Prim), module (DOC_MODULE, DOC_BORE_R, DOC_PAD_FACE_Z, M3_HEAD_R,
M3_HEAD_H, STATOR_CM3, BOTTOM_CM3), joint_ranges (sweep_interval).

## Source in scorer-3

tools/score_arm.py at df7949b: `rule5` (2629: web, insert rings, section, bends, screws, the end
link's rings and screws), `rotor_pad_rings` (2867), `ribbon_footprint` (2937) and
`footprint_dist` (2968) in footprint.py, `bed_fit` (3015) and `prim_vertices` (3071) in
information.py, `link_volume` (3142) and the counts of `graded` (3095). Not ported:
`section_model_twist` (rule 1 judges the planner's section model), `hull2d`,
`poly_dist_or_inside` (unused), the end link's driver path as a failure (now information).

## Parity with scorer-3

`python3 -I checker/parity.py --rules 5 --details` on every stored scorer-3 card pair
(2026-12-01): 31 arms compared (gen-v0 28, Piper's stored card is a scorer failure; gen-v2 3).
Verdicts 31 the same; codes 31 the same; numbers 12 the same, 19 differ, all in `ring_min_mm`
and all for one reason, a fix: where a link's smallest ring is the one to its own stop block,
the checker measures the distance to the stop's annular sector exactly (7.4 mm on every such
link), scorer-3 to points sampled on the sector's edges every degree and every 0.3 mm (7.4001 to
7.4009, too long by up to 0.001 mm). Run with scorer-3's sampled distance put back
(verification only, not in the package), all 31 arms are the same in verdict, codes and every
number. The other fixes change no stored card: no stored plan has an arc over 135 deg (90 at
most), an outline disagreement (0.0016 mm at most), or an own plate in a head only below the
pad face (every such plate also covers the head above it); every stored pad is r 26, so the
counterbore wall (11.9 mm) is never a link's smallest ring; the stored gen-v2 end links have
nothing on a head or on a driver path, so dropping the driver path from the verdict changes
nothing there.

## Tests

`tests/test_check.py`: one test per CHECKLIST line (test_R5_NN_...), planted faults asserted by
reason code and part, valid arms that must pass; plus the interface, no plan, a part off its
modules (NOT CHECKED) and the bend cap. About a minute (each check takes about a second).
