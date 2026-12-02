# Rule 5: Printable and assemblable

## The rule, in the owner's words

"Printable and assemblable: web at least 3 mm, 2 mm of material around screws, bend radius,
nothing on a screw head." (Esteban, criteria v1, EXO-528: "Every part passes the print and
assembly rules.")

## Decisions

Owner (2026-12-01, EXO-528, EXO-529): every part the plan emits is judged, the end link
included; screwdriver access is NOT a rule (an L-shaped hex key is fine), material on a screw
head is; bed fit is information (Bambu P1S 256 x 256 mm, Bambu H2S 340 x 320 x 340 mm).

Coordinator, after the Codex and Fable checks (EXO-651, EXO-652; EXO-640 fix round), each one
constant or one line to change if the owner sees it otherwise: rings 2.0 mm from the hole's
EDGE (the planner's rule); the counterbore wall its own 1.0 mm (the module's design value, to
be confirmed by the owner); a link's own plate round a head judged after the builder's
counterbore cut; outlines that disagree NOT CHECKED; the 135 deg bend cap information; lengths
judged within 1e-3 mm, angles never; no 25 x 7.8 section, only no side under the 3 mm wall; a
head covered by ANOTHER body fails only if no sampled angle of the joints between frees it; a
1 mm plate is rule 1's.

## The rule as code

`check(arm)` in `check.py`, for every printed part (`parts.printed_parts`):

```
check(arm)            no model: NOT CHECKED (R5 no plan); no planned part: NOT CHECKED
  judge(part)
    outlines(part)    an outline the dump gives twice is one solid      (else NOT CHECKED)
    section(part)     neither side of the ribbon's section under 3 mm
    bends(part)       every bend: centre line radius, inside wall
    stop_root(part)   the stop block's root chord at least 3 mm (the owner's wall)
    -- the part placed on its modules, its outlines agreeing (else NOT CHECKED) --
    web(part)         3 mm round the actuator opening, both plate faces
    screw_rings(part) 2 mm round every screw hole; 1 mm round every counterbore
    insert_bores(part) every heat-set insert bore as deep as its insert, inside its part,
                      walled as its maker asks (EXO-965)
    screw_heads(part) no solid on a screw head that cannot be moved off it
    cup_screws(part)  a cup's screws engage their pad inserts; its pockets clear the rotor heads
  every module's printed stator (stop_roots.printed_stators): stop_root on its joint stop and
  its buttress
  information: bed fit, mass, part count, head clearances, driver paths (information.py)
```

The verdict is FAIL with any failure reason; else NOT CHECKED with any not-checked reason (a
part not placed, outlines that disagree, a URDF not shown to be the plan's); else PASS. The
thresholds and the comparisons are in check.py; the measurements in `outline.py` (one boundary
per part, from checker.common.boundary), `footprint.py` (the swept ribbon sliced by a face),
`web.py`, `rings.py`, `bends.py`, `screw_heads.py`; the reason sentences in `reasons.py`;
placement and poses in `parts.py`.

## Exact definition

1. **Outlines.** A plate outline, a pad chord and an end link's mount block are each dumped
   twice (exact segments and polygon; pieces and outline). Each is measured as the solid the
   proxy model builds (`boundary.outline_polygon`, `mount_pieces` and their union `mount.solid`).
   Their two descriptions more than OUTLINE_AGREE_TOL_MM apart (`outline_deviation_mm`,
   `mount_outline_deviation_mm`: every edge and arc walked): the part is NOT CHECKED.
2. **Section.** The ribbon's thinner side at least SECTION_SIDE_MIN_MM (sides compared as
   lengths: 52 x 8 and 8 x 52 are one solid).
3. **Bends.** Every arc of the centre line, drawn through its three points (`ribbon.arc_info`):
   radius at least BEND_R_MIN_MM; inside wall, the radius less the swept section's reach toward
   the centre (T/2 |n . e1| + W/2 |w . e1|), at least BEND_WALL_MIN_MM.
4. **Web.** On both plate faces (free: the plate's lowest z; mating: its highest), the actuator
   opening (the checker's XL330 box plus margin, projected along the landing module's axis
   onto the face, `model.opening_quad`) lies inside the plate's outline at least WEB_MIN_MM
   from it (the exact distance between its edges and the outline, Shapely's); and at least
   WEB_MIN_MM from where the ribbon's swept volume crosses that face inside the plate (`footprint.ribbon_slices`: slabs
   between consecutive sections, one exact slab per straight, every FOOTPRINT_STEP_MM along an
   arc, sliced by the face; a slab within FLUSH_TOL_MM of it lies in it).
5. **Screw rings** (`rings.py`), each the smallest of its bounds, at least RING_MIN_MM from the
   hole's edge: the 3 inserts on each plate face (plate outline, the projected opening, the
   other inserts, the ribbon crossing that face); the 4 rotor holes on the pad's outer face
   (pad edge, other holes, the ribbon leaving the face outside the r 6.9 bore, the mount
   block) and rotor side (pad edge, other holes, the own stop block's annular sector, exact);
   the flange holes and pin on the mount face (the block's boundary, every other feature by
   index; a feature off every piece is held by nothing). **Counterbore walls**: from each rotor
   counterbore (r 3.1) to the pad edge, the centre bore (r 6.9) and the other counterbores, at
   least COUNTERBORE_WALL_MIN_MM.
6. **Nothing on a screw head**: each head's volume, a cylinder of the M3 head radius 2.75
   (rotor: seat z 6 to top z 9 in the pad module frame; insert: 3 mm under the plate's free
   face), against the arm's proxies by GJK (each eroded by 0.1 mm), exemptions by part
   identity. A rotor head may sit in its own pad, fused top and beside its own heads; the
   link's own ribbon, plate, stop and mount count only above the pad face (the counterbore is
   cut through them below it); its own insert screws count over the whole head. An insert head
   may touch only its plate and its own insert heads. Judged at the reference pose (each joint
   at its URDF zero or nearest swept angle; module i is corpus joint i). A cover by the part's
   own rigid body FAILS; a cover by another body fails only if no angle frees it: each joint
   between the two bodies alone, every HEAD_FREE_STEP_DEG of the range the device turns it
   (URDF range less 0.5 deg, narrowed to its stop contacts where the stop holds; a held travel
   narrower than the two margins is its own middle, never the URDF range: EXO-880), the others
   at the reference pose.

7. **Stop block roots** (`stop_roots.py`, EXO-880). Both blocks of every joint stop are
   printed: the link stop on its pad (the link's or end link's `stop_block`) and the joint stop
   on the module's stator (its own `joint_stop` record, else the documented 15 deg block: every
   module's stator is a printed part, named `<module>.stator`). Each block's root, where it
   meets that material, is at least STOP_ROOT_CHORD_MIN_MM across: the chord 2 r_in sin(h) at
   its inner radius r_in, h its half width (at most 90 deg), from the drawn numbers. A module
   whose joint stop cannot be drawn has no root to judge (rules 1 to 3 fail it). 3 mm is the
   owner's wall (EXO-845, EXO-889: a 0.5 deg stator blade, 0.18 mm across, passed every rule);
   it costs about 8.6 deg of travel at r 20 (8.2 at r 21.05). The alternative considered was
   the planner's 1.8 mm floor (Codex EXO-879), kept for the last point of coverage.

Module dimensions are checker.common.module's (exo-joint.md); the dump's module record is
never read.

## Constants

| Constant | Value | Why |
|---|---|---|
| WEB_MIN_MM | 3.0 mm | the owner's web |
| RING_MIN_MM | 2.0 mm | the owner's 2 mm round a screw, from the hole's edge (the planner's HOLE_FLAT_RING) |
| COUNTERBORE_WALL_MIN_MM | 1.0 mm | the module's design: every counterbore is 1.0 mm from the centre bore (exo-link.md "Walls"); the owner to confirm |
| SECTION_SIDE_MIN_MM | 3.0 mm | the owner's 3 mm wall, for the ribbon's thinner side; he set no section |
| BEND_R_MIN_MM | 15.0 mm | the bend radius rule, centre line (the planner's BEND_R) |
| BEND_WALL_MIN_MM | 5.0 mm | the bend radius rule, inside wall (the planner's WALL_R_MIN) |
| STOP_ROOT_CHORD_MIN_MM | 3.0 mm | a stop block's root chord, both blocks (link stop on its pad, joint stop on its stator): the owner's 3 mm wall (EXO-845, EXO-889; at r 20 two 3 mm roots leave 342.80 deg of travel); considered instead: 1.8 mm, the planner's floor and Codex's proposal (EXO-879: 349.68 deg, 12.42 mm2 of root under a 15.84 mm2 contact face) |
| MEAS_TOL_MM | 1e-3 mm | lengths only: Lite 6, xArm 6, xArm 7 webs are 0.00012 mm short |
| FLUSH_TOL_MM | 0.01 mm | a ribbon face this close to a plate or pad face lies in its plane: common.material's, the one flush tolerance (no longer defined twice, EXO-880) |
| OUTLINE_AGREE_TOL_MM | 0.05 mm | the proxies simplify outlines to 0.05 mm; stored plates deviate 0.0005 mm at most |
| FOOTPRINT_STEP_MM | 0.25 mm | arc slabs this long: 0.0005 mm off the swept arc at r 15 |
| HEAD_FREE_STEP_DEG | 5.0 deg | a cover by another body: the joints between sampled this finely |
| INSERT_HEAD_CLEAR_MM | 0.25 mm | information: clearance asked round an insert head |
| BEND_CAP_DEG | 135 deg | information: the planner's cap (pairgen.BEND_MAX_DEG), a solver rule against hairpins |
| DRIVER_PATH_R_MM | 3.5 mm | information: the planner's report-only driver path (pairgen.DRIVER_R) |
| DRIVER_PATH_L_MM | 30.0 mm | information: its length out from the face driven from (32 mm from a rotor seat) |
| BEDS | P1S 256 x 256 x 256, H2S 340 x 320 x 340 | information: the owner's printers |
| BED_FOOTPRINT_STEP_DEG | 1.0 deg | information: footprint search |
| BED_TURN_STEP_DEG | 0.5 deg | information: turned on the bed |
| PLA_G_CM3 | 1.24 g/cm3 | information: solid, so an upper bound |

NOT_COVERED (check.py) is "What a PASS does not cover", below.

## Every implementation choice and its effect

| Choice | Effect | Source |
|---|---|---|
| One boundary per part: the model's polygon, pieces' union | measurement and collision see one solid; webs move by up to 0.0016 mm against the exact arcs (chords) | Codex #3, EXO-715 |
| Two descriptions over 0.05 mm apart: NOT CHECKED | E3, E3b, an 8 mm shortcut, a mount outline wider than its pieces are not judged | Codex #4, Fable #1 |
| Ribbon as swept slabs sliced by the face | a ribbon square to a face is seen (1.99974 mm) | Codex #2 |
| Rings from the hole's edge, 2.0 | the planner's own rule; gen-v2 1.90 fails, gen-v3 2.1 passes | decision |
| Counterbore wall 1.0 (pad edge, centre bore, counterbores) | r 15 pad fails (0.9); the 1.0 bore wall passes | decision, Codex #1 |
| Rotor side rings kept (rim, holes, own stop) | the planner's hole_flat_rings bounds; that face is no seat since the fused top (Fable EXO-694) | task |
| Stop block distance exact (annular sector) | ring_min 7.4 where scorer-3 read 7.4001 to 7.4009 | builder |
| Features compared by index; no bound means held by nothing | a pin on a hole fails; a hole off the block fails | Codex #5, Fable #2 |
| Head contact at r 2.75; r 3.1 (or 2.75 + 0.25) reported | 0.15 mm of air is no hit | Codex #7 |
| Exemptions by part identity, never names | a renamed end link no longer hides 8 hits | Codex #6 |
| Own printed parts count only above the pad face | the own plate inside the pad slab (R5-19) passes; raised 1 mm it fails | decision |
| Cover by another body: free at a sampled angle is information | FANUC, Unitree Z1 pass | decision |
| The sampled angles inside the device's own travel (`common.joint_ranges.sweep_interval`: a held travel under 1 deg is its middle) | a head freed only at an angle the stops forbid fails (R5-49; was freed at -9.5 deg inside a 0.0001 deg travel) | Codex EXO-877 |
| Placement measured; no label; module i is corpus joint i | no frame_a is NOT CHECKED; a wrong joint label does not raise | Codex #6, Fable #5 |
| Section, bends, outlines judged before placement | an unplaced 0.2 mm ribbon fails | Codex |
| Section: thinner side under 3 mm only | 52 x 7.79, 24.9 x 8, 8 x 52 pass | decision, Codex #8 |
| Arcs through their three points | a declared r that disagrees is not believed | Codex #8, EXO-653 |
| Bend cap 135 deg information | no failure on a 150 deg arc | decision |
| Tolerance 1e-3 mm on lengths, none on angles | Lite 6, xArm 6, xArm 7 pass | decision |
| No plan: NOT CHECKED (scorer-3 FAILED it; scorer3.py reads that card as not checked) | rule 1 is the one rule that fails a missing plan; rules 2 to 5 cannot judge one | coordinator |
| No printed part, unverified URDF: NOT CHECKED | never a pass | Fable #4, EXO-653 |
| Plate and pad thickness not judged | rule 1's (documented 8 mm) | decision |
| Sharp corner not a bend | rule 1's (R5-13) | builder |
| Webs exact (Shapely), faces at the plate's z extremes | scorer-3 sampled every 0.1 mm, validated on YAM's solids; exact since EXO-885 S6 (the stored webs moved by at most 3.6e-15 mm, EXO-897) | scorer-3, EXO-885 |
| Deviation measured by Shapely (exact distances from points walked every 0.05 mm, arcs as chords within 1e-4 mm) | EXO-885 S6; before it the own grid `Nearest` (EXO-762: 128 stored outlines, 736 s to 28 s) | cost, EXO-885 |
| Stop blocks as drawn | the link's block and the module's own joint stop (any arc, radii, height: `common.module.module_joint_stop`) are measured and collided as their records draw them; stator volume per module in the mass | EXO-736 |
| Pad frame is the record's (`common.model.Model.record_frame`) | a link or end link drawn in another of the rotor's four positions is measured in its own frame | EXO-733 |
| The stators are printed parts (`stop_roots.printed_stators`), judged on their joint stop's root only | stored stators carry the documented or their own blocks (chords 5.5 to 21.05 mm) | EXO-880 |
| Stop root chord at the inner radius, 3.0 mm, both blocks | a block under about 8.6 deg at r 20 fails: no gen-v0 to gen-v3 plan; gen-v4 UR5e (A3, A5, A6), ViperX and WidowX (A1), whose 5 deg blocks are 1.80 mm (link) and 1.84 mm (stator) | EXO-845, EXO-889, owner via EXO-880 |
| A stop's supports are parts of their stator or link (EXO-965): the buttress and the pad ear drawn by the model, each with a root chord 2 r_in sin(arc / 2) held to the same 3.0 mm | they collide and cover heads like any solid; generator v5's (r 27 and 26, arcs of 7.25 to 65.5 deg) pass; a 5 deg one fails | EXO-916 2 |
| A mount bored through is one outline with its inner loop (`checker.common.mount`): `outline_xy` plus the bore's circle against the union of its pieces, a hole of the union a polygon circumscribing the declared circle | generator v5's bored mounts are measured (they were NOT CHECKED, 16.683 mm apart); a bore record moved 1 mm or 0.75 mm smaller is NOT CHECKED | EXO-965 |
| In the block is asked of the union of its pieces (Shapely) | a hole on the seam of two pieces is in material (a ring of -11 mm before) | EXO-965 |
| Rings round every bore: a mount face's holes to the block (its bore included), each other, a recess pocket its record cuts (a hole inside it opens into its floor) and a register boss over them (the boss as drawn: its disc less its cut-outs, EXO-983); a cup's screw counterbores; a pad's cup inserts and dowel to its edge, centre bore, rotor counterbores | Z1's M3 bores 0.25 mm under its 56 mm boss fail; Gen3's M5 in the floor of its 71 mm pocket pass | EXO-965 |
| Insert bores read by their drilled size (common.fasteners.thread_of_bore), never their label: depth at least the insert's length (CNC Kitchen standard inserts), within the part's material under the face (a one-piece mount over the pad's ring: the pad too; a cup: its own), the ring at least the most of RING_MIN_MM, the insert maker's least wall and the record's declared wall | generator v5's bores pass; a gen-v3 or gen-v4 hole without a depth is judged on its wall only (stated) | EXO-965 |
| A cup is a second printed part (`<end link>.cup`), judged on its own; the pad's rotor screws are judged before it goes on (it is not over them then), its own screws from its face through their counterbores; each reaches into its pad insert at least an ISO 4032 nut's height (M3 2.4 mm) and ends before the bore's bottom; a pocket of the cup clears every rotor head under it | SO-101's 68 mm cup's M3 x 30 end 34.2 mm short: FAIL; ViperX's M3 x 8 engage 4.0 mm: pass | EXO-916 4, EXO-965 |

## Reasons

The keys of `REASONS` in `check.py`; one reason per part for its web, its rings (the worst,
with the count under), its counterbore walls, its section; one per bad bend and per stuck head:
`R5 web under 3.0`, `R5 screw ring under 2.0`, `R5 counterbore wall under 1.0`,
`R5 section side under 3.0`, `R5 bend radius`, `R5 plate or wall on a screw head`,
`R5 stop root chord under 3.0` (failures; one per part or stator whose block's root is under),
`R5 insert bore too shallow`, `R5 insert bore through its part`, `R5 insert wall too thin`
(one per part, the worst), `R5 screw does not hold` (one per cup screw; EXO-965);
`R5 no plan`, `R5 no printed part`, `R5 URDF not verified`, `R5 part not on its modules`,
`R5 outlines disagree` (NOT CHECKED). The codes keep scorer-3's threshold values in their
names (parity; rename at the switch-over, Fable EXO-694).

## Numbers reported

By part name: `web_min_mm` (links), `ring_min_mm`, `counterbore_wall_min_mm`,
`section_min_side_mm` (parts with a ribbon), `bend_r_min_mm`, `bend_wall_min_mm` (parts with an
arc), `screws_covered` (heads that fail), `stop_root_chord_min_mm` (parts with a stop block and
every stator, by `<module>.stator`; the narrowest of a block's and its support's roots),
`insert_wall_min_mm` (parts with insert bores), `cup_screw_engage_min_mm` (a cup).

## Information only (never the verdict)

Per part (`information.parts`): the outline deviations, the section, every bend with its turn
and the arcs over BEND_CAP_DEG, the webs per face, every ring and counterbore wall with its
bound, the heads freed by turning a joint (which joint, which angle), the solids inside a
head's clearance (`head_clearance`), the blocked straight driver paths. `bed_fit` (extent laid
on the largest face, fit on each bed straight or turned, the longest part, the parts no printer
takes), `printed_mass`, `part_count`.

## What a PASS does not cover

NOT_COVERED: plan level (convex proxies, not solids; no slicing, no print; fillets, labels and
the counterbores themselves are not modelled); no support, overhang or orientation rule; plate
and pad thickness (rule 1's); no assembly order (a cover by another body is sampled one joint
at a time); no stiffness or strength; screwdriver access, bed fit and the bend cap
(information); the module's printed stator is judged on its joint stop's root chord only (its
other dimensions are the documented module's), the rotor bottom not at all; a stop block's
strength (its root is held to the 3 mm wall, not to its load under impact), and a stop face's
engagement is rules 2 and 3's.

## Inputs

`arm.model` (placement, frames, proxies, `link_parts`, the end link, `opening_quad`, `body_T`),
`arm.stops()` (held travel, for the joint sweeps), `arm.urdf` (reference pose),
`arm.urdf_verified`. Shared code: checker.common.boundary, geometry2d (polygon,
signed_distance), proxies (face_point), ribbon (arc_info, arc_defects, transported, seg_roll,
centre_samples), collision (Prim),
module, joint_ranges (sweep_interval), sampling (grid), model (MALFORMED).

## Source in scorer-3

tools/score_arm.py at df7949b: `rule5` (web, insert rings, section, bends, screws, the end
link), `rotor_pad_rings`, `bed_fit`, `prim_vertices`, `link_volume`, the counts of `graded`.
Not ported: `ribbon_footprint` (replaced by the swept slabs), `section_model_twist` (rule 1's),
`hull2d`, `poly_dist_or_inside`, the end link's driver path as a failure.

## Parity with scorer-3

`python3 -I checker/parity.py --rules 5 --details` on every stored scorer-3 card pair
(2026-12-01): 36 arms (gen-v0 28, Piper's card a scorer failure; gen-v2 3; gen-v3 5).
Verdicts: 30 the same, 6 changed, each by a decision of this fix round:
- Lite 6, xArm 6, xArm 7 (gen-v0) PASS: their webs of 2.999881 mm are within MEAS_TOL_MM
  1e-3 (scorer-3: 1e-6);
- FANUC LR Mate, Unitree Z1 (gen-v0), Panda (gen-v3) PASS: the head scorer-3 found covered is
  covered by ANOTHER body, and a turn of a joint between frees it (reported with the angle).
Codes: one more on Doosan M1013 (`R5 web under 3.0`, link_56 2.9934 mm on a plate face: the
ribbon's swept volume enters the face there; its outline web is 10.9934, the same 0.0066 mm
short; the arm already fails on its heads). Numbers, every difference in five classes (a
classifier over the parity log, nothing else):
- `ring_min_mm` 7.4 exact where the own stop block bounds it (scorer-3 7.4001 to 7.4009), 38;
- `ring_min_mm` and `web_min_mm` on the model's polygon instead of the exact arcs, within
  0.0016 mm (the chords), 226;
- `web_min_mm` lower where the ribbon enters a face square to it, which scorer-3's section cuts
  never saw (Codex EXO-651): 67, often exactly 8 mm lower (3.0 for 11.0: the planner lands the
  ribbon 3.0 mm from the opening by design), all at least 2.99988 but Doosan's;
- `screws_covered` 1 to 0 on the three heads above;
- `bend_r_min_mm`, `bend_wall_min_mm` gone on MyCobot link_45 and Sawyer link_67: their only
  "arc" is 0.0001 mm long (0.0003 deg), three points that fix no circle
  (common.ribbon.arc_is_degenerate); scorer-3 read r 31 from its declared fields.
`scorer3.py` maps the renamed codes back (CODE_MAP) and reads a stored "no plan" FAIL as not
checked (rules 2 to 5 cannot judge a missing plan; rule 1 fails it).

EXO-965 (`parity.py --rules 1,2,3,5`, before and after): rule 5 moves on two stored plans only,
gen-v3 UR5e and iiwa 14, PASS to FAIL `R5 insert wall too thin`: their M6 insert bores (8.1 mm)
are walled 2.1 mm, over the 2 mm rule and under the insert maker's 3.3 mm (CNC Kitchen); the
round 4 iiwa fixture likewise. Every other rule 5 cell is unchanged.

## Tests

`tests/test_check.py`: one test per CHECKLIST line (R5-01 to R5-46) plus the interface, each
asserting the verdict with the reason; faults isolated per face, bound and threshold. The
outline deviations are Shapely's (EXO-885 S6; each plate cost 2 to 6 s before EXO-762's grid).

Mutations (one at a time: a constant moved, a bound, face or check dropped, the verdict or the
placement bypassed; scratch harness, not in the package): 42 of 42 caught after the fix round.
The reviews counted on 369c29d: Codex 8 of 15, Fable 22 of 58 (14 of 50 thresholds and bounds).
