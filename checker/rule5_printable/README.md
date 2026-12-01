# Rule 5: Printable and assemblable

## The rule, in the owner's words

"Printable and assemblable: web at least 3 mm, 2 mm of material around screws, bend radius,
nothing on a screw head." (Esteban, criteria v1, EXO-528: "Every part passes the print and
assembly rules.")

## Decisions already taken (owner, 2026-12-01)

- Screwdriver access is NOT a rule: material on a screw head counts, an obstructed driver path
  above the head does not.
- Bed fit is information only (printers: Bambu P1S 256 x 256 mm, Bambu H2S 340 x 320 x 340 mm).
- Every part the plan emits is judged, the end link included.

## Exact definition

Rule 5 PASSES when, for every planned link on two modules (measured placement) and the end link:

1. **Web.** On both plate faces (free and mating), the actuator opening (the XL330 box plus the
   opening margin, the checker's own constants, projected along module b's axis onto the face)
   lies inside the plate outline with at least WEB_MIN_MM to the outline (exact dumped segments
   when present, else the polygon), and, where the ribbon crosses that face from outside the
   plate (its measured footprint, a ribbon face within FLUSH_TOL_MM of the plate face is flush,
   not a crossing), at least WEB_MIN_MM to the footprint.
2. **Screw rings.** At least RING_MIN_MM of flat material beyond each hole edge:
   - the three insert holes, on both plate faces: bounded by the plate outline, the actuator
     opening, the other insert holes and the ribbon footprint;
   - the four rotor M3 holes, on both rotor pad faces (as the planner's own
     `armgen.hole_flat_rings` measures them): on the outer face bounded by the pad rim (the pad
     chord outline when there is one), the other holes, the ribbon where it leaves the face,
     the end link's mount block; on the rotor side by the rim, the other holes and the link's
     own stop block;
   - the end link's pad, the same way (gen-v2's slots leave 1.90 mm: Codex EXO-596);
   - the tool's flange bolt holes and dowel pin on the end link's mount face (gen-v3
     `end_link.mount` holes and pin): each one's ring to the block's outline and to the others
     (scorer-3 at df7949b).
3. **Bends.** Every arc of the centre line has radius at least BEND_R_MIN_MM and leaves at least
   BEND_WALL_MIN_MM on its inside wall (radius minus the half section toward the centre, with
   the swept section of checker.common.ribbon).
4. **Section.** Every ribbon is at least SECTION_MIN_W_MM wide and SECTION_MIN_T_MM thick (the
   smallest printed link body, Link 23's 25 x 7.8 bar in .knuth/docs/exo-link.md).
5. **Nothing on a screw head**, at the reference pose (each joint at URDF zero or the nearest
   angle inside its range, `checker.common.joint_ranges.sweep_interval`):
   - each rotor M3 head, its counterbore cylinder (r 3.1, from the seat z 6 to the head top z 9),
     against every part of the arm except the link's own pad, top and heads; against the link's
     own ribbon, plate and stop only above the pad face (below it the counterbore is cut through
     the link's own material);
   - each insert M3 head (r 2.75 + INSERT_HEAD_CLEAR, 3 mm under the plate's free face) against
     every part except the plate it sits on and its own heads.

## Tolerances

| Constant | Value | Why |
|---|---|---|
| WEB_MIN_MM | 3.0 mm | the owner's rule |
| RING_MIN_MM | 2.0 mm | the owner's rule (the planner's HOLE_FLAT_RING) |
| BEND_R_MIN_MM | 15.0 mm | the bend radius rule (the planner's BEND_R) |
| BEND_WALL_MIN_MM | 5.0 mm | the bend radius rule, inside wall (the planner's WALL_R_MIN) |
| SECTION_MIN_W_MM | 25.0 mm | the smallest printed link body (exo-link.md, Link 23) |
| SECTION_MIN_T_MM | 7.8 mm | same |
| INSERT_HEAD_CLEAR | 0.25 mm | radial clearance asked round an insert screw head |
| MEAS_TOL_MM | 1e-6 mm | numerical tolerance on every threshold (YAM webs of 3.0001 mm pass) |
| FLUSH_TOL_MM | 0.01 mm | a ribbon face this close to a plate face lies in its plane (gen-v2 absorbs 7e-5 mm tilts) |
| BEDS | P1S 256 x 256 x 256, H2S 340 x 320 x 340 | information only |

Module dimensions (holes, counterbores, head sizes, the opening) are checker.common.module's.

## Failure reasons

The keys of `REASONS` in `check.py` (scorer-3's codes): `R5 no plan`, `R5 web under 3.0`,
`R5 screw ring under 2.0`, `R5 bend radius`, `R5 section under the smallest printed link`,
`R5 plate or wall on a screw head`.

## Numbers reported

Per link (the end link included), by link name: `web_min_mm`, `ring_min_mm`, `bend_r_min_mm`,
`bend_wall_min_mm`, `screws_covered` (count).

## Information only (never the verdict)

- Bed fit per link: the link laid on its largest face, its minimum-area footprint, whether it
  fits each bed in BEDS straight or on the diagonal (proxy extents).
- Per link: the webs on each face, every ring with what bounds it, every bend, the section, how
  far the planner's own section model departs from the swept one.

## Not checked

- Screwdriver access (owner decision). Note: scorer-3 checked the end link's "head or driver
  path to the mount face" (a cylinder from the seat up to the mount face): only the head part of
  that test belongs to this rule; see CHECKLIST.
- No slicer, no print: proxies, not solids (labels, fillets, the counterbore itself are not
  modelled; the heads fill the counterbores to within 0.35 mm).
- Plate thickness, overhangs, support material: no rule (Fable E4: a 1 mm plate has no threshold
  of its own; rule 1 catches it as a plate off the stator).
- Whether the flange bolt pattern is the robot's (rule 2's question); only the rings are judged.

## Inputs

`arm.model` (link placement, frames, parts, end link), `arm.dump` (links: plate outlines,
centre lines, sections, pads, stop blocks; end_link: pad, mount), `arm.urdf` (reference pose).
Shared code: checker.common.geometry2d (point_in_poly, outline_dist, seg_dist, rect_dist,
poly_boundary_dist), proxies (face_point), ribbon (section_walk, transported, arc_info), model
(envelope_hits), collision (Prim), module (DOC_MODULE, M3_HEAD_R, M3_HEAD_H, DOC_PAD_FACE_Z,
DOC_BORE_R), joint_ranges (sweep_interval).

## Source in scorer-3 (port these here)

tools/score_arm.py at df7949b: `rule5` (line 2629), `rotor_pad_rings` (2867),
`ribbon_footprint` (2937), `footprint_dist` (2968), `bed_fit` (3015), `prim_vertices` (3071),
`section_model_twist` (911); the rule 5 parts of `rederive_rule1` (1673) and `card_v1` (4171).
Not ported anywhere (unused in scorer-3): `hull2d`, `poly_dist_or_inside`. Already in common:
face_point, envelope_hits, section_walk, transported, arc_info. Tests to port:
tools/test_score_arm.py `Base` (link_12 over two rotor screws), `PlantedFaults` web, ring, bend,
screw head tests, `CodexAudit.test_buried_screw_head`, `test_label_does_not_move_a_measurement`,
`FableAudit.test_section_under_the_smallest_printed_link`, `EndLink.test_flat_ring_to_the_mount_block`,
`test_solid_block_over_the_rotor_screws`.

## Parity with scorer-3

`scorer3.py`: verdict `rules.5.pass` of the v1 card; numbers per link from `rules.5.links`;
codes `rules.5.codes`. Known difference to settle: the end link's driver path (see "Not
checked"); on the stored gen-v2 YAM card the end link's screw test finds nothing, and that arm
fails rule 5 on its 1.90 mm rings alone.
