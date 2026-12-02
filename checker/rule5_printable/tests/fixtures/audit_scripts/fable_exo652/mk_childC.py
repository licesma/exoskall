import json
body = """Commit 369c29d. Each choice in the VERDICT beyond the owner's words: origin, effect.

1. **"Walls at least 3 mm" is one wall**: the plate web round the actuator opening (WEB_MIN_MM = sweepgen.LAND_WEB). Plate thickness, pad thickness, stop block and mount pieces have no minimum (EXO-682 items 4, 5).
2. **RING_MIN_MM 2.0** is armgen.HOLE_FLAT_RING (armgen.py 181-186): a FLAT seating ring from the hole's EDGE. The checker adds the counterbore's wall to the pad edge at 2.0 (R5-08) but not its wall to the O13.8 centre hole, 1.000 mm on every link by design (exo-link.md 53; 85-88 says the seat is held to the head, not to HOLE_FLAT_RING).
3. **Screw heads are judged at one pose** (URDF zero or nearest swept angle, from the label `m['joint']`), against every body. FANUC and Unitree Z1 fail rule 5 only on such a cover (EXO-683 item 2).
4. **Section 25 x 7.8**: scorer-3's, from exo-link.md's Link 23 bar; armgen.BAR_T is 7.79; the generator's own floor is width 10. All 149 stored links are 52 x 8: no effect today.
5. **Bend cap 135 deg**: pairgen.BEND_MAX_DEG, a solver rule against hairpins, not a print rule. No stored arc over 90.
6. **INSERT_HEAD_CLEAR 0.25**: scorer-3's; the planner's head envelope is r 3.1 for every head (pairgen.py 82).
7. **MEAS_TOL_MM 1e-6** decides lite6, xarm6, xarm7 (0.00012 mm).
8. **Outlines disagree** (0.05 mm): an input fault given a FAIL; the mount's two descriptions are not compared.
9. **Bend radius 15 and inside wall 5** are the generator's (sweepgen.py 78-79); with W 52 an in-plane bend needs r 31: 13 stored arcs sit exactly on 5.0.

Information only, verified never in the verdict: driver paths, bed fit, mass, part count (tests R5-23, R5-24, R5-27).
"""
assert '—' not in body and len(body.split()) <= 300, len(body.split())
json.dump({"title": "EXO-652 detail: rule 5 verdict choices the owner did not make",
           "description": "Each threshold and scope choice in rule 5's verdict beyond the owner's words: origin and effect.",
           "body_md": body, "parent": "EXO-652"}, open('/tmp/exo652/scratch/childC.json', 'w'))
print(len(body.split()))
