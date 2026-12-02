import json, sys
def wc(s): return len(s.split())
A = """Commit 369c29d, export /tmp/exo652/src. `d` = stored_dump(...); result = check(arm_of(d, key)). Scripts: /tmp/exo652/scratch/c*.py (temporary).

1. **End link ring read from `mount.outline_xy`; the solid is `mount.pieces_xy`; never compared** (rings.py 99-110, 128-129; common/model.py 310-314). Base gen-v2 YAM (FAIL 1.900):
   a. `del d['end_link']['mount']['outline_xy']`: PASS, ring_min end_A6 7.4. dump.schema_problems asks only for pieces_xy and z.
   b. outline_xy slots 3.5 to 3.7 and 7.5 to 7.3, pieces untouched: PASS 2.1. This is the test helper `yam_v2_channelled`: test_R5_25's valid part keeps 1.90 in its solid.
   c. outline 3.7, piece walls 3.2 from the screw axis: PASS 2.1; the solid leaves 1.6.
   Should: FAIL. Fix: measure the ring on the pieces, or add the mount to `outlines()` and fail pieces without an outline.
2. **A flange hole with no bound is dropped** (rings.py 135): outline_xy deleted, `mount.holes = [{x: 40, y: 0, r: 2}]`: no mount face ring.
3. **Plate 1.0 mm thick passes rules 1 and 5**: PiPER `link(d, 'link_12')['plate']['z'] = [-25.5, -24.5]` (mating face on the stator); also link_45, also 2.9 mm. CHECKLIST R5-28 says rule 1 catches it: only where the ribbon then crosses the opening (link_23).
4. **No wall rule besides the web**: PiPER link_23 stop block 0.4 deg wide (0.14 mm at r 20), or r 25 to 26: PASS.
5. **No printed part is a PASS**: every link refused: PASS, empty numbers. Should be NOT CHECKED.
6. **`Outline.gap` samples segment ends and middles only** (outline.py 50-53): YAM link_12 polygon replaced by the 14 points p0 and middle of its 7 segments: area 4005.6 against 4460.6 mm2, gap 7e-15. Heads use the polygon, webs the segments. No verdict flip found on 8 arms.
"""
B = """Commit 369c29d, export /tmp/exo652/src. INTERIM, more cases follow.

## False fails
1. lite6, xarm6, xarm7 as planned (gen-v0) FAIL rule 5 only on a web of 2.999881 mm to the ribbon footprint: 0.00012 mm short, MEAS_TOL_MM 1e-6. Same as scorer-3. No test pins it (a tolerance of 1e-3 passes all 32 tests).
2. Section 52 x 7.79 FAILS (PiPER link_12): 7.79 is armgen.BAR_T, the legacy bar the 25 x 7.8 threshold cites. 24.9 x 8 FAILS; the generator's own property test accepts widths from 10 mm (tools/pair_property_test.py 71).
3. PiPER link_23 pad chord at x = 16.0 (`pad.outline_xy`, polygon only): counterbore wall 1.9, FAIL, with 3.4 from the hole. Every link's counterbore has 1.000 mm to the O13.8 centre hole by design (exo-link.md "Walls"; 11 - 3.1 - 6.9), which the checker does not measure.

## Raises instead of a verdict
4. `d['modules'][2]['joint'] = 'no_such_joint'`: KeyError, parts.py 131. `reference_pose` reads the module's joint LABEL; Model takes entry['arm_joints'][i].

## Verified right (tests to add)
- Web 2.9 mm on the free face only: Panda link_45, every centre line point moved 0.1 mm along plate -y: FAIL, 2.900 to the ribbon, 11.0 to the outline.
- Ribbon cut in two (UR5e link_23 `centre_line = []`): rule 5 PASS, rule 1 FAIL `R1 link not one connected body`.
- Sections 25 x 7.8 PASS, 24.9 x 8 FAIL.
"""
for name, title, desc, body in (
    ('childA', 'EXO-652 detail: rule 5 false passes, with reproductions',
     'Edited stored dumps that are unprintable or unmeasured and pass rule 5; for the builder.', A),
    ('childB', 'EXO-652 detail: rule 5 false fails, a crash, cases verified right',
     'Stored and edited dumps that fail rule 5 on choices the owner did not make; a label crash.', B)):
    assert '—' not in body and wc(body) <= 300, (name, wc(body))
    json.dump({"title": title, "description": desc, "body_md": body, "parent": "EXO-652"},
              open('/tmp/exo652/scratch/%s.json' % name, 'w'))
    print(name, wc(body), len(title), wc(desc))
