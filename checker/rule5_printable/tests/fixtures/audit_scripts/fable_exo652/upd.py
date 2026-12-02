import json, subprocess, sys
def wc(s): return len(s.split())
A = """Commit 369c29d. `d` = stored_dump(...); result = check(arm_of(d, key)).

1. **End link ring read from `mount.outline_xy`; the solid is `mount.pieces_xy`; never compared** (rings.py 99-110, 128-129; common/model.py 310-314). Base gen-v2 YAM (FAIL 1.900):
   a. `del d['end_link']['mount']['outline_xy']`: PASS, ring_min end_A6 7.4. dump.schema_problems asks only for pieces_xy and z.
   b. outline_xy slots 3.5 to 3.7 and 7.5 to 7.3, pieces untouched: PASS 2.1. test_R5_25's helper `yam_v2_channelled` builds exactly this.
   c. outline 3.7, piece walls 3.2 from the screw axis: PASS 2.1; the solid leaves 1.6.
   Should: FAIL. Fix: measure the ring on the pieces, or compare both in `outlines()`.
2. **A flange hole with no bound is dropped** (rings.py 135): outline_xy deleted, `mount.holes = [{x: 40, y: 0, r: 2}]`: no mount face ring.
3. **A dowel pin concentric with a flange hole passes** (rings.py 134, `c2 != c` compares positions). Real gen-v3 YAM dump, four r 2.0 holes on a 31.5 circle, pin on hole 1's centre: PASS; 0.5 mm off: FAIL -3.0.
4. **Plate 1.0 mm thick passes rules 1 and 5**: PiPER `link(d, 'link_12')['plate']['z'] = [-25.5, -24.5]`; also link_45, also 2.9 mm. CHECKLIST R5-28 says rule 1 catches it: only on link_23.
5. **No wall rule besides the web**: PiPER link_23 stop block 0.4 deg wide (0.14 mm at r 20), or r 25 to 26: PASS.
6. **No printed part is a PASS**: every link refused: PASS, empty numbers. Should be NOT CHECKED.
7. **`Outline.gap` samples segment ends and middles only** (outline.py 50-53): YAM link_12 polygon replaced by the 14 points p0 and middle of its 7 segments: area 4005.6 against 4460.6 mm2, gap 7e-15. No verdict flip found on 8 arms.
8. **An arc's `r` field is believed** (bends.py 33): YAM link_45 `r` 31 to 40, points unchanged: bend_r 40, wall 14.
"""
B = """Commit 369c29d.

## Fails on a choice the owner did not make
1. lite6, xarm6, xarm7 as planned (gen-v0) FAIL rule 5 only on a web of 2.999881 mm to the ribbon footprint: 0.00012 mm short, MEAS_TOL_MM 1e-6. Same as scorer-3; no test pins it.
2. FANUC LR Mate and Unitree Z1 as planned FAIL rule 5 only on a head covered by a part of ANOTHER body (link_34's rotor screw under link_45; link_45's insert screw under link_23.ribbon). Both are free 20 deg off the reference pose: a collision, rule 4's by criteria v1.
3. Section 52 x 7.79 FAILS (PiPER link_12): 7.79 is armgen.BAR_T, the bar the threshold cites. 24.9 x 8 FAILS; the generator's property test accepts widths from 10 mm (tools/pair_property_test.py 71).
4. PiPER link_23 pad chord at x = 16.0 (`pad.outline_xy`): counterbore wall 1.9, FAIL, with 3.4 from the hole. Every counterbore has 1.000 mm to the O13.8 centre hole by design (exo-link.md "Walls"), not measured.

## Raises instead of a verdict
5. `d['modules'][2]['joint'] = 'no_such_joint'`: KeyError, parts.py 131. `reference_pose` reads the module's joint LABEL; Model takes entry['arm_joints'][i]. Seven stored arms have a reference angle off 0 (Jaco2 47.5 deg).

## Verified right (tests to add)
- Web 2.9 on the free face only: Panda link_45, centre line moved 0.1 mm along plate -y: FAIL, 2.900 to the ribbon, 11.0 to the outline.
- UR5e link_23 `centre_line = []` (two pieces): rule 5 PASS, rule 1 FAIL `R1 link not one connected body`.
- PiPER link_23 `stop_block.r_in = 13`: FAIL 0.400, own stop block.
- gen-v2 YAM link_A23 first arc scaled to r 14: FAIL `R5 bend radius`, wall 10.
- gen-v2 YAM slots 2.9 from the axis: four heads FAIL.
"""
for iid, body in (('EXO-683', B),):
    assert '—' not in body and wc(body) <= 300, (iid, wc(body))
    cur = subprocess.run(['/Users/esteban/.knuth/bin/knuth-issues', 'get', iid], capture_output=True, text=True, cwd='/Users/esteban/repos/exo').stdout
    open('/tmp/exo652/scratch/%s.cur.json' % iid, 'w').write(cur)
    json.dump({'body_md': body}, open('/tmp/exo652/scratch/%s.chg.json' % iid, 'w'))
    out = subprocess.run(['/Users/esteban/.knuth/bin/knuth-issues', 'update', iid, '@/tmp/exo652/scratch/%s.chg.json' % iid, '--expected', '@/tmp/exo652/scratch/%s.cur.json' % iid],
                         capture_output=True, text=True, cwd='/Users/esteban/repos/exo').stdout
    print(iid, wc(body), out[:60])
