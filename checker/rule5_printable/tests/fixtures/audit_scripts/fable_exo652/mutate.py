"""Apply one textual mutation to the scratch copy, run rule 5's tests (failfast), restore.
usage: mutate.py <id> ; mutations listed in MUT below. Scratch only (/tmp/exo652/mut)."""
import os, subprocess, sys, time, shutil
ROOT = '/tmp/exo652/mut'
R5 = os.path.join(ROOT, 'checker', 'rule5_printable')
ORIG = '/tmp/exo652/src/checker/rule5_printable'
MUT = {
 # id: (file, old, new, what)
 'T01': ('check.py', "WEB_MIN_MM = 3.0 ", "WEB_MIN_MM = 2.9 ", 'WEB_MIN_MM 3.0 -> 2.9'),
 'T02': ('check.py', "WEB_MIN_MM = 3.0 ", "WEB_MIN_MM = 3.0002 ", 'WEB_MIN_MM 3.0 -> 3.0002'),
 'T03': ('check.py', "RING_MIN_MM = 2.0 ", "RING_MIN_MM = 1.85 ", 'RING_MIN_MM 2.0 -> 1.85'),
 'T04': ('check.py', "RING_MIN_MM = 2.0 ", "RING_MIN_MM = 2.2 ", 'RING_MIN_MM 2.0 -> 2.2'),
 'T05': ('check.py', "BEND_R_MIN_MM = 15.0 ", "BEND_R_MIN_MM = 10.0 ", 'BEND_R_MIN_MM 15 -> 10'),
 'T06': ('check.py', "BEND_R_MIN_MM = 15.0 ", "BEND_R_MIN_MM = 16.0 ", 'BEND_R_MIN_MM 15 -> 16'),
 'T07': ('check.py', "BEND_WALL_MIN_MM = 5.0 ", "BEND_WALL_MIN_MM = 4.5 ", 'BEND_WALL_MIN_MM 5 -> 4.5'),
 'T08': ('check.py', "BEND_WALL_MIN_MM = 5.0 ", "BEND_WALL_MIN_MM = 5.5 ", 'BEND_WALL_MIN_MM 5 -> 5.5'),
 'T09': ('check.py', "BEND_TURN_MAX_DEG = 135.0 ", "BEND_TURN_MAX_DEG = 100.0 ", 'BEND_TURN_MAX_DEG 135 -> 100'),
 'T10': ('check.py', "BEND_TURN_MAX_DEG = 135.0 ", "BEND_TURN_MAX_DEG = 160.0 ", 'BEND_TURN_MAX_DEG 135 -> 160'),
 'T11': ('check.py', "SECTION_MIN_W_MM = 25.0 ", "SECTION_MIN_W_MM = 10.0 ", 'SECTION_MIN_W_MM 25 -> 10'),
 'T12': ('check.py', "SECTION_MIN_T_MM = 7.8 ", "SECTION_MIN_T_MM = 3.0 ", 'SECTION_MIN_T_MM 7.8 -> 3.0'),
 'T13': ('check.py', "INSERT_HEAD_CLEAR = 0.25 ", "INSERT_HEAD_CLEAR = 0.0 ", 'INSERT_HEAD_CLEAR 0.25 -> 0'),
 'T14': ('check.py', "MEAS_TOL_MM = 1e-6 ", "MEAS_TOL_MM = 1e-3 ", 'MEAS_TOL_MM 1e-6 -> 1e-3 (xArm6 2.999881 would pass)'),
 'T15': ('check.py', "OUTLINE_AGREE_TOL_MM = 0.05 ", "OUTLINE_AGREE_TOL_MM = 1.0 ", 'OUTLINE_AGREE_TOL_MM 0.05 -> 1.0'),
 'T16': ('check.py', "FLUSH_TOL_MM = 0.01 ", "FLUSH_TOL_MM = 0.5 ", 'FLUSH_TOL_MM 0.01 -> 0.5'),
 # check.py logic
 'L01': ('check.py', "if under(b['r_mm'], BEND_R_MIN_MM) or under(b['inside_wall_mm'], BEND_WALL_MIN_MM):",
         "if under(b['inside_wall_mm'], BEND_WALL_MIN_MM):", 'bends: the centre line radius test deleted'),
 'L02': ('check.py', "if under(w, SECTION_MIN_W_MM) or under(t, SECTION_MIN_T_MM):", "if under(w, SECTION_MIN_W_MM) and under(t, SECTION_MIN_T_MM):", 'section: or -> and'),
 'L03': ('check.py', "    if reasons:\n        return RuleResult(RULE, TITLE, FAIL, reasons, numbers, not_checked, information)\n    if unplaced:\n        return RuleResult(RULE, TITLE, NOT_CHECKED, unplaced, numbers, not_checked, information)\n",
         "    if unplaced:\n        return RuleResult(RULE, TITLE, NOT_CHECKED, unplaced, numbers, not_checked, information)\n    if reasons:\n        return RuleResult(RULE, TITLE, FAIL, reasons, numbers, not_checked, information)\n", 'check: NOT CHECKED takes precedence over FAIL'),
 'L04': ('check.py', "least = min(v for w in webs.values() for v in w.values() if v is not None)", "least = min(w['to_outline'] for w in webs.values())", 'web: the ribbon footprint ignored'),
 'L05': ('check.py', "               if gap is not None and gap > OUTLINE_AGREE_TOL_MM]", "               if gap is not None and gap > OUTLINE_AGREE_TOL_MM and what == 'plate']", 'outlines: the pad outline not compared'),
 'L06': ('check.py', "    bad = [r for r in rings if under(r['ring_mm'], RING_MIN_MM)]", "    bad = [r for r in rings if under(r['ring_mm'], RING_MIN_MM) and r['face'] != 'pad rotor side']", 'screw_rings: rotor side rings never fail'),
 'L07': ('check.py', "    bad = [r for r in rings if under(r['ring_mm'], RING_MIN_MM)]", "    bad = [r for r in rings if under(r['ring_mm'], RING_MIN_MM) and r['face'] != 'plate mating face']", 'screw_rings: mating face insert rings never fail'),
 # parts.py
 'P01': ('parts.py', "FACES = (('free', min), ('mating', max))", "FACES = (('free', min),)", 'the mating face not measured'),
 'P02': ('parts.py', "FACES = (('free', min), ('mating', max))", "FACES = (('mating', max),)", 'the free face not measured'),
 'P03': ('parts.py', "    return model.body_T([math.radians(sweep_interval(model.urdf.joints[m['joint']])[2])\n                         for m in model.mods])", "    return model.body_T([0.0 for m in model.mods])", 'reference pose: every joint at 0'),
 'P04': ('parts.py', "        if outline is not None:\n            return outline.signed_distance(c)\n", "", 'pad_edge_distance: the chord outline ignored (rim only)'),
 # rings.py
 'R01': ('rings.py', "                      ('actuator opening', rect_dist(in_module, *opening_rect()) - hr)]", "                      ]", 'insert rings: the actuator opening bound deleted'),
 'R02': ('rings.py', "            bounds = [('plate outline', plate.outline.signed_distance(c) - hr),", "            bounds = [('plate outline', 99.0),", 'insert rings: the plate outline bound deleted'),
 'R03': ('rings.py', "        if rising:\n            outer.append(('ribbon leaving the pad face', distance_to(c, rising) - hr))\n", "", 'rotor rings: the ribbon leaving the pad face deleted'),
 'R04': ('rings.py', "        if stop:\n            side.append(('own stop block', sector_distance(c, stop) - hr))\n", "", 'rotor rings: the own stop block bound deleted'),
 'R05': ('rings.py', "        side = [('pad rim', part.pad_edge_distance(c) - hr)]", "        side = [('pad rim', 99.0)]", 'rotor rings: the rotor side rim bound deleted'),
 'R06': ('rings.py', "        outer += [('counterbore at %.0f deg' % a2, d - 2 * cr) for a2, d in others]\n", "", 'rotor rings: counterbore to counterbore deleted'),
 'R07': ('rings.py', "            bounds += [('insert at %.0f deg' % a2, math.hypot(c2[0] - c[0], c2[1] - c[1]) - 2 * hr)\n                       for a2, c2, _m in holes if a2 != a]\n", "", 'insert rings: insert to insert deleted'),
 'R08': ('rings.py', "    if abs(off) <= sb['half_deg']:\n        return max(0.0, sb['r_in'] - r, r - sb['r_out'])\n", "", 'sector_distance: the radial branch deleted (edges only)'),
 'R09': ('rings.py', "            outer.append(('mount block', -block.signed_distance(c) - hr))", "            outer.append(('mount block', -block.signed_distance(c) - cr))", 'rotor rings: mount block measured from the counterbore'),
 # screw_heads.py
 'S01': ('screw_heads.py', "        under += _touching(part, above, pose, everything - own_ribbon)\n", "", 'heads: the own ribbon above the pad face not tested'),
 'S02': ('screw_heads.py', "    seats = part.proxy_names('pad', 'top', 'rotor_heads')\n    own_ribbon = part.proxy_names('ribbon')\n    out = []\n    top = ROTOR['seat_z'] + M3_HEAD_H", "    seats = part.proxy_names('pad', 'top', 'rotor_heads', 'insert_heads', 'link_stop')\n    own_ribbon = part.proxy_names('ribbon')\n    out = []\n    top = ROTOR['seat_z'] + M3_HEAD_H", 'heads: own insert heads and own stop exempt from rotor heads'),
 'S03': ('screw_heads.py', "            head = _cylinder(part.plate.module_frame, c, M3_HEAD_R + insert_clear_mm,\n                             free - M3_HEAD_H, free - flush_mm)", "            head = _cylinder(part.plate.module_frame, c, M3_HEAD_R + insert_clear_mm,\n                             free - 0.5, free - flush_mm)", 'heads: only the top 0.5 mm of an insert head tested'),
 'S04': ('screw_heads.py', "        own = part.proxy_names('plate', 'insert_heads')\n        for screw, c in insert_screws(part):\n            head = _cylinder(part.plate.module_frame, c, M3_HEAD_R + insert_clear_mm,", "        own = part.proxy_names('plate', 'insert_heads', 'pad', 'top', 'link_stop', 'rotor_heads')\n        for screw, c in insert_screws(part):\n            head = _cylinder(part.plate.module_frame, c, M3_HEAD_R + insert_clear_mm,", 'heads: the own pad side exempt from insert heads'),
 'S05': ('screw_heads.py', "        head = _cylinder(part.pad_frame, c, ROTOR['cbore_r'], ROTOR['seat_z'], top)", "        head = _cylinder(part.pad_frame, c, M3_HEAD_R, ROTOR['seat_z'], top)", 'heads: rotor head r 3.1 -> 2.75'),
 'S06': ('screw_heads.py', "    return [('insert M3 %.0f deg' % a, _at(part.plate.module_frame, INSERTS['radius'], a))\n            for a in INSERTS['angles_deg']]", "    return [('insert M3 %.0f deg' % a, _at(part.plate.module_frame, INSERTS['radius'], a))\n            for a in INSERTS['angles_deg'][:1]]", 'heads: only the first insert screw tested'),
 # outline.py / web.py / bends.py
 'O01': ('outline.py', "        for sg in self.segments:\n            for q in (sg['p0'], segment_middle(sg), sg['p1']):\n                worst = max(worst, poly_boundary_dist(tuple(q), self.polygon))\n", "", 'gap: segments to polygon direction deleted'),
 'O02': ('outline.py', "        worst = max(min(seg2d_dist(v, sg) for sg in self.segments) for v in self.polygon)", "        worst = 0.0", 'gap: polygon to segments direction deleted'),
 'O03': ('outline.py', "        if self.segments:\n            return winding_number(p, self.segments) != 0\n", "", 'contains: inside test on the polygon (scorer-3)'),
 'W01': ('web.py', "    return least if all(outline.contains(p) for p in pts) else -least", "    return least", 'web: an opening outside the outline not made negative'),
 'W02': ('web.py', "    return -least if inside else least", "    return least", 'web: a footprint inside the opening not made negative'),
 'B01': ('bends.py', "        reach = T / 2.0 * abs(dot(e1, n)) + W / 2.0 * abs(dot(e1, w))", "        reach = W / 2.0 * abs(dot(e1, w))", 'bends: the thickness term of the reach deleted'),
 'B02': ('bends.py', "        n = frames[k][0]", "        n = tuple(sg['n0'])", 'bends: the planner\'s n0 label instead of the transported section'),
 'F01': ('footprint.py', "        if abs(dot(sub(p, origin), normal) - z) > math.hypot(W, T):", "        if abs(dot(sub(p, origin), normal) - z) > T / 2.0:", 'footprint: only sections within T/2 of the face are cut'),
}

for _k, _name in enumerate(('outlines(part)', 'web(part, faces)', 'screw_rings(part, faces)', 'section(part)', 'bends(part)', 'screw_heads(part, pose)'), 1):
    MUT['K%d' % _k] = ('check.py', 'def %s:\n' % _name, 'def %s:\n    return Finding()\n' % _name, 'sub-check %s knocked out' % _name.split('(')[0])
MUT['K7'] = ('check.py', "    for part in placed:\n        details[part.name] = {}", "    for part in placed[:1]:\n        details[part.name] = {}", 'check: only the first part goes through the sub-checks')
MUT['K8'] = ('check.py', "    placed = [p for p in parts if p.not_placed is None]", "    placed = [p for p in parts if p.not_placed is None and not p.is_end_link]", 'check: the end link is not judged')

def run(mid):
    f, old, new, what = MUT[mid]
    path = os.path.join(R5, f)
    src = open(os.path.join(ORIG, f)).read()
    if src.count(old) != 1:
        return mid, what, 'NOT APPLIED (%d matches)' % src.count(old), 0.0
    open(path, 'w').write(src.replace(old, new))
    t0 = time.time()
    try:
        p = subprocess.run([sys.executable, '-I', '-m', 'unittest', 'discover', '-f', '-s', 'checker/rule5_printable', '-t', '.'],
                           cwd=ROOT, capture_output=True, text=True, env=dict(os.environ, PYTHONDONTWRITEBYTECODE='1'), timeout=400)
        tail = p.stderr.strip().splitlines()
        if p.returncode == 0:
            out = 'SURVIVED'
        else:
            who = [l for l in tail if l.startswith(('FAIL:', 'ERROR:'))]
            out = 'caught by ' + (who[0].split()[1] if who else '?') + (' (ERROR)' if who and who[0].startswith('ERROR') else '')
    finally:
        shutil.copyfile(os.path.join(ORIG, f), path)
    return mid, what, out, time.time() - t0
if __name__ == '__main__':
    for mid in sys.argv[1:]:
        r = run(mid)
        print('%s | %s | %s | %.0f s' % r, flush=True)
