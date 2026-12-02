"""Mutation run for EXO-649: one mutation at a time on the scratch copy /tmp/exo649/mut,
the rule's own tests after each, the pristine file restored."""
import os, subprocess, sys, time
MUT = '/tmp/exo649/mut'
SRC = '/tmp/exo649/src'
CHECK = 'checker/rule2_matches_robot/check.py'
ISO = 'checker/rule2_matches_robot/iso9409.py'

M = [
 # (id, file, old, new, what)
 ('c01', CHECK, "AXIS_ANG_TOL_RAD = 1e-6 ", "AXIS_ANG_TOL_RAD = 1e-5 ", 'axis angle tolerance x10'),
 ('c02', CHECK, "AXIS_ANG_TOL_RAD = 1e-6 ", "AXIS_ANG_TOL_RAD = 1e-9 ", 'axis angle tolerance /1000 (valid plans at 2e-8 must fail)'),
 ('c03', CHECK, "AXIS_POS_TOL_MM = 1e-3 ", "AXIS_POS_TOL_MM = 1e-2 ", 'axis position tolerance x10'),
 ('c04', CHECK, "AXIS_POS_TOL_MM = 1e-3 ", "AXIS_POS_TOL_MM = 1e-4 ", 'axis position tolerance /10'),
 ('c05', CHECK, "FK_CHECK_POSES = 25 ", "FK_CHECK_POSES = 1 ", 'one posed sample'),
 ('c06', CHECK, "FK_TOL_FACTOR = 10.0 ", "FK_TOL_FACTOR = 1e9 ", 'posed tolerance unbounded'),
 ('c07', CHECK, "FLANGE_ON_FACE_TOL_MM = 0.1 ", "FLANGE_ON_FACE_TOL_MM = 0.5 ", 'flange on face tolerance x5'),
 ('c08', CHECK, "FACE_ALONG_TOOL_TOL_RAD = 1e-3 ", "FACE_ALONG_TOOL_TOL_RAD = 3.0 ", 'face along tool tolerance 3 rad'),
 ('c09', CHECK, "TOOL_PROBE_R_MM = 20.0 ", "TOOL_PROBE_R_MM = 2.0 ", 'tool probe radius 2 mm'),
 ('c10', CHECK, "TOOL_PROBE_MM = 20.0 ", "TOOL_PROBE_MM = 2.0 ", 'tool probe length 2 mm'),
 ('c11', CHECK, "TOOL_PROBE_OFFSET_MM = 0.1 ", "TOOL_PROBE_OFFSET_MM = 5.0 ", 'tool probe starts 5 mm off the face'),
 ('c12', CHECK, "FLANGE_PATTERN_TOL_MM = 0.1 ", "FLANGE_PATTERN_TOL_MM = 1.0 ", 'pattern tolerance x10'),
 ('c13', CHECK, "TURNING_JOINTS = ('revolute', 'continuous')", "TURNING_JOINTS = ('revolute', 'continuous', 'prismatic')", 'a prismatic joint counts as turning'),
 ('v01', CHECK, "verdict = NOT_CHECKED if reasons else PASS", "verdict = PASS", 'unjudged part gives PASS'),
 ('v02', CHECK, "if any(found.failures for found in parts.values()):", "if all(found.failures for found in parts.values()):", 'FAIL only when every part fails'),
 ('v03', CHECK, "    if diffs:\n        found.fail('R2 module is not", "    if False:\n        found.fail('R2 module is not", 'documented module never fails'),
 ('a01', CHECK, "        if m['joint'] != jn:", "        if False:", 'module on another joint not failed'),
 ('a02', CHECK, "            found.fail('R2a module not on its corpus joint', 'joint %s has no module' % jn)\n", "", 'joint without a module not failed'),
 ('a03', CHECK, "        if arm.urdf.joints[jn]['type'] not in TURNING_JOINTS:", "        if False:", 'non-turning joint not failed'),
 ('a04', CHECK, "        if row['angle_rad'] > AXIS_ANG_TOL_RAD:", "        if False:", 'home angle not judged'),
 ('a05', CHECK, "        if row['off_line_mm'] > AXIS_POS_TOL_MM:", "        if False:", 'home off-line not judged'),
 ('a06', CHECK, "        if row['axis_sign'] != int(m['axis_sign']):", "        if False:", 'declared sign not judged'),
 ('a07', CHECK, "    for m in mods[len(names):]:", "    for m in []:", 'module without a joint not failed'),
 ('a08', CHECK, "    if len(mods) == len(names):\n        posed_axes(arm, names, fk_poses, found)", "    if False:\n        posed_axes(arm, names, fk_poses, found)", 'posed axes never run'),
 ('a09', CHECK, "'angle_rad': math.acos(max(-1.0, min(1.0, abs(dot(z, ua)))))", "'angle_rad': math.acos(max(-1.0, min(1.0, dot(z, ua))))", 'home angle sign sensitive'),
 ('a10', CHECK, "'axis_sign': 1 if dot(z, ua) > 0 else -1}", "'axis_sign': 1 if dot(z, ua) < 0 else -1}", 'measured sign reversed'),
 ('a11', CHECK, "'off_line_mm': norm(sub(d, mul(ua, dot(d, ua)))), 'slide_mm'", "'off_line_mm': norm(d), 'slide_mm'", 'slide along the axis not free'),
 ('a12', CHECK, "    if worst_a > AXIS_ANG_TOL_RAD * FK_TOL_FACTOR or worst_p > AXIS_POS_TOL_MM * FK_TOL_FACTOR:", "    if worst_a > AXIS_ANG_TOL_RAD * FK_TOL_FACTOR and worst_p > AXIS_POS_TOL_MM * FK_TOL_FACTOR:", 'posed: or -> and'),
 ('a13', CHECK, "    if worst_a > AXIS_ANG_TOL_RAD * FK_TOL_FACTOR or worst_p > AXIS_POS_TOL_MM * FK_TOL_FACTOR:", "    if False:", 'posed axes never fail'),
 ('a14', CHECK, "            worst_a = max(worst_a, math.acos(max(-1.0, min(1.0, dot(a, ua)))))", "            worst_a = max(worst_a, 0.0)", 'posed angle not measured'),
 ('a15', CHECK, "        Ts, qd = arm.model.body_T(q), dict(zip(names, q))", "        Ts, qd = arm.model.body_T([0.0] * len(q)), dict(zip(names, [0.0] * len(q)))", 'posed check done at home only'),
 ('z01', CHECK, "        if problem:\n            code, text, numbers = problem\n            found.fail(", "        if problem:\n            code, text, numbers = problem\n            (lambda *a, **k: None)(", '2b problems not failed'),
 ('z02', CHECK, "    if not st['engaged']:", "    if False:", 'a stop that does not engage counts'),
 ('z03', CHECK, "    if st['contacts_deg'] is None:\n        return None, ('R2b stop has no contact angle', 'its stop blocks overlap at every '\n                      'reference angle: no URDF angle where they meet', {})\n    return 'the stop contact of %s at %+.3f deg' % (st['carrier'], st['contacts_deg'][0]), None", "    return 'the stop contact of %s' % (st['carrier'],), None", 'a stop without a contact angle counts'),
 ('z04', CHECK, "    if part is None or part.get('status') != 'planned':", "    if part is None:", 'a notch on a refused part counts'),
 ('z05', CHECK, "    if not notch:\n        return None, ('R2b no zero reference', 'no stop on its rotor and no index notch on %s'\n                      % part['name'], {})", "    if not notch:\n        notch = {}", 'no notch needed'),
 ('z06', CHECK, "    if st['stop_block'] is None:\n        return index_notch(arm, i)", "    if st['stop_block'] is None:\n        return 'nothing', None", 'a joint without a stop needs nothing'),
 ('z07', CHECK, "    if st['stop_block'] is None:\n        return index_notch(arm, i)", "    if st['stop_block'] is None or arm.model.parts:\n        return index_notch(arm, i)" , 'a stop never counts, only a notch'),
 ('g01', CHECK, "    face_holds_flange(face, flange, found)\n", "", 'position of the face not judged'),
 ('g02', CHECK, "        tool_side_free(arm, flange, tool, found)\n", "", 'tool side not judged'),
 ('g03', CHECK, "        flange_pattern_drilled(arm, face, flange, tool, found)\n", "", 'flange pattern not judged'),
 ('g04', CHECK, "    elif E.get('status') != 'planned':", "    elif False:", 'refused end link not failed here'),
 ('g05', CHECK, "    elif model.end_link is None or model.end_attach != model.n - 1:", "    elif model.end_link is None:", 'end link on another rotor accepted'),
 ('g06', CHECK, "    elif not (E.get('mount') or {}).get('pieces_xy'):", "    elif False:", 'no mount block not failed'),
 ('g07', CHECK, "    if abs(off) > FLANGE_ON_FACE_TOL_MM:", "    if off < -FLANGE_ON_FACE_TOL_MM:", 'flange above the face accepted'),
 ('g08', CHECK, "    if abs(off) > FLANGE_ON_FACE_TOL_MM:", "    if off > FLANGE_ON_FACE_TOL_MM:", 'flange below the face (inside the block) accepted'),
 ('g09', CHECK, "    if not face.contains(x, y):", "    if False:", 'flange outside the outline accepted'),
 ('g10', CHECK, "        self.z = max(mount['z'])", "        self.z = min(mount['z'])", 'face taken as the bottom of the block'),
 ('g11', CHECK, "        self.outlines = [ring] if len(ring) >= 3 else [", "        self.outlines = [ring] if False else [", 'containment on pieces instead of the ring'),
 ('g12', CHECK, "    if tool is None:\n        found.cannot_judge(", "    if tool is None:\n        (lambda *a, **k: None)(", 'unreadable tool direction silently skipped'),
 ('g13', CHECK, "    if ang > FACE_ALONG_TOOL_TOL_RAD:", "    if False:", 'face orientation never fails'),
 ('g14', CHECK, "    if ang > FACE_ALONG_TOOL_TOL_RAD:", "    if ang > math.pi / 2.0:", 'face fails only when turned back (no askew)'),
 ('g15', CHECK, "    if hits:\n        found.fail('R2c tool side not free'", "    if False:\n        found.fail('R2c tool side not free'", 'tool side never fails'),
 ('g16', CHECK, "    if not holes and not pin:", "    if not holes or not pin:", 'holes without a pin (or a pin alone) treated as blank'),
 ('g17', CHECK, "    if pat is None:\n        found.cannot_judge(", "    if pat is None:\n        (lambda *a, **k: None)(", 'unknown pattern silently skipped'),
 ('g18', CHECK, "    if len(holes) != pat['n'] or worst is None or worst > FLANGE_PATTERN_TOL_MM:", "    if worst is None or worst > FLANGE_PATTERN_TOL_MM:", 'hole count not judged'),
 ('g19', CHECK, "    if len(holes) != pat['n'] or worst is None or worst > FLANGE_PATTERN_TOL_MM:", "    if len(holes) != pat['n'] or worst is None:", 'hole places not judged'),
 ('g20', CHECK, "    if pin_off is None or pin_off > FLANGE_PATTERN_TOL_MM:", "    if pin_off is not None and pin_off > FLANGE_PATTERN_TOL_MM:", 'missing pin accepted'),
 ('g21', CHECK, "    if pin_off is None or pin_off > FLANGE_PATTERN_TOL_MM:", "    if pin_off is None:", 'pin place not judged'),
 ('g22', CHECK, "    want_holes, want_pin = iso9409.places(pat, (x, y), math.degrees(math.atan2(ref[1], ref[0])))", "    want_holes, want_pin = iso9409.places(pat, (x, y), 0.0)", 'clocking taken as the module x axis, the flange frame not read'),
 ('g23', CHECK, "    want_holes, want_pin = iso9409.places(pat, (x, y), math.degrees(math.atan2(ref[1], ref[0])))", "    want_holes, want_pin = iso9409.places(pat, (0.0, 0.0), math.degrees(math.atan2(ref[1], ref[0])))", 'pattern centred on the module axis, not on the flange'),
 ('g24', CHECK, "    link = flange_link(arm.urdf, arm.entry)\n", "    link = arm.entry['tip_link']\n", 'flange taken as the tip link'),
 ('g25', CHECK, "    if not text:\n        found.information['flange_holes']", "    if True:\n        found.information['flange_holes']", 'drilled pattern never judged (information)'),
 ('g26', CHECK, "    if not E:\n        found.fail('R2c no end link'", "    if not E and not arm.dump.get('end_mount'):\n        found.fail('R2c no end link'", 'a declared end_mount frame stands in for the end link'),
 ('g27', CHECK, "TOOL_PROBE_OFFSET_MM + TOOL_PROBE_MM), frame_along(tool), flange.origin,", "TOOL_PROBE_OFFSET_MM + TOOL_PROBE_MM), frame_along(mul(tool, -1.0)), flange.origin,", 'tool probe points into the arm'),
 ('i01', ISO, "    holes = [at(ref_deg + 180.0 / n + 360.0 * k / n) for k in range(n)]", "    holes = [at(ref_deg + 360.0 * k / n) for k in range(n)]", 'holes on the pin radius instead of half a spacing off'),
 ('i02', ISO, "    return col(R, (k_tool + 1) % 3)", "    return col(R, (k_tool + 2) % 3)", 'reference axis the other transverse axis'),
 ('i03', ISO, "    if m.group(2):\n        n, thread = int(m.group(2)), 'M%s' % m.group(3)", "    if False:\n        n, thread = int(m.group(2)), 'M%s' % m.group(3)", 'hole count of the designation not read'),
 ('i04', ISO, "ISO9409_1_SIZES = {50.0: (4, 'M6', 6.0)}", "ISO9409_1_SIZES = {50.0: (4, 'M6', 6.0), 31.5: (4, 'M5', 5.0)}", 'a second size known'),
 ('i05', ISO, "    r = pat['pcd'] / 2.0\n", "    r = pat['pcd'] / 2.0 + 0.5\n", 'pitch circle 1 mm too wide'),
 ('i06', ISO, "    return holes, at(ref_deg)", "    return holes, at(ref_deg + 180.0)", 'pin on the opposite side'),
]

def run_tests():
    p = subprocess.run([sys.executable, '-I', '-B', '-m', 'unittest', 'discover', '-s', 'checker/rule2_matches_robot', '-t', '.'],
                       cwd=MUT, capture_output=True, text=True, env=dict(os.environ, PYTHONDONTWRITEBYTECODE='1'))
    tail = p.stderr.strip().splitlines()
    failed = [l.split(' ')[1] for l in tail if l.startswith('FAIL: ') or l.startswith('ERROR: ')]
    return p.returncode, failed, tail[-1] if tail else ''

only = sys.argv[1:]
results = []
for mid, f, old, new, what in M:
    if only and mid not in only:
        continue
    pristine = open(os.path.join(SRC, f)).read()
    if pristine.count(old) != 1:
        print('%s SKIP: pattern occurs %d times' % (mid, pristine.count(old)), flush=True)
        continue
    open(os.path.join(MUT, f), 'w').write(pristine.replace(old, new))
    try:
        rc, failed, last = run_tests()
    finally:
        open(os.path.join(MUT, f), 'w').write(pristine)
    status = 'caught' if rc != 0 else 'SURVIVED'
    results.append((mid, status))
    print('%s %-8s %s | %s' % (mid, status, what, (', '.join(sorted(set(failed)))[:200] if failed else last)), flush=True)
n = len(results); c = sum(1 for _, s in results if s == 'caught')
print('caught %d of %d; survivors: %s' % (c, n, ' '.join(m for m, s in results if s != 'caught')))
