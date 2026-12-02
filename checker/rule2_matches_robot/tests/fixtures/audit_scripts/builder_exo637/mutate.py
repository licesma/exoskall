"""Mutation run for EXO-637's fix round: one mutation at a time on a private copy
(/tmp/exo637_mut), the rule's own tests after each, the file restored."""
import os, subprocess, sys
ROOT = '/tmp/exo637_mut'
D = 'checker/rule2_matches_robot/'
A, Z, G, I, C = D + 'axes.py', D + 'encoder_zero.py', D + 'gripper_mount.py', D + 'iso9409.py', D + 'check.py'
OFF = '(lambda *a, **k: None)('
M = [
 ('a01', A, 'AXIS_ANG_TOL_RAD = 1e-6 ', 'AXIS_ANG_TOL_RAD = 1e-5 ', 'home angle tolerance x10'),
 ('a02', A, 'AXIS_ANG_TOL_RAD = 1e-6 ', 'AXIS_ANG_TOL_RAD = 1e-4 ', 'home angle tolerance x100'),
 ('a03', A, 'AXIS_POS_TOL_MM = 1e-3 ', 'AXIS_POS_TOL_MM = 1e-2 ', 'home offset tolerance x10'),
 ('a04', A, 'AXIS_POS_TOL_MM = 1e-3 ', 'AXIS_POS_TOL_MM = 1e-4 ', 'home offset tolerance /10'),
 ('a05', A, 'FK_CHECK_POSES = 25 ', 'FK_CHECK_POSES = 1 ', 'one posed sample'),
 ('a06', A, 'FK_TOL_FACTOR = 10.0 ', 'FK_TOL_FACTOR = 1e9 ', 'posed tolerance unbounded'),
 ('a07', A, 'q = [math.radians(v) for v in qdeg]', 'q = [0.0 for v in qdeg]', 'posed at home only'),
 ('a08', A, "found.fail('R2a joint without a module'", OFF + "'R2a joint without a module'", 'missing module not failed'),
 ('a09', A, "found.fail('R2a module without a corpus joint'", OFF + "'x'", 'extra module not failed'),
 ('a10', A, "found.fail('R2a module names another joint'", OFF + "'x'", 'label not judged'),
 ('a11', A, "found.fail('R2a URDF joint does not turn'", OFF + "'x'", 'sliding joint not failed'),
 ('a12', A, 'bad = frame_problem(m)', 'bad = None', 'frames not validated'),
 ('a13', A, "found.fail('R2a axis not parallel to the URDF axis'", OFF + "'x'", 'home angle not judged'),
 ('a14', A, "found.fail('R2a axis off the URDF axis line'", OFF + "'x'", 'home offset not judged'),
 ('a15', A, "found.fail('R2a axis sign against the frame'", OFF + "'x'", 'declared sign not judged'),
 ('a16', A, 'off_line_mm=off_line(d, ua)', 'off_line_mm=off_line(d, (0.0, 0.0, 0.0))', 'slide not free'),
 ('a17', A, 'if worst_a > AXIS_ANG_TOL_RAD * FK_TOL_FACTOR or worst_p', 'if worst_a > AXIS_ANG_TOL_RAD * FK_TOL_FACTOR and worst_p', 'posed or to and'),
 ('a18', A, "found.fail('R2a posed axes leave the robot", OFF + "'x", 'posed never fails'),
 ('z01', Z, 'if state == HELD:', 'if state in (HELD, NOT_ENGAGED):', 'a stop that misses counts'),
 ('z02', Z, 'if state == HELD:', 'if state in (HELD, DETACHED):', 'a floating stop counts'),
 ('z03', Z, 'if state == HELD:', 'if state in (HELD, NOT_SOLID):', 'a flat stop counts'),
 ('z05', Z, "if part.get('status') != 'planned' or placement != 'frame_a':", 'if False:', 'notch on a refused part'),
 ('z06', Z, "bad = notch_problem(part['index'])", 'bad = None', 'any index record is a notch'),
 ('z07', Z, 'if not isinstance(kind, str) or INDEX_FEATURE not in kind:', 'if False:', 'notch kind not read'),
 ('z08', Z, "if finite(index.get('angle_deg')) is None:", 'if False:', 'notch angle not read'),
 ('z09', Z, 'ref, notch_problem = notch_reference(arm, i)', "ref, notch_problem = None, 'off'", 'notch never consulted'),
 ('z10', Z, 'ref, notch_problem = notch_reference(arm, i)', "ref, notch_problem = notch_reference(arm, i) if row['stop_block'] is None else (None, 'x')", 'notch only without a stop'),
 ('z11', Z, "names, rows = list(arm.entry['arm_joints']), arm.stops()", "rows = arm.stops(); names = [r['joint'] for r in rows]", '2b per module, not per joint'),
 ('z12', Z, 'judge = found.cannot_judge if code in UNJUDGED else found.fail', 'judge = found.cannot_judge', '2b failures only unjudged'),
 ('g01', G, "found.fail('R2c no end link'", OFF + "'x'", 'no end link not failed'),
 ('g02', G, "found.fail('R2c end link refused'", OFF + "'x'", 'refused not failed'),
 ('g03', G, 'elif model.end_link is not E or model.end_attach != last:', 'elif model.end_link is not E:', 'end link on another rotor'),
 ('g04', G, 'if body.missing or loose:', 'if False:', 'attachment not judged'),
 ('g05', G, 'if body.missing or loose:', 'if body.missing:', 'loose mount pieces accepted'),
 ('g06', G, "    if hit:\n        found.fail('R2c mount runs", "    if False:\n        found.fail('R2c mount runs", 'block through its module'),
 ('g07', G, 'FLANGE_ON_FACE_TOL_MM = 0.1 ', 'FLANGE_ON_FACE_TOL_MM = 0.5 ', 'face tolerance x5'),
 ('g08', G, 'if abs(off) > FLANGE_ON_FACE_TOL_MM:', 'if off > FLANGE_ON_FACE_TOL_MM:', 'flange below the face accepted'),
 ('g09', G, 'if abs(off) > FLANGE_ON_FACE_TOL_MM:', 'if off < -FLANGE_ON_FACE_TOL_MM:', 'flange above the face accepted'),
 ('g10', G, 'if not face.surrounds(x, y):', 'if False:', 'material extent not judged'),
 ('g11', G, 'return point_in_poly((x, y), convex_hull([p for pc in self.pieces for p in pc]))', "return point_in_poly((x, y), [tuple(p) for p in self.mount.get('outline_xy') or []] or convex_hull([p for pc in self.pieces for p in pc]))", 'declared outline instead of pieces'),
 ('g12', G, "self.z = max(float(v) for v in self.mount['z'])", "self.z = min(float(v) for v in self.mount['z'])", 'face at the bottom of the block'),
 ('g13', G, 'FACE_ALONG_FLANGE_TOL_RAD = 1e-3', 'FACE_ALONG_FLANGE_TOL_RAD = 1.0', 'orientation tolerance 1 rad'),
 ('g14', G, 'ang = line_angle(face.normal, flange.normal, signed=True)', 'ang = line_angle(face.normal, face.normal)', 'device supplies its own normal'),
 ('g15', G, "found.cannot_judge('R2c flange outward sense unknown'", OFF + "'x'", 'unreadable sense silently skipped'),
 ('g16', G, 'TOOL_PROBE_R_MM = 20.0 ', 'TOOL_PROBE_R_MM = 2.0 ', 'probe 2 mm wide'),
 ('g17', G, 'TOOL_PROBE_MM = 20.0 ', 'TOOL_PROBE_MM = 2.0 ', 'probe 2 mm long'),
 ('g18', G, 'TOOL_PROBE_OFFSET_MM = 0.1 ', 'TOOL_PROBE_OFFSET_MM = 5.0 ', 'probe from 5 mm out'),
 ('g19', G, 'hits = envelope_hits(arm.model, probe, IDENTITY, skip=set(), Ts=home)', 'hits = []', 'tool side not judged'),
 ('g20', G, 'FLANGE_PATTERN_TOL_MM = 0.1 ', 'FLANGE_PATTERN_TOL_MM = 1.0 ', 'pattern tolerance x10'),
 ('g21', G, "if len(holes) != pat['n'] or", 'if False or', 'hole count not judged'),
 ('g22', G, '    if air:\n', '    if False:\n', 'bores in air accepted'),
 ('g23', G, "found.fail('R2c flange pattern not drilled'", OFF + "'x'", 'blank face accepted'),
 ('g24', G, "x, y, _z = face.local(flange.origin)\n    ref = mtv", "x, y = 0.0, 0.0\n    ref = mtv", 'pattern centred on the axis'),
 ('g25', G, 'and boundary_dist((x, y), self.boundary) >= r)', 'and boundary_dist((x, y), self.boundary) >= 0.0)', 'hole radius ignored'),
 ('g26', G, "if vector_problem(z, 2) or not max(z) > min(z):", "if vector_problem(z, 2):", 'a block of no height accepted'),
 ('g27', G, "if not any(abs(poly_area(pc)) > 0.0 for pc in mount_pieces(mount)):", "if not mount_pieces(mount):", 'pieces of no area accepted'),
 ('i01', I, "n, thread = int(m.group(2)), 'M%s' % m.group(3)", "thread = 'M%s' % m.group(3)", 'designation hole count ignored'),
 ('i02', I, 'angles = [math.radians(ref_deg + 180.0 / n + 360.0 * k / n) for k in range(n)]', 'angles = [math.radians(ref_deg + 360.0 * k / n) for k in range(n)]', 'holes on the reference axis'),
 ('c01', C, "found.fail('R2 module is not the documented module'", OFF + "'x'", 'module record not judged'),
 ('c02', C, "found.cannot_judge('R2 URDF not verified'", OFF + "'x'", 'URDF hash not judged'),
 ('c03', C, 'verdict = NOT_CHECKED if reasons else PASS', 'verdict = PASS', 'unjudged gives PASS'),
 ('c04', C, 'if any(found.failures for found in parts.values()):', 'if all(found.failures for found in parts.values()):', 'FAIL only when all parts fail'),
 ('c05', C, 'reasons += found.failures + found.unjudged', 'reasons += found.failures', 'unjudged reasons dropped'),
 ('c06', C, 'from .gripper_mount import gripper_mount\n', 'from .gripper_mount import gripper_mount\nimport checker.rule4_coverage  # noqa\n', 'reads rule 4 by an absolute import'),
]
only = sys.argv[1:]
res = []
for mid, f, old, new, what in M:
    if only and mid not in only:
        continue
    p = os.path.join(ROOT, f)
    src = open(p).read()
    if src.count(old) != 1:
        print('SKIP %s (%d matches) %s' % (mid, src.count(old), what), flush=True)
        continue
    open(p, 'w').write(src.replace(old, new))
    try:
        run = subprocess.run([sys.executable, '-I', '-B', '-m', 'unittest', 'discover', '-s',
                              'checker/rule2_matches_robot', '-t', '.'], cwd=ROOT,
                             capture_output=True, text=True, timeout=600)
    finally:
        open(p, 'w').write(src)
    killed = run.returncode != 0
    res.append(killed)
    print('%s %s %s' % ('KILLED  ' if killed else 'SURVIVED', mid, what), flush=True)
print('caught %d of %d' % (sum(res), len(res)))
