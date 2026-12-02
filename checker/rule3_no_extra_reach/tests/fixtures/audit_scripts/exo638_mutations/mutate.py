"""Mutation run of rule 3 (EXO-638 fix round): one change at a time in a scratch copy, the
rule's tests after each (failfast). Usage: python3 -I mutate.py <scratch src root> <out json>."""
import json
import os
import subprocess
import sys
import time

ROOT, OUT = sys.argv[1], sys.argv[2]
R = 'checker/rule3_no_extra_reach/'
M = [
 # ---- 3a, check.py
 ('V01', 'check.py', "OVERTRAVEL_TOL_DEG = 1e-6 ", "OVERTRAVEL_TOL_DEG = 1e-3 ", 'tolerance 1e-3'),
 ('V02', 'check.py', "OVERTRAVEL_TOL_DEG = 1e-6 ", "OVERTRAVEL_TOL_DEG = 1e-12 ", 'tolerance 1e-12'),
 ('V03', 'check.py', "OVERTRAVEL_TOL_DEG = 1e-6 ", "OVERTRAVEL_TOL_DEG = 0.01 ", 'tolerance 0.01 (criteria v0)'),
 ('V04', 'check.py', "if below <= OVERTRAVEL_TOL_DEG and above <= OVERTRAVEL_TOL_DEG:", "if below <= OVERTRAVEL_TOL_DEG or above <= OVERTRAVEL_TOL_DEG:", 'past_a_limit and -> or'),
 ('V05', 'check.py', "return max(0.0, row['urdf_lower_deg'] - dn), max(0.0, up - row['urdf_upper_deg'])", "return 0.0, max(0.0, up - row['urdf_upper_deg'])", 'lower limit not judged'),
 ('V06', 'check.py', "return max(0.0, row['urdf_lower_deg'] - dn), max(0.0, up - row['urdf_upper_deg'])", "return max(0.0, row['urdf_lower_deg'] - dn), 0.0", 'upper limit not judged'),
 ('V07', 'check.py', "if below <= OVERTRAVEL_TOL_DEG and above <= OVERTRAVEL_TOL_DEG:", "if below < OVERTRAVEL_TOL_DEG and above < OVERTRAVEL_TOL_DEG:", '<= -> < (equivalent in practice)'),
 ('V08', 'check.py', "return (no_stop(row, is_last=k == n - 1) or stop_not_solid(row)", "return (stop_not_solid(row)", 'no_stop deleted'),
 ('V09', 'check.py', "or stop_not_solid(row) or stop_detached(row)", "or stop_detached(row)", 'stop_not_solid deleted'),
 ('V10', 'check.py', "or stop_detached(row)\n", "\n", 'stop_detached deleted'),
 ('V11', 'check.py', "or stop_does_not_engage(row) or stops_fill", "or stops_fill", 'stop_does_not_engage deleted'),
 ('V12', 'check.py', "or stops_fill_the_circle(row) or past_a_limit(row))", "or past_a_limit(row))", 'stops_fill_the_circle deleted'),
 ('V13', 'check.py', "or stops_fill_the_circle(row) or past_a_limit(row))", "or stops_fill_the_circle(row))", 'past_a_limit deleted'),
 ('V14', 'check.py', "    return row['motion'] == CONTINUOUS\n", "    return True\n", 'every joint continuous'),
 ('V15', 'check.py', "    return row['motion'] == CONTINUOUS\n", "    return row['urdf_lower_deg'] is None\n", 'continuous = no lower bound (7051a5b)'),
 ('V16', 'check.py', "    reason = not_judged(row)\n", "    reason = None\n", 'not_judged deleted'),
 ('V17', 'check.py', "NO_STOP_LAST if is_last and nothing else NO_STOP", "NO_STOP_LAST if nothing else NO_STOP", 'last joint code on any empty rotor'),
 ('V18', 'check.py', "NO_STOP_LAST if is_last and nothing else NO_STOP", "NO_STOP", 'last joint code never'),
 ('V19', 'check.py', "    reasons = extra_modules(arm) + [f for f in faults if f is not None]\n", "    reasons = extra_modules(arm) + [f for f in faults if f is not None][:1]\n", 'only the first failing joint kept'),
 ('V20', 'check.py', "    if any(r.code not in NOT_CHECKED_CODES for r in reasons):\n        return FAIL\n    return NOT_CHECKED if reasons else PASS", "    if any(r.code in NOT_CHECKED_CODES for r in reasons):\n        return NOT_CHECKED\n    return FAIL if reasons else PASS", 'NOT CHECKED beats FAIL'),
 ('V21', 'check.py', "    return arm.entry.get('limits_placeholder') is True", "    return False", 'placeholder flag ignored'),
 ('V22', 'check.py', "    if arm.urdf_identity != URDF_MATCHES:", "    if arm.urdf_identity is None:", 'URDF identity gate removed'),
 ('V23', 'check.py', "            for row in arm.stops()[n:]]", "            for row in arm.stops()[n:n]]", 'extra modules ignored'),
 ('V24', 'check.py', "    if row is None:\n        return no_module(name, k, n)", "    if row is None:\n        return None", 'a missing module passes'),
 ('V25', 'check.py', "    if not arm.has_plan:\n        return result(arm, FAIL,", "    if not arm.has_plan:\n        return result(arm, PASS,", 'no plan passes'),
 ('V26', 'check.py', "    return Reason(PLACEHOLDER,", "    return Reason(NO_PLAN,", 'placeholder reason misnamed'),
 ('V27', 'check.py', "    if row['travel_state'] == stops.LIMITS_UNKNOWN:", "    if row['travel_state'] == 'never':", 'limits unknown not judged NOT CHECKED'),
 ('V28', 'check.py', "    if row['travel_state'] in (stops.UNSUPPORTED_MOTION, stops.NOT_A_CORPUS_JOINT):", "    if row['travel_state'] in ():", 'prismatic judged'),
 ('V29', 'check.py', "        return result(arm, NOT_CHECKED, [placeholder_reason(arm, reasons)]", "        return result(arm, verdict_of(reasons), [placeholder_reason(arm, reasons)]", 'placeholder keeps the 3a verdict'),
 # numbers and result
 ('N01', 'check.py', "               'joints_total': len(joints),", "               'joints_total': len(arm.stops()),", 'joints_total from the modules'),
 ('N02', 'check.py', "    return below + above\n", "    return max(below, above)\n", 'overtravel max not sum'),
 ('N03', 'check.py', "    if is_continuous(row):\n        return 0.0\n    if row['travel_state'] != stops.HELD:", "    if is_continuous(row):\n        return None\n    if row['travel_state'] != stops.HELD:", 'continuous overtravel None'),
 ('N04', 'check.py', "if row is not None and f is None),", "if row is not None),", 'joints_passing counts failures'),
 ('N05', 'check.py', "    not_checked = list(NOT_COVERED) + [software.not_covered(r3b)]", "    not_checked = [software.not_covered(r3b)]", 'NOT_COVERED dropped'),
 ('N06', 'check.py', "                  urdf_limits(row))\n\n\ndef stop_not_solid", "                  {})\n\n\ndef stop_not_solid", 'no stop reason without numbers'),
 ('N07', 'check.py', "               'robot_also_reaches_share': r3b.get('share_robot_also_reaches')}", "               'robot_also_reaches_share': None}", '3b share never in numbers'),
 # ---- 3b, software.py
 ('B01', 'software.py', "        if collides(arm.model, q, hint=hint):\n            continue", "        if False:\n            continue", 'device collisions not filtered'),
 ('B02', 'software.py', "        if robot.collides(q):", "        if not robot.collides(q):", 'robot collision inverted'),
 ('B03', 'software.py', "R3B_SEED = 5353 ", "R3B_SEED = 5354 ", 'seed changed'),
 ('B04', 'software.py', "R3B_SAMPLES = 1000 ", "R3B_SAMPLES = 10 ", 'default count 10'),
 ('B05', 'software.py', "R3B_WITNESSES = 5 ", "R3B_WITNESSES = 0 ", 'no witness kept'),
 ('B06', 'software.py', "'share_robot_also_reaches': ((device_free - robot_hits) / float(device_free)", "'share_robot_also_reaches': ((device_free - robot_hits) / float(samples)", 'share over all draws'),
 ('B07', 'software.py', "'share_robot_also_reaches': ((device_free - robot_hits) / float(device_free)", "'share_robot_also_reaches': (0.5", 'share hardcoded 0.5'),
 ('B08', 'software.py', "    a, b = max(lo, held[0]), min(hi, held[1])", "    a, b = held[0], held[1]", 'box not narrowed to the URDF'),
 ('B09', 'software.py', "    held = row['held_travel_deg']\n", "    held = None\n", 'box never the stop travel'),
 ('B10', 'software.py', "ONE_TURN_DEG = (-180.0, 180.0)", "ONE_TURN_DEG = (-90.0, 90.0)", 'continuous box halved'),
 ('B11', 'software.py', "    held = row['held_travel_deg']\n", "    held = row['device_interval_deg']\n", 'a stop that does not hold narrows the box'),
 ('B12', 'software.py', "    if empty:\n", "    if False:\n", 'empty population computed'),
 ('B13', 'software.py', "    if unresolved:\n", "    if False:\n", 'unresolved joints drawn'),
 ('B14', 'software.py', "    return PARTIAL if getattr(robot, 'partial', False) else COMPLETE", "    return COMPLETE", 'partial model said complete'),
 ('B15', 'software.py', "WITNESS_DECIMALS = 2 ", "WITNESS_DECIMALS = 1 ", 'witness rounding'),
 ('B16', 'software.py', "    if row['travel_state'] == stops.BLOCKED:\n        return EMPTY, None", "    if row['travel_state'] == 'never':\n        return EMPTY, None", 'blocked joint drawn'),
 # ---- information, joint_report.py
 ('I01', 'joint_report.py', "    wedge = [up, dn + ONE_TURN_DEG]", "    wedge = [dn, up]", 'dead wedge is the travel'),
 ('I02', 'joint_report.py', "for iv in ([lo, min(dn, hi)], [max(up, lo), hi])", "for iv in ([lo, min(dn, hi)],)", 'range lost above the travel not counted'),
 ('I03', 'joint_report.py', "            return True\n    return False", "            return False\n    return False", 'pad chord never reported'),
 ('I04', 'joint_report.py', "PAD_EDGE_TOL_MM = 1e-3 ", "PAD_EDGE_TOL_MM = 5.0 ", 'pad edge tolerance 5 mm'),
 ('I05', 'joint_report.py', "        return dict(out, urdf_angles_lost_deg=[], urdf_range_lost_deg=0.0)", "        return dict(out, urdf_angles_lost_deg=[], urdf_range_lost_deg=rng_deg)", 'a free joint loses its range'),
 ('I06', 'joint_report.py', "                    urdf_range_lost_deg=ONE_TURN_DEG if rng_deg is None else rng_deg)", "                    urdf_range_lost_deg=0.0)", 'blocked loses nothing'),
 ('I07', 'joint_report.py', "    return [dn - row['urdf_lower_deg'], row['urdf_upper_deg'] - up]", "    return [row['urdf_lower_deg'] - dn, up - row['urdf_upper_deg']]", 'margin sign flipped'),
 ('I08', 'joint_report.py', "            if arc[0] >= lo - tol_deg and arc[1] <= hi + tol_deg]", "            if True]", 'turns_that_fit lists every turn in range'),
 ('I09', 'joint_report.py', "'turn': row['turn'], 'turn_index': row.get('turn_index'),", "'turn': row['turn'], 'turn_index': None,", 'turn index not reported'),
]
START = sys.argv[3] if len(sys.argv) > 3 else None
if START and ',' in START:
    M = [m for m in M if m[0] in START.split(',')]
elif START:
    M = M[[m[0] for m in M].index(START):]
out = []
for mid, f, before, after, what in M:
    path = os.path.join(ROOT, R, f)
    orig = open(path).read()
    if orig.count(before) != 1:
        out.append({'id': mid, 'what': what, 'result': 'NOT APPLIED (%d matches)' % orig.count(before)})
        print(mid, 'NOT APPLIED', orig.count(before), flush=True)
        continue
    open(path, 'w').write(orig.replace(before, after))
    t0 = time.time()
    try:
        r = subprocess.run([sys.executable, '-I', '-B', '-m', 'unittest', 'discover', '-f', '-s', R,
                            '-t', '.'], cwd=ROOT, stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, universal_newlines=True, timeout=900)
        text = r.stdout
        code = r.returncode
    finally:
        open(path, 'w').write(orig)
    first = next((s for s in text.splitlines() if s.startswith(('FAIL:', 'ERROR:'))), '')
    res = 'killed' if code else 'survived'
    out.append({'id': mid, 'what': what, 'result': res, 'first': first, 's': round(time.time() - t0, 1)})
    print(mid, res, first[:110], '%.0fs' % (time.time() - t0), flush=True)
json.dump(out, open(OUT, 'w'), indent=1)
k = sum(1 for x in out if x['result'] == 'killed')
print('caught %d of %d' % (k, len(out)))
