"""Mutation run for rule 3 (EXO-643 scratch): one mutation at a time in a scratch copy of the
checker, the rule's own tests after each. Usage: mutate.py <out.json> [ids...]"""
import json, os, subprocess, sys, time
ROOT = '/tmp/exo643_fable/mut'
PRISTINE = '/tmp/exo643_fable/src'
CHECK = 'checker/rule3_no_extra_reach/check.py'
STOPS = 'checker/common/stops.py'
M = [
 # --- check.py: 3a, the verdict
 ('V01', CHECK, "    return row['urdf_lower_deg'] is None\n", "    return True\n", 'is_continuous always true (every joint passes)'),
 ('V02', CHECK, "    return (no_stop(row, is_last) or stop_does_not_engage(row) or no_travel(row)\n            or past_a_limit(row))", "    return (no_stop(row, is_last) or no_travel(row)\n            or past_a_limit(row))", 'sub-check stop_does_not_engage deleted'),
 ('V03', CHECK, "    return (no_stop(row, is_last) or stop_does_not_engage(row) or no_travel(row)\n            or past_a_limit(row))", "    return (no_stop(row, is_last) or stop_does_not_engage(row) or no_travel(row))", 'sub-check past_a_limit deleted'),
 ('V04', CHECK, "    return (no_stop(row, is_last) or stop_does_not_engage(row) or no_travel(row)\n            or past_a_limit(row))", "    return (no_stop(row, is_last) or stop_does_not_engage(row)\n            or (row['contacts_deg'] is not None and past_a_limit(row)) or None)", 'sub-check no_travel deleted (no contacts passes)'),
 ('V05', CHECK, "    return (no_stop(row, is_last) or stop_does_not_engage(row) or no_travel(row)\n            or past_a_limit(row))", "    return ((row['stop_block'] is not None or None) and (stop_does_not_engage(row) or no_travel(row)\n            or past_a_limit(row)))", 'sub-check no_stop deleted (no stop passes)'),
 ('V06', CHECK, "    if below <= OVERTRAVEL_TOL_DEG and above <= OVERTRAVEL_TOL_DEG:", "    if below <= OVERTRAVEL_TOL_DEG or above <= OVERTRAVEL_TOL_DEG:", 'past_a_limit: and -> or'),
 ('V07', CHECK, "    if below <= OVERTRAVEL_TOL_DEG and above <= OVERTRAVEL_TOL_DEG:", "    if above <= OVERTRAVEL_TOL_DEG:", 'past_a_limit: lower limit not judged'),
 ('V08', CHECK, "    if below <= OVERTRAVEL_TOL_DEG and above <= OVERTRAVEL_TOL_DEG:", "    if below <= OVERTRAVEL_TOL_DEG:", 'past_a_limit: upper limit not judged'),
 ('V09', CHECK, "    if below <= OVERTRAVEL_TOL_DEG and above <= OVERTRAVEL_TOL_DEG:", "    if below < OVERTRAVEL_TOL_DEG and above < OVERTRAVEL_TOL_DEG:", 'past_a_limit: <= -> <'),
 ('V10', CHECK, "OVERTRAVEL_TOL_DEG = 1e-6 ", "OVERTRAVEL_TOL_DEG = 1e-2 ", 'tolerance 1e-6 -> 0.01 deg (criteria v0)'),
 ('V11', CHECK, "OVERTRAVEL_TOL_DEG = 1e-6 ", "OVERTRAVEL_TOL_DEG = 1e-3 ", 'tolerance 1e-6 -> 1e-3 deg'),
 ('V12', CHECK, "OVERTRAVEL_TOL_DEG = 1e-6 ", "OVERTRAVEL_TOL_DEG = 0.0  ", 'tolerance 1e-6 -> 0'),
 ('V13', CHECK, "OVERTRAVEL_TOL_DEG = 1e-6 ", "OVERTRAVEL_TOL_DEG = 1e-12", 'tolerance 1e-6 -> 1e-12 deg'),
 ('V14', CHECK, "    return max(0.0, row['urdf_lower_deg'] - dn), max(0.0, up - row['urdf_upper_deg'])", "    return max(0.0, dn - row['urdf_lower_deg']), max(0.0, up - row['urdf_upper_deg'])", 'overtravel: lower comparison flipped'),
 ('V15', CHECK, "    return max(0.0, row['urdf_lower_deg'] - dn), max(0.0, up - row['urdf_upper_deg'])", "    return max(0.0, row['urdf_lower_deg'] - dn), max(0.0, row['urdf_upper_deg'] - up)", 'overtravel: upper comparison flipped'),
 ('V16', CHECK, "    return max(0.0, row['urdf_lower_deg'] - dn), max(0.0, up - row['urdf_upper_deg'])", "    return max(0.0, abs(row['urdf_lower_deg']) - abs(dn)), max(0.0, abs(up) - abs(row['urdf_upper_deg']))", 'overtravel on absolute values (wrapped thinking)'),
 ('V17', CHECK, "    return Reason(NO_STOP_LAST if is_last and row['carrier_status'] is None else NO_STOP,", "    return Reason(NO_STOP_LAST if is_last else NO_STOP,", 'last joint code whatever is on the rotor'),
 ('V18', CHECK, "    return Reason(NO_STOP_LAST if is_last and row['carrier_status'] is None else NO_STOP,", "    return Reason(NO_STOP_LAST if row['carrier_status'] is None else NO_STOP,", 'last joint code on any joint with nothing on its rotor'),
 ('V19', CHECK, "    last = len(rows) - 1\n", "    last = len(rows)\n", 'no joint is the last'),
 ('V20', CHECK, "    return RuleResult(RULE, TITLE, FAIL if reasons else PASS, reasons, numbers, not_checked,", "    return RuleResult(RULE, TITLE, PASS, [], numbers, not_checked,", 'check always passes'),
 ('V21', CHECK, "    if not rows:\n        return no_plan(arm)\n", "", 'no plan check deleted (early return gone)'),
 ('V22', CHECK, "    return RuleResult(RULE, TITLE, FAIL, [Reason(NO_PLAN, why)],", "    return RuleResult(RULE, TITLE, PASS, [],", 'no plan passes'),
 ('V23', CHECK, "    faults = [joint_fault(row, k == last) for k, row in enumerate(rows)]", "    faults = [joint_fault(row, k == last) for k, row in enumerate(rows[:-1])] + [None]", 'the last joint is never judged'),
 ('V24', CHECK, "    faults = [joint_fault(row, k == last) for k, row in enumerate(rows)]", "    faults = [None] + [joint_fault(row, k + 1 == last) for k, row in enumerate(rows[1:])]", 'the first joint is never judged'),
 ('V25', CHECK, "    reasons = [f for f in faults if f is not None]", "    reasons = [f for f in faults if f is not None][:1]", 'only the first failing joint is reported'),
 ('V26', CHECK, "    if row['engaged']:\n        return None\n    eng = row['engagement_mm']", "    if row['engaged'] or row['engagement_mm']['radial'] >= STOP_ENGAGE_MIN_MM:\n        return None\n    eng = row['engagement_mm']", 'engagement judged radially only'),
 ('V27', CHECK, "    if row['engaged']:\n        return None\n    eng = row['engagement_mm']", "    if row['engaged'] or row['engagement_mm']['axial'] >= STOP_ENGAGE_MIN_MM:\n        return None\n    eng = row['engagement_mm']", 'engagement judged axially only'),
 # --- check.py: numbers
 ('N01', CHECK, "    numbers = {'joints_passing': faults.count(None), 'joints_total': len(rows),", "    numbers = {'joints_passing': len(rows), 'joints_total': len(rows),", 'joints_passing = joints_total'),
 ('N02', CHECK, "    if is_continuous(row):\n        return 0.0\n", "    if is_continuous(row):\n        return None\n", 'overtravel_deg of a continuous joint None'),
 ('N03', CHECK, "    return below + above\n", "    return max(below, above)\n", 'overtravel_deg max instead of sum'),
 ('N04', CHECK, "    if not row['engaged'] or row['contacts_deg'] is None:\n        return None\n    below, above = overtravel(row)", "    if row['contacts_deg'] is None:\n        return None\n    below, above = overtravel(row)", 'overtravel_deg reported for a stop that does not engage'),
 ('N05', CHECK, "               'robot_also_reaches_share': r3b.get('share_robot_also_reaches')}", "               'robot_also_reaches_share': None}", 'the 3b share never reported in numbers'),
 # --- check.py: 3b
 ('B01', CHECK, "        if collides(arm.model, q, hint=hint):\n            continue\n", "", '3b: device collisions not filtered'),
 ('B02', CHECK, "        if robot.collides(q):\n            robot_hits += 1", "        if not robot.collides(q):\n            robot_hits += 1", '3b: robot collision inverted'),
 ('B03', CHECK, "R3B_SEED = 5353 ", "R3B_SEED = 1    ", '3b seed changed'),
 ('B04', CHECK, "R3B_SAMPLES = 1000 ", "R3B_SAMPLES = 10   ", '3b default sample count 10'),
 ('B05', CHECK, "R3B_WITNESSES = 5 ", "R3B_WITNESSES = 0 ", '3b keeps no witness'),
 ('B06', CHECK, "    if hi - lo < 360.0:\n        return max(lo, travel[0]), min(hi, travel[1])\n    return travel[0], travel[1]", "    return travel[0], travel[1]", '3b box: the travel, never narrowed to the URDF interval'),
 ('B07', CHECK, "    if travel is None:\n        return lo, hi\n", "    if True:\n        return lo, hi\n", '3b box: the URDF interval, never the stop travel'),
 ('B08', CHECK, "        lo, hi = -180.0, 180.0\n", "        lo, hi = -90.0, 90.0\n", '3b box of a continuous joint halved'),
 ('B09', CHECK, "            'share_robot_also_reaches': ((device_free - robot_hits) / float(device_free)", "            'share_robot_also_reaches': ((device_free - robot_hits) / float(samples)", '3b share over all draws, not device-free ones'),
 ('B10', CHECK, "    if robot is None:\n        return {'computed': False, 'why': source}\n", "    if robot is None:\n        return {'computed': True, 'samples': 0, 'share_robot_also_reaches': 1.0, 'why': source}\n", '3b without a robot model reports a share of 1'),
 # --- check.py: information
 ('I01', CHECK, "    wedge = [up, dn + 360.0]\n", "    wedge = [dn, up]\n", 'dead wedge is the travel'),
 ('I02', CHECK, "        lost = [iv for iv in ([lo, min(dn, hi)], [max(up, lo), hi])", "        lost = [iv for iv in ([lo, min(dn, hi)],)", 'range lost above the travel not counted'),
 ('I03', CHECK, "        if not all(point_in_poly(p, poly) or poly_boundary_dist(p, poly) < PAD_EDGE_TOL_MM\n                   for p in corners):\n            return True", "        if not all(point_in_poly(p, poly) or poly_boundary_dist(p, poly) < PAD_EDGE_TOL_MM\n                   for p in corners):\n            return False", 'pad chord cut never reported'),
 ('I04', CHECK, "PAD_EDGE_TOL_MM = 1e-3 ", "PAD_EDGE_TOL_MM = 5.0  ", 'pad edge tolerance 5 mm'),
 ('I05', CHECK, "    if not row['engaged']:\n        return 'free'\n", "    if row['stop_block'] is None:\n        return 'free'\n", 'range lost counts a stop that does not engage as holding'),
 ('I06', CHECK, "                'urdf_range_lost_deg': 360.0 if rng_deg is None else rng_deg,", "                'urdf_range_lost_deg': 0.0,", 'no travel: range lost 0'),
 # --- common/stops.py (the shared measurement 3a stands on)
 ('C01', STOPS, "    return radial >= STOP_ENGAGE_MIN_MM and axial >= STOP_ENGAGE_MIN_MM", "    return radial >= STOP_ENGAGE_MIN_MM or axial >= STOP_ENGAGE_MIN_MM", 'engages: and -> or'),
 ('C02', STOPS, "STOP_ENGAGE_MIN_MM = 1.0 ", "STOP_ENGAGE_MIN_MM = 0.5 ", 'engagement threshold 0.5 mm'),
 ('C03', STOPS, "STOP_ENGAGE_MIN_MM = 1.0 ", "STOP_ENGAGE_MIN_MM = 2.0 ", 'engagement threshold 2.0 mm'),
 ('C04', STOPS, "            if win and lo is not None and win[0] >= lo - WINDOW_TOL_DEG and \\\n                    win[1] <= hi + WINDOW_TOL_DEG:", "            if False:", 'planner window never used'),
 ('C05', STOPS, "            if win and lo is not None and win[0] >= lo - WINDOW_TOL_DEG and \\\n                    win[1] <= hi + WINDOW_TOL_DEG:", "            if win and lo is not None:", 'planner window used even past the limits'),
 ('C06', STOPS, "            refs += [0.0 if lo is None else (lo + hi) / 2.0, 0.0]", "            refs += [0.0]", 'mid-range reference dropped'),
 ('C07', STOPS, "            refs += [0.0 if lo is None else (lo + hi) / 2.0, 0.0]", "            refs += [0.0 if lo is None else (lo + hi) / 2.0]", 'zero fallback reference dropped'),
 ('C08', STOPS, "        return abs(wrap180(c + s * q - m)) - half_sum", "        return abs(wrap180(c - s * q - m)) - half_sum", 'stop turns the other way'),
 ('C09', STOPS, "                                           int(m['axis_sign']), js, ref)", "                                           1, js, ref)", 'axis sign ignored'),
 ('C10', STOPS, "    axl = min(sb['z'][1], js['z'][1]) - max(sb['z'][0], js['z'][0])", "    axl = js['z'][1] - js['z'][0]", 'axial overlap not measured'),
 ('C11', STOPS, "    rad = min(sb['r_out'], js['r_out']) - max(sb['r_in'], js['r_in'])", "    rad = js['r_out'] - js['r_in']", 'radial overlap not measured'),
 ('C12', STOPS, "    half_sum = (js['hi_deg'] - js['lo_deg']) / 2.0 + h", "    half_sum = h", 'joint stop width ignored in the contacts'),
 ('C13', STOPS, "WINDOW_TOL_DEG = 0.01 ", "WINDOW_TOL_DEG = 5.0  ", 'window tolerance 5 deg'),
 ('C14', STOPS, "    js = model.M['joint_stop']\n    windows", "    js = model.dump['module']['joint_stop']\n    windows", 'joint stop read from the dump (the claim)'),
 ('C15', STOPS, "            lo, hi = math.degrees(j['lower']), math.degrees(j['upper'])\n        L, sb", "            lo, hi = [math.degrees(v) for v in (m.get('planner_limits_rad') or (j['lower'], j['upper']))]\n        L, sb", 'limits read from the planner, not the URDF'),
]

M2 = [
 ('N06', CHECK, "               'overtravel_deg': [total_overtravel(row) for row in rows],", "               'overtravel_deg': [],", 'numbers: overtravel_deg list empty'),
 ('N07', CHECK, "'joints_total': len(rows),", "'joints_total': len(rows) + 1,", 'numbers: joints_total off by one'),
 ('V28', CHECK, "    not_checked = list(NOT_COVERED) + [r3b_not_covered(r3b)]", "    not_checked = [r3b_not_covered(r3b)]", 'what a PASS does not cover: dropped'),
 ('V29', CHECK, "                  limits(row))\n\n\ndef stop_does_not_engage", "                  {})\n\n\ndef stop_does_not_engage", 'no stop: the reason carries no numbers'),
 ('V30', CHECK, "                       past_lower_deg=below, past_upper_deg=above,", "                       past_lower_deg=above, past_upper_deg=below,", 'overtravel reason: lower and upper swapped'),
 ('V31', CHECK, "    if is_continuous(row):\n        return None\n    return (no_stop", "    if is_continuous(row) and row['stop_block'] is None:\n        return None\n    return (no_stop", 'a continuous joint with a stop block is judged against limits it does not have'),
 ('C16', STOPS, "    if getattr(model, 'end_link', None) is not None and model.end_attach == i:", "    if False:", 'the end link is never a stop carrier'),
 ('C17', STOPS, "        if L['status'] != 'planned' and L.get('a') == lab:\n            return L, None", "        if False:\n            return L, None", 'a refused carrier is not found'),
 ('C20', STOPS, "        if L['status'] == 'planned' and model.link_module(L)[0] == i:", "        if L['status'] == 'planned' and L.get('a') == model.mods[i]['label']:", 'the carrier found by its label, not by measured placement'),
]

def run(mid, path, old, new, what):
    full = os.path.join(ROOT, path)
    src = open(os.path.join(PRISTINE, path)).read()
    n = src.count(old)
    if n != 1:
        return {'id': mid, 'what': what, 'result': 'NOT APPLIED (%d matches)' % n}
    open(full, 'w').write(src.replace(old, new))
    t0 = time.time()
    try:
        p = subprocess.run([sys.executable, '-I', '-m', 'unittest', 'discover', '-s',
                            'checker/rule3_no_extra_reach', '-t', '.', '-f'], cwd=ROOT,
                           capture_output=True, text=True, timeout=400,
                           env=dict(os.environ, PYTHONDONTWRITEBYTECODE='1'))
        out = p.stderr
        rc = p.returncode
    except subprocess.TimeoutExpired:
        out, rc = 'TIMEOUT', 99
    finally:
        open(full, 'w').write(src)
    first = ''
    for line in out.splitlines():
        if line.startswith(('FAIL:', 'ERROR:')):
            first = line
            break
    return {'id': mid, 'what': what, 'result': 'survived' if rc == 0 else 'killed',
            'first': first, 's': round(time.time() - t0, 1)}

if __name__ == '__main__':
    out_path = sys.argv[1]
    only = set(sys.argv[2:])
    res = []
    for m in (M2 if os.environ.get('BATCH') == '2' else M):
        if only and m[0] not in only:
            continue
        r = run(*m)
        res.append(r)
        print(json.dumps(r), flush=True)
        json.dump(res, open(out_path, 'w'), indent=1)
