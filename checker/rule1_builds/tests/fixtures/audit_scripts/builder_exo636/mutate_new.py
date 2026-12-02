"""EXO-636 fix round: Fable's (EXO-680, 91) and Codex's (EXO-645, 12) mutations of rule 1, ported
to the restructured code. Each runs rule 1's tests (failfast) on a scratch copy of the repository
(/tmp/exo636/mut: checker/ copied, everything else symlinked). KILLED = a test fails.
    python3 -I mutate_new.py [first] [last]
"""
import os
import shutil
import subprocess
import sys
import time

REPO = '/Users/esteban/repos/exo'
MUT = '/tmp/exo636/mut'
RULE = os.path.join(MUT, 'checker', 'rule1_builds')
C, B, P = 'check.py', 'link_body.py', 'run_records.py'

NA = [  # mutations of the old code with nothing left to mutate in rule 1 (why)
    ('fable 09-10', 'FRAME_TOL 0.1 and 1.9: the rotation test is common validate.ROTATION_TOL'),
    ('fable 23', 'crash: the seed record counted: crashes no longer read the failure list'),
    ('fable 26', 'crash: failure list records not read: now the decision (ported as its reverse)'),
    ('fable 31-32', 'counts_in_headline: removed (scorer-3 leftover)'),
    ('fable 56-59', 'd join logic and pad_joins_plate: common material.one_connected_body'),
    ('fable 60-61, codex orthogonality', 'e plate frame: common validate (step 5)'),
    ('fable 63-64', 'g pad on the rotor face: now the pad dimension (ported as dimension mutations)'),
    ('fable 75, 78-79, codex mount overhang', 'end link mount gap and overhang: one body (d)'),
]

M = [
    # ---- constants (fable 00-12) ----
    (C, "CONNECT_TOL_MM = 1e-3 ", "CONNECT_TOL_MM = 1e-2 ", 'fable 00 CONNECT_TOL_MM 1e-2'),
    (C, "CONNECT_TOL_MM = 1e-3 ", "CONNECT_TOL_MM = 0.4 ", 'fable 01 CONNECT_TOL_MM 0.4'),
    (C, "TANGENT_TOL_DEG = 0.5 ", "TANGENT_TOL_DEG = 5.0 ", 'fable 02 / codex tangent x10'),
    (C, "TANGENT_TOL_DEG = 0.5 ", "TANGENT_TOL_DEG = 89.0 ", 'fable 03 TANGENT_TOL_DEG 89'),
    (C, "SECTION_TOL_DEG = 0.1 ", "SECTION_TOL_DEG = 1.0 ", 'fable 04 / codex section x10'),
    (C, "SECTION_TOL_DEG = 0.1 ", "SECTION_TOL_DEG = 29.0 ", 'fable 05 SECTION_TOL_DEG 29'),
    (C, "CONNECT_OVERLAP_MM = 1.0 ", "CONNECT_OVERLAP_MM = 0.05 ", 'fable 06 / codex overlap 0.05'),
    (C, "CONNECT_OVERLAP_MM = 1.0 ", "CONNECT_OVERLAP_MM = 0.5 ", 'new: CONNECT_OVERLAP_MM back to 0.5'),
    (C, "CONNECT_OVERLAP_MM = 1.0 ", "CONNECT_OVERLAP_MM = 3.0 ", 'fable 07 CONNECT_OVERLAP_MM 3'),
    (C, "CONNECT_OVERLAP_MM = 1.0 ", "CONNECT_OVERLAP_MM = 6.0 ", 'fable 08 CONNECT_OVERLAP_MM 6'),
    (C, "PLATE_SEAT_TOL_MM = 0.1 ", "PLATE_SEAT_TOL_MM = 0.9 ", 'fable 11 PLATE_SEAT_TOL_MM 0.9'),
    (C, "PLATE_SEAT_TOL_MM = 0.1 ", "PLATE_SEAT_TOL_MM = 2.0 ", 'fable 12 PLATE_SEAT_TOL_MM 2'),
    (C, "DIMENSION_TOL_MM = MODULE_MATCH_TOL ", "DIMENSION_TOL_MM = 1e-2 ", 'new: DIMENSION_TOL_MM 1e-2'),
    # ---- step 1 (fable 13-16) ----
    (P, "return (dump.get('status') in PLAN_STATUSES and bool(dump.get('modules'))",
        "return (bool(dump.get('modules'))", 'fable 13 step 1: status not read'),
    (P, "return (dump.get('status') in PLAN_STATUSES and bool(dump.get('modules'))",
        "return (dump.get('status') in PLAN_STATUSES", 'fable 14 step 1: modules not read'),
    (P, "            and isinstance(dump.get('links'), list))", "            )",
        'fable 15 step 1: link list not read'),
    (C, "    if arm.urdf_verified:\n        return []", "    if True:\n        return []",
        'fable 16 step 2: URDF identity not reported'),
    # ---- steps 2 to 4 (fable 17-30) ----
    (C, "    if rescued_by_seed(d):", "    if False:", 'fable 17 rescue not reported'),
    (C, "    if crashes:\n        out.append(Reason('R1 crash'", "    if False:\n        out.append(Reason('R1 crash'",
        'fable 18 crash not reported'),
    (C, "    if arm.timeout_s or interim(d):", "    if interim(d):", 'fable 19 kill not reported'),
    (C, "    if arm.timeout_s or interim(d):", "    if arm.timeout_s:", 'new: interim candidate not reported'),
    (P, "    return bool(seed.get('crash_without_seed') or seed.get('events'))",
        "    return bool(seed.get('crash_without_seed'))", 'fable 20 rescue: events not read'),
    (P, "    return bool(seed.get('crash_without_seed') or seed.get('events'))",
        "    return bool(seed.get('events'))", 'fable 21 rescue: crash_without_seed not read'),
    (P, "    if dump.get('status') != 'crash' and not crashes:", "    if not crashes:",
        'fable 24 crash: status crash not read'),
    (P, "    if dump.get('status') != 'crash' and not crashes:", "    if dump.get('status') != 'crash':",
        'fable 25 crash: solve.crashes not read'),
    (P, "    if dump.get('status') != 'crash' and not crashes:",
        "    if dump.get('status') != 'crash' and not crashes and not [f for f in dump.get('failures') or [] if f.get('kind') == 'crash']:",
        'fable 26 reversed: failure list crash records decide'),
    (P, "known and tried < total)", "known and tried > total)", 'fable 27 search: tried < total flipped'),
    (P, "if solve.get('stopped_by_budget') or dump.get('status') == 'partial' or (",
        "if solve.get('stopped_by_budget') or (", 'fable 28 search: status partial not read'),
    (P, "if solve.get('stopped_by_budget') or dump.get('status') == 'partial' or (",
        "if dump.get('status') == 'partial' or (", 'fable 29 search: stopped_by_budget not read'),
    (P, "    if not holds_a_plan(dump):\n        label = 'no plan'", "    if False:\n        label = 'no plan'",
        'fable 30 provenance never "no plan"'),
    (P, "    return [k for k in RUN_RECORDS if not isinstance(dump.get(k), dict)]",
        "    return []", 'new: missing run records not reported'),
    (P, "    return holds_a_plan(dump) and isinstance(solve, dict) and 'stopped_by_budget' not in solve",
        "    return False", 'new: interim never detected'),
    (P, "    if not isinstance(seed, dict):\n        return None", "    if not isinstance(seed, dict):\n        return False",
        'new: no seed record reads as native'),
    # ---- step 5 records, step 6 dimensions (fable 33-35) ----
    (C, "            for where, what in arm.plan_problems() if not OWNED_ELSEWHERE.search(what)]",
        "            for where, what in [] if not OWNED_ELSEWHERE.search(what)]", 'new: plan records not judged'),
    (C, "OWNED_ELSEWHERE = re.compile(r'^dump: no |: no (frame_a|label|joint|name|a|b)$')",
        "OWNED_ELSEWHERE = re.compile(r'')", 'new: every plan problem owned elsewhere'),
    (C, "        ['the dump gives no module record']", "        []",
        'fable 33 / codex missing module dimensions'),
    (C, "    if diffs:\n        out.append(Reason('R1 module dimensions differ from the doc',",
        "    if False:\n        out.append(Reason('R1 module dimensions differ from the doc',",
        'fable 34 module differences not reported'),
    (C, "            if off > DIMENSION_TOL_MM:", "            if False:", 'new: part dimensions not reported'),
    (B, "    docs = {'pad': [0.0, DOC_MODULE['rotor_pad_t']], 'plate': DOC_MODULE['plate_z']}",
        "    docs = {'pad': [0.0, DOC_MODULE['rotor_pad_t']]}", 'new: plate thickness not read'),
    (B, "            out[part] = max(abs(min(z) - doc[0]), abs(max(z) - doc[1]))",
        "            out[part] = abs(max(z) - doc[1])", 'fable 63 / codex signed rotor gap: pad underside not read'),
    (B, "            out[part] = max(abs(min(z) - doc[0]), abs(max(z) - doc[1]))",
        "            out[part] = abs(min(z) - doc[0])", 'fable 64: pad and plate tops not read'),
    # ---- step 7 (fable 36-37) ----
    (C, "    if n == 0 or n == joints:", "    if n == 0 or n >= joints:", 'fable 36 more modules than joints pass'),
    (C, "    if n == 0 or n == joints:", "    if n == 0 or n <= joints:", 'fable 37 fewer modules than joints pass'),
    # ---- step 8 refusals (fable 45-46) ----
    (C, "            if isinstance(L, dict) and L.get('status') != 'planned']", "            if False]",
        'fable 46 / codex refused record not reported'),
    # ---- placement (fable 38-41) ----
    (C, "        between = ia is not None and ib == ia + 1 and ib < joints",
        "        between = ia is not None and ib is not None and ib >= ia + 1 and ib < joints",
        'fable 38 consecutive: ib >= ia + 1'),
    (C, "        between = ia is not None and ib == ia + 1 and ib < joints",
        "        between = ia is not None and ib == ia + 1", 'fable 39 consecutive: beyond the arm joints'),
    (C, "        between = ia is not None and ib == ia + 1 and ib < joints",
        "        between = ia is not None and ib is not None and ib < joints", 'fable 40 consecutive: any two'),
    (C, "        if p.between or p.state in (INVALID_FRAME, MALFORMED):\n            continue",
        "        continue", 'fable 41 step 9 returns nothing'),
    (C, "               if p.state == NO_FRAME_A else", "               if False else", 'new: no frame_a named as unplaced'),
    # ---- step 10 (fable 42-44) ----
    (C, "        if not got:\n            out.append(Reason('R1 link missing'", "        if False:\n            out.append(Reason('R1 link missing'",
        'fable 42 empty pair not reported'),
    (C, "        elif len(got) > 1:", "        elif len(got) > 2:", 'fable 43 two links on a pair pass'),
    # ---- step 11 (fable 47-55, 62, 65-70) ----
    (C, "            out += [r for r in found if r is not None]", "            out += []", 'fable 47 problems not reported'),
    (C, "            found = (centre_line_continuous(p),                   # a\n", "            found = (\n", 'fable 48 a deleted'),
    (C, "                     no_sharp_corner(p),                          # b\n", "", 'fable 49 b deleted'),
    (C, "                     section_as_swept(p),                         # c\n", "", 'fable 50 c deleted'),
    (C, "                     one_body(model, p.record, p.index),          # d\n", "", 'fable 51 d deleted'),
    (C, "                     plate_seated(model, p),                      # e\n", "", 'fable 53 seat deleted'),
    (C, "                     clear_of_landing_module(model, p))           # f\n", "                     )\n", 'fable 55 landing deleted'),
    (C, "        if gap > CONNECT_TOL_MM:", "        if gap > 1e9:", 'fable 56a gaps never reported'),
    (C, "               if n.endswith('_mm') and v is not None and v > CONNECT_TOL_MM]",
        "               if n.endswith('_mm') and v is not None and v > 1e9]", 'fable 57 / codex no arc check'),
    (C, "               if n.endswith('_mm') and v is not None and v > CONNECT_TOL_MM]",
        "               if n == 'radius_off_mm' and v is not None and v > CONNECT_TOL_MM]", 'fable 58 arc end and centre not read'),
    (C, "            if extent > CONNECT_TOL_MM:            # three points in one place are a point",
        "            if False:            # three points in one place are a point", 'new: degenerate arc passes'),
    (C, "            if extent > CONNECT_TOL_MM:            # three points in one place are a point",
        "            if True:            # three points in one place are a point", 'new: a point arc fails (stored mycobot, sawyer)'),
    (C, "        if kind == 'line' and a1 - a0 > SECTION_TOL_DEG:", "        if False:", 'fable 59 c: no-roll branch off'),
    (C, "        elif max(a0, a1) > SECTION_TOL_DEG:", "        elif False:", 'fable 60 c: stands-off branch off'),
    (C, "        elif max(a0, a1) > SECTION_TOL_DEG:", "        elif a0 > SECTION_TOL_DEG:", 'fable 61 c: only segment starts'),
    (B, "    return math.degrees(math.acos(max(-1.0, min(1.0, abs(dot(u, v))))))",
        "    return math.degrees(math.acos(max(-1.0, min(1.0, dot(u, v)))))", 'fable 62 c: opposite normal differs'),
    (C, "    if body.one_body:\n        return None", "    if True:\n        return None", 'fable 52 d never reported'),
    (C, "    if off <= PLATE_SEAT_TOL_MM:", "    if True:", 'fable 65 seat never reported'),
    (B, "    for a in ins['angles_deg']:\n        at =", "    for a in ins['angles_deg'][:1]:\n        at =", 'fable 66 seat: one insert only'),
    (C, "    hits = link_body.landing_module_hits(p.record, model, p.plate_module)\n    if not hits:\n        return None",
        "    hits = link_body.landing_module_hits(p.record, model, p.plate_module)\n    if True:\n        return None", 'fable 67 landing never reported'),
    (B, "LANDING_ROLES = ('stator', 'joint_stop')", "LANDING_ROLES = ('stator',)", 'fable 68 landing: joint stop not tested'),
    (B, "LANDING_ROLES = ('stator', 'joint_stop')", "LANDING_ROLES = ('joint_stop',)", 'fable 69 landing: stator not tested'),
    (B, "        for pb in module + ([below] if below is not None and pa.role != 'plate' else []):",
        "        for pb in module:", 'fable 70 landing: actuator below the plate not tested'),
    (B, "    z0, z1 = box['z'][0] - mo, M['stator_z'][0] - plate_t", "    z0, z1 = box['z'][0] - mo, M['stator_z'][0]",
        'fable 71 landing: actuator box through the plate slab'),
    # ---- step 12 (fable 72-80) ----
    (C, "    if E.get('status') != 'planned':\n        return [Reason('R1 end link refused'",
        "    if False:\n        return [Reason('R1 end link refused'", 'fable 72 end link refusal not reported'),
    (C, "    if model.end_link is not E or model.end_attach != last:", "    if model.end_link is not E:",
        'fable 73 end link: any rotor'),
    (C, "    last = len(arm.entry['arm_joints']) - 1\n    if model.end_link", "    last = model.n - 1\n    if model.end_link",
        'fable 74 / codex corpus last'),
    (C, "        out.append((END_RECORD, E))", "        pass", 'fable 76 end link pad dimension not read'),
    (C, "    out = [one_body(model, E, END_RECORD)]", "    out = []", 'fable 77 end link body not tested'),
    (C, "    hits = link_body.own_module_hits(E, model, last)", "    hits = []", 'new: end link own module not tested'),
    (B, "            if not model.is_exempt(pa, pb) and parts_overlap(pa, pb)]",
        "            if parts_overlap(pa, pb)]", 'new: end link exemptions ignored'),
    # ---- numbers, information, verdict (fable 81-90) ----
    (C, "    planned = sum(1 for got in placement.pairs.values() if len(got) == 1) if placement else 0",
        "    planned = sum(1 for got in placement.pairs.values() if len(got) >= 1) if placement else 0",
        'fable 81 a pair with two links counted'),
    (C, "    elif arm.model is None:\n        end = END_LINK_NOT_MEASURED", "    elif False:\n        end = END_LINK_NOT_MEASURED",
        'fable 82 end link number without a model'),
    (C, "               'failed': [r.code for r in reasons if r.numbers.get('record') == k]}",
        "               'failed': []}", 'fable 83 information: failed codes dropped'),
    (C, "            row['reason'] = (L.get('reason') or '')[:300]", "            row['reason'] = ''",
        'fable 84 information: refusal reason dropped'),
    (C, "    verdict = FAIL if failures else NOT_CHECKED if unknown else PASS",
        "    verdict = PASS", 'fable 85 verdict always PASS'),
    (C, "    verdict = FAIL if failures else NOT_CHECKED if unknown else PASS",
        "    verdict = FAIL if failures else PASS if unknown else PASS", 'new: NOT CHECKED reads as PASS'),
    (C, "NOT_CHECKED_CODES = ('R1 URDF not verified', 'R1 run record missing')",
        "NOT_CHECKED_CODES = ()", 'new: unknowns read as failures'),
    (C, "    if arm.model is not None:\n        placement = place_links(arm)",
        "    if arm.model is not None and not reasons:\n        placement = place_links(arm)",
        'fable 86 geometry skipped once an early step fails'),
]


def setup():
    if os.path.isdir(MUT):
        shutil.rmtree(MUT)
    os.makedirs(MUT)
    for name in os.listdir(REPO):
        if name in ('checker', '.git'):
            continue
        os.symlink(os.path.join(REPO, name), os.path.join(MUT, name))
    shutil.copytree(os.path.join(REPO, 'checker'), os.path.join(MUT, 'checker'),
                    ignore=shutil.ignore_patterns('__pycache__'))


def pristine(f):
    with open(os.path.join(REPO, 'checker', 'rule1_builds', f)) as fh:
        return fh.read()


def run_tests():
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1')
    p = subprocess.run([sys.executable, '-I', '-m', 'unittest', 'discover', '-f', '-s',
                        'checker/rule1_builds', '-t', '.'], cwd=MUT, env=env,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True)
    first = ''
    for line in p.stdout.splitlines():
        if line.startswith(('FAIL:', 'ERROR:')):
            first = line.split('(')[0].strip()
            break
    return p.returncode, first


def main():
    lo = int(sys.argv[1]) if len(sys.argv) > 1 else 0
    hi = int(sys.argv[2]) if len(sys.argv) > 2 else len(M)
    setup()
    survived, skipped = [], []
    for i, (f, old, new, what) in enumerate(M[lo:hi], lo):
        text = pristine(f)
        for g in (C, B, P):
            with open(os.path.join(RULE, g), 'w') as fh:
                fh.write(pristine(g))
        if text.count(old) != 1:
            skipped.append(i)
            print('%02d SKIP (%d matches) %s' % (i, text.count(old), what), flush=True)
            continue
        with open(os.path.join(RULE, f), 'w') as fh:
            fh.write(text.replace(old, new))
        rc, first = run_tests()
        if rc == 0:
            survived.append(what)
        print('%02d %-8s %s%s' % (i, 'SURVIVED' if rc == 0 else 'killed', what,
                                  '' if rc == 0 else '   [' + first + ']'), flush=True)
    print('run %d, killed %d, survived %d, skipped %d' % (
        hi - lo - len(skipped), hi - lo - len(skipped) - len(survived), len(survived),
        len(skipped)))
    for s in survived:
        print('  survivor: %s' % s)
    print('not applicable (logic moved or removed): %d groups' % len(NA))
    for k, why in NA:
        print('  %s: %s' % (k, why))


if __name__ == '__main__':
    main()
