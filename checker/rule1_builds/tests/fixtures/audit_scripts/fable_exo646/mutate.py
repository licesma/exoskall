"""EXO-646 mutation run on rule 1 at ea240ee (scratch copy /tmp/exo646/mut).

Each mutation is one textual edit of check.py, link_body.py or provenance.py; the rule's own
tests are run on it (failfast). KILLED = a test fails or errors; SURVIVED = all 63 pass.
    python3 -I mutate.py [first] [last]
"""
import os
import subprocess
import sys
import time

MUT = '/tmp/exo646/mut'
PRISTINE = '/tmp/exo646/pristine'
RULE = os.path.join(MUT, 'checker', 'rule1_builds')
C, B, P = 'check.py', 'link_body.py', 'provenance.py'

M = [
    # ---- constants ----
    (C, "CONNECT_TOL_MM = 1e-3 ", "CONNECT_TOL_MM = 1e-2 ", 'CONNECT_TOL_MM 1e-3 -> 1e-2'),
    (C, "CONNECT_TOL_MM = 1e-3 ", "CONNECT_TOL_MM = 0.4 ", 'CONNECT_TOL_MM 1e-3 -> 0.4'),
    (C, "TANGENT_TOL_DEG = 0.5 ", "TANGENT_TOL_DEG = 5.0 ", 'TANGENT_TOL_DEG 0.5 -> 5'),
    (C, "TANGENT_TOL_DEG = 0.5 ", "TANGENT_TOL_DEG = 89.0 ", 'TANGENT_TOL_DEG 0.5 -> 89'),
    (C, "SECTION_TOL_DEG = 0.1 ", "SECTION_TOL_DEG = 1.0 ", 'SECTION_TOL_DEG 0.1 -> 1'),
    (C, "SECTION_TOL_DEG = 0.1 ", "SECTION_TOL_DEG = 29.0 ", 'SECTION_TOL_DEG 0.1 -> 29'),
    (C, "CONNECT_OVERLAP_MM = 0.5 ", "CONNECT_OVERLAP_MM = 0.05 ", 'CONNECT_OVERLAP_MM 0.5 -> 0.05'),
    (C, "CONNECT_OVERLAP_MM = 0.5 ", "CONNECT_OVERLAP_MM = 3.0 ", 'CONNECT_OVERLAP_MM 0.5 -> 3'),
    (C, "CONNECT_OVERLAP_MM = 0.5 ", "CONNECT_OVERLAP_MM = 6.0 ", 'CONNECT_OVERLAP_MM 0.5 -> 6'),
    (C, "FRAME_TOL = 1e-6 ", "FRAME_TOL = 1e-1 ", 'FRAME_TOL 1e-6 -> 0.1'),
    (C, "FRAME_TOL = 1e-6 ", "FRAME_TOL = 1.9 ", 'FRAME_TOL 1e-6 -> 1.9'),
    (C, "PLATE_SEAT_TOL_MM = 0.1 ", "PLATE_SEAT_TOL_MM = 0.9 ", 'PLATE_SEAT_TOL_MM 0.1 -> 0.9'),
    (C, "PLATE_SEAT_TOL_MM = 0.1 ", "PLATE_SEAT_TOL_MM = 2.0 ", 'PLATE_SEAT_TOL_MM 0.1 -> 2'),
    # ---- step 1 ----
    (C, "if d.get('status') not in PLAN_STATUSES or not d.get('modules') or d.get('links') is None:",
        "if not d.get('modules') or d.get('links') is None:", 'step 1: status not read'),
    (C, "if d.get('status') not in PLAN_STATUSES or not d.get('modules') or d.get('links') is None:",
        "if d.get('status') not in PLAN_STATUSES or d.get('links') is None:", 'step 1: modules not read'),
    (C, "if d.get('status') not in PLAN_STATUSES or not d.get('modules') or d.get('links') is None:",
        "if d.get('status') not in PLAN_STATUSES or not d.get('modules'):", 'step 1: link list not read'),
    (C, "    if arm.urdf_mismatch:", "    if False:", 'step 1: URDF mismatch not reported'),
    # ---- step 2 ----
    (C, "    if rescued_by_seed(arm.dump):", "    if False:", 'step 2: rescue not reported'),
    (C, "    if crashes:", "    if False:", 'step 2: crash not reported'),
    (C, "    if arm.timeout_s:", "    if False:", 'step 2: timeout not reported'),
    (P, "return bool(seed.get('crash_without_seed') or seed.get('events'))",
        "return bool(seed.get('crash_without_seed'))", 'rescued: events not read'),
    (P, "return bool(seed.get('crash_without_seed') or seed.get('events'))",
        "return bool(seed.get('events'))", 'rescued: crash_without_seed not read'),
    (P, "f.get('kind') == 'crash' and\n               f.get('where') != SEED_CRASH_WHERE]",
        "f.get('kind') == 'crash']", 'crash: the seed record counted as a crash'),
    (P, "crashed = (dump.get('status') == 'crash' or bool((dump.get('solve') or {}).get('crashes'))",
        "crashed = (bool((dump.get('solve') or {}).get('crashes'))", 'crash: status crash not read'),
    (P, "crashed = (dump.get('status') == 'crash' or bool((dump.get('solve') or {}).get('crashes'))",
        "crashed = (dump.get('status') == 'crash'", 'crash: solve.crashes not read'),
    (P, "               or bool(records))", "               )", 'crash: failure list records not read'),
    (P, "tried is None or total is None or tried < total or dump.get('status') == 'partial'",
        "tried is None or total is None or tried > total or dump.get('status') == 'partial'",
        'search_stopped: tried < total flipped'),
    (P, "or tried < total or dump.get('status') == 'partial'", "or tried < total",
        'search_stopped: status partial not read'),
    (P, "            or bool(solve.get('stopped_by_budget')))", "            )",
        'search_stopped: stopped_by_budget not read'),
    (P, "    if dump.get('status') not in PLAN_STATUSES or not dump.get('modules'):", "    if False:",
        'provenance: never "no plan"'),
    (P, "'counts_in_headline': label != 'no plan' and not rescued and not crashed}",
        "'counts_in_headline': label != 'no plan' and not rescued}", 'provenance: a crash counts in the headline'),
    (P, "'counts_in_headline': label != 'no plan' and not rescued and not crashed}",
        "'counts_in_headline': not rescued and not crashed}", 'provenance: no plan counts in the headline'),
    # ---- step 3 ----
    (C, "    diffs = module_differences(d['module']) if d.get('module') else \\\n        ['the dump gives no module dimensions']",
        "    diffs = module_differences(d['module']) if d.get('module') else []",
        'step 3: a dump without a module record passes'),
    (C, "    if not diffs:\n        return []\n    return [Reason('R1 module dimensions differ from the doc'",
        "    if True:\n        return []\n    return [Reason('R1 module dimensions differ from the doc'",
        'step 3: module differences not reported'),
    (C, "    if not d.get('modules'):\n        return []\n    diffs", "    diffs",
        'step 3: judged without modules too'),
    # ---- step 4 ----
    (C, "    if n == joints:\n        return []", "    if n >= joints:\n        return []", 'step 4: more modules than joints pass'),
    (C, "    if n == joints:\n        return []", "    if n <= joints:\n        return []", 'step 4: fewer modules than joints pass'),
    # ---- placement ----
    (C, "return ia is not None and ib == ia + 1 and ib < len(arm.entry['arm_joints'])",
        "return ia is not None and ib is not None and ib >= ia + 1 and ib < len(arm.entry['arm_joints'])",
        'consecutive: ib >= ia + 1'),
    (C, "return ia is not None and ib == ia + 1 and ib < len(arm.entry['arm_joints'])",
        "return ia is not None and ib == ia + 1", 'consecutive: a module beyond the arm joints accepted'),
    (C, "return ia is not None and ib == ia + 1 and ib < len(arm.entry['arm_joints'])",
        "return ia is not None and ib is not None and ib < len(arm.entry['arm_joints'])",
        'consecutive: any two modules'),
    # ---- step 5 ----
    (C, "    out = []\n    for s in links:\n        if s.between:\n            continue",
        "    out = []\n    return out\n    for s in links:\n        if s.between:\n            continue",
        'step 5: returns early'),
    # ---- step 6 ----
    (C, "        if not got:\n            out.append(Reason('R1 link refused' if refused else 'R1 link missing',",
        "        if False:\n            out.append(Reason('R1 link refused' if refused else 'R1 link missing',",
        'step 6: an empty pair not reported'),
    (C, "        elif len(got) > 1:", "        elif len(got) > 2:", 'step 6: two links on a pair pass'),
    (C, "Reason('R1 link refused' if refused else 'R1 link missing',",
        "Reason('R1 link missing' if refused else 'R1 link refused',", 'step 6: refused and missing swapped'),
    (C, "    refused = [L['name'] for L in refused_links(arm.dump)]", "    refused = []",
        'step 6: refusals not read'),
    # ---- step 7 ----
    (C, "            for s in links if s.problems]", "            for s in links if False]", 'step 7: problems not reported'),
    (C, "    found = (centre_line_continuous(L),                        # a\n", "    found = (\n", 'step 7: a deleted'),
    (C, "             no_sharp_corner(L),                               # b\n", "", 'step 7: b deleted'),
    (C, "             section_as_planned(L),                            # c\n", "", 'step 7: c deleted'),
    (C, "             material_joins_pad_to_plate(L, model, ia),        # d\n", "", 'step 7: d deleted'),
    (C, "             plate_frame_is_a_rotation(L),                     # e\n", "", 'step 7: e deleted'),
    (C, "             plate_seats_on_stator(L, model, ib),              # f\n", "", 'step 7: f deleted'),
    (C, "             pad_on_rotor_face(L),                             # g\n", "", 'step 7: g deleted'),
    (C, "             clear_of_landing_module(L, model, ib))            # h\n", "             )\n", 'step 7: h deleted'),
    (C, "link_body.centre_line_gaps(L) if g > CONNECT_TOL_MM]", "link_body.centre_line_gaps(L) if g > 1e9]",
        'a: gaps never reported (arcs still)'),
    (C, "link_body.arc_radius_errors(L) if e > CONNECT_TOL_MM]", "link_body.arc_radius_errors(L) if e > 1e9]",
        'a: arc radius never reported (gaps still)'),
    (B, "            for key in ('p0', 'pm', 'p1'):", "            for key in ('pm',):", 'a: arc p0 and p1 not measured'),
    (B, "            for key in ('p0', 'pm', 'p1'):", "            for key in ('p0', 'p1'):", 'a: arc pm not measured'),
    (C, "        if kind == 'line' and a1 - a0 > SECTION_TOL_DEG:", "        if False:", 'c: "turns with no recorded roll" branch off'),
    (C, "        elif max(a0, a1) > SECTION_TOL_DEG:", "        elif False:", 'c: "stands off the planned one" branch off'),
    (C, "        elif max(a0, a1) > SECTION_TOL_DEG:", "        elif a0 > SECTION_TOL_DEG:", 'c: only the start of a segment compared'),
    (B, "math.degrees(math.acos(max(-1.0, min(1.0, abs(dot(u, v))))))", "math.degrees(math.acos(max(-1.0, min(1.0, dot(u, v)))))",
        'c: a normal and its opposite no longer one section'),
    (C, "    if link_body.pad_joins_plate(joins):", "    if True:", 'd: never reported'),
    (B, "return joins['pad_plate'] or (joins['pad_ribbon'] and joins['ribbon_plate'])",
        "return joins['pad_plate'] or (joins['pad_ribbon'] or joins['ribbon_plate'])", 'd: one ribbon join is enough'),
    (B, "return joins['pad_plate'] or (joins['pad_ribbon'] and joins['ribbon_plate'])",
        "return joins['pad_ribbon'] and joins['ribbon_plate']", 'd: pad to plate directly not accepted'),
    (B, "return joins['pad_plate'] or (joins['pad_ribbon'] and joins['ribbon_plate'])",
        "return joins['pad_plate'] or joins['ribbon_plate']", 'd: the pad to ribbon join not needed'),
    (C, "    if err <= FRAME_TOL and abs(det - 1.0) <= FRAME_TOL:", "    if err <= FRAME_TOL:", 'e: determinant not read'),
    (C, "    if err <= FRAME_TOL and abs(det - 1.0) <= FRAME_TOL:", "    if abs(det - 1.0) <= FRAME_TOL:", 'e: orthonormality not read'),
    (C, "    if off <= PLATE_SEAT_TOL_MM:", "    if True:", 'f: never reported'),
    (B, "    for a in ins['angles_deg']:\n        at =", "    for a in ins['angles_deg'][:1]:\n        at =", 'f: one insert only'),
    (C, "    if abs(z) <= CONNECT_TOL_MM:", "    if z <= CONNECT_TOL_MM:", 'g: a pad below the rotor face passes'),
    (C, "    if abs(z) <= CONNECT_TOL_MM:", "    if z >= -CONNECT_TOL_MM:", 'g: a pad above the rotor face passes'),
    (C, "    if not hits:\n        return None", "    if True:\n        return None", 'h: never reported'),
    (B, "if p.name in ('%s.stator' % lab, '%s.joint_stop' % lab)]", "if p.name in ('%s.stator' % lab,)]", 'h: joint stop not tested'),
    (B, "if p.name in ('%s.stator' % lab, '%s.joint_stop' % lab)]", "if p.name in ('%s.joint_stop' % lab,)]", 'h: stator not tested'),
    (B, "        targets = module_parts + ([below] if below is not None and pa.role != 'plate' else [])",
        "        targets = module_parts", 'h: actuator below the plate not tested'),
    (B, "    z0, z1 = box['z'][0] - mo, M['stator_z'][0] - plate_t", "    z0, z1 = box['z'][0] - mo, M['stator_z'][0]",
        'h: actuator box up to the stator underside (plate slab included)'),
    # ---- step 8 ----
    (C, "    if E.get('status') != 'planned':\n        return [Reason('R1 end link refused'", "    if False:\n        return [Reason('R1 end link refused'",
        'step 8: refusal not reported'),
    (C, "    if arm.model.end_link is None or arm.model.end_attach != last:", "    if arm.model.end_link is None:",
        'step 8: any rotor accepted'),
    (C, "    last = len(arm.entry['arm_joints']) - 1\n    if arm.model.end_link", "    last = arm.model.n - 1\n    if arm.model.end_link",
        'step 8: last module, not last corpus joint (scorer-3)'),
    (C, "problems = [p for p in (pad_on_rotor_face(E), mount_on_pad(E)) if p is not None]",
        "problems = [p for p in (mount_on_pad(E),) if p is not None]", 'step 8: end link pad not tested'),
    (C, "problems = [p for p in (pad_on_rotor_face(E), mount_on_pad(E)) if p is not None]",
        "problems = [p for p in (pad_on_rotor_face(E),) if p is not None]", 'step 8: mount not tested'),
    (C, "    if m is None:\n        return Problem('the end link has no mount block', {})", "    if m is None:\n        return None",
        'step 8: an end link without a mount block passes'),
    (C, "    if gap <= CONNECT_TOL_MM and overhang <= CONNECT_TOL_MM:", "    if gap <= CONNECT_TOL_MM:", 'step 8: overhang not read'),
    (C, "    if gap <= CONNECT_TOL_MM and overhang <= CONNECT_TOL_MM:", "    if overhang <= CONNECT_TOL_MM:", 'step 8: gap not read'),
    # ---- numbers, information, verdict ----
    (C, "planned = sum(1 for got in joint_pairs(arm, links).values() if len(got) == 1)",
        "planned = sum(1 for got in joint_pairs(arm, links).values() if len(got) >= 1)", 'numbers: a pair with two links counted'),
    (C, "end = END_LINK_INVALID if (arm.model is None or end_reasons) else END_LINK_VALID",
        "end = END_LINK_INVALID if end_reasons else END_LINK_VALID", 'numbers: end link valid without a model'),
    (C, "            row['connected'] = s.between and not s.problems", "            row['connected'] = True",
        'information: connected always True'),
    (C, "            row['reason'] = (L.get('reason') or '')[:300]", "            row['reason'] = ''",
        'information: refusal reason dropped'),
    (C, "    return RuleResult(RULE, TITLE, FAIL if reasons else PASS, reasons,", "    return RuleResult(RULE, TITLE, PASS, reasons,",
        'verdict: always PASS'),
    (C, "    if arm.model is not None:                   # a plan for this URDF: measure its geometry",
        "    if arm.model is not None and not reasons:", 'check: geometry skipped once steps 1 to 3 fail'),
]


def restore():
    for f in (C, B, P):
        with open(os.path.join(PRISTINE, f)) as fh:
            t = fh.read()
        with open(os.path.join(RULE, f), 'w') as fh:
            fh.write(t)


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
    survived = []
    for i, (f, old, new, what) in enumerate(M[lo:hi], lo):
        restore()
        with open(os.path.join(RULE, f)) as fh:
            t = fh.read()
        if t.count(old) != 1:
            print('%02d SKIP (%d matches) %s: %s' % (i, t.count(old), f, what), flush=True)
            continue
        with open(os.path.join(RULE, f), 'w') as fh:
            fh.write(t.replace(old, new))
        t0 = time.time()
        rc, first = run_tests()
        if rc == 0:
            survived.append(i)
        print('%02d %-8s %-12s %s%s' % (i, 'SURVIVED' if rc == 0 else 'killed', f, what,
                                       '' if rc == 0 else '   [' + first + ']'), flush=True)
    restore()
    print('survived: %s of %d run' % (survived, hi - lo))


if __name__ == '__main__':
    main()
