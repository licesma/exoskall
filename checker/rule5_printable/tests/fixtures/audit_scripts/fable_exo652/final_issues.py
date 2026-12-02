import json, subprocess, re
K = '/Users/esteban/.knuth/bin/knuth-issues'
CWD = '/Users/esteban/repos/exo'
def wc(s): return len(s.split())
def run(*a): return subprocess.run([K] + list(a), capture_output=True, text=True, cwd=CWD).stdout
rows = [l for l in open('/tmp/exo652/scratch/parity.out') if l.startswith('| gen-')]
n_cmp = sum(1 for l in rows if l.rstrip().endswith(('same |', 'numbers |')))
n_diff = sum(1 for l in rows if l.rstrip().endswith('numbers |'))
print('parity rows', len(rows), 'compared', n_cmp, 'numbers differ', n_diff)

E = """Commit 369c29d, scratch copy: one textual mutation at a time, rule 5's 32 tests.

## Result
58 mutations: 22 caught.
- Knock-outs (each sub-check emptied, only the first part judged, no end link): 8 of 8 caught, as the builder says.
- Thresholds and single bounds: 14 of 50 caught.

## Survivors
- Thresholds: WEB_MIN 2.9; BEND_R_MIN 10 (and its test deleted); BEND_WALL_MIN 4.5; BEND_TURN_MAX 100; SECTION 10 x 3; INSERT_HEAD_CLEAR 0; MEAS_TOL 1e-3; OUTLINE_AGREE_TOL 1.0; FLUSH_TOL 0.5.
- Rings: ribbon leaving the pad face; own stop block; sector_distance's radial branch; rotor side rings never fail; pad chord outline ignored; pad outline not compared; mating face not measured.
- Heads: rotor head r 2.75; insert head top 0.5 mm only; first insert only; own pad, stop, insert heads exempt.
- Outline, web: either direction of gap(); inside test back on the polygon (the R5-04 fix); the web's negative signs.
- Bends: thickness term of the reach; the planner's n0 for the transported section.
- Four are equivalent for the verdict (module constants: opening bound, insert to insert, counterbore to counterbore, rotor side rim).

## Tests that kill most
Run (EXO-682, EXO-683): web 2.95 on one face; arc r 14; sections 24.9 x 8, 25 x 7.8; pad chord at x 16.0, 16.2; stop r_in 13; pad z [0, 6.5]; mount slots 2.9.
Not run: YAM link_45 width 52.2 (wall 4.9); an arc's n0 turned 90 deg; xarm6 as planned pinned.

## Untested code
No test has a pad outline (parts.py 53-66). test_R5_25's fixture is inconsistent (EXO-682 item 1).

## Parity
%d arms, the new gen-v3 YAM included: verdicts and codes the same; ring_min_mm differs on %d, each an own stop block ring, 7.4 exact against 7.4000 to 7.4009: a fix. gen-v3 YAM: PASS, end link 2.1, as scorer-3.
""" % (n_cmp, n_diff)
assert '—' not in E
print('E words', wc(E))
eid = None
if wc(E) <= 300:
    json.dump({"title": "EXO-652 detail: rule 5 mutation run, missing tests, parity",
               "description": "58 mutations of rule 5 against its tests: catch rate, survivors, tests to add; parity judged.",
               "body_md": E, "parent": "EXO-652"}, open('/tmp/exo652/scratch/childE.json', 'w'))
    out = run('create', '@/tmp/exo652/scratch/childE.json')
    m = re.search(r'"id": "(EXO-\d+)"', out)
    eid = m.group(1) if m else None
    print('created', eid, out[:80])

# EXO-682 item 8: say that rule 1 catches it
cur = run('get', 'EXO-682'); open('/tmp/exo652/scratch/682.cur.json', 'w').write(cur)
b = json.loads(cur)['result']['body_md']
old8 = b[b.index('8. **An arc'):]
new8 = "8. **An arc's `r` field is believed** (bends.py 33): PiPER link_56 arc scaled to r 10, `r` left 15: PASS; rule 1 fails it.\n"
b2 = b.replace(old8, new8)
print('682 words', wc(b2))
if wc(b2) <= 300:
    json.dump({'body_md': b2}, open('/tmp/exo652/scratch/682.chg.json', 'w'))
    print(run('update', 'EXO-682', '@/tmp/exo652/scratch/682.chg.json', '--expected', '@/tmp/exo652/scratch/682.cur.json')[:60])

M = """## Job
Check `checker/rule5_printable/` at 369c29d. Detail: EXO-682 (false passes), EXO-683 (false fails), EXO-703 (owner choices), EXO-694 (code reading), %s (mutations, parity).

## Verdict (Fable, 2026-12-01)
Ready after small fixes, plus owner decisions. check.py reads as the rule; no regression against scorer-3.

## Must fix (wrong verdicts)
1. End link ring measured on `mount.outline_xy`, solid is `pieces_xy`: gen-v2 YAM's 1.90 mm fault PASSES with outline_xy deleted or widened.
2. A dowel pin concentric with a flange hole passes; a flange hole without bounds is dropped (rings.py 134-135).
3. A 1.0 mm landing plate passes rules 1 and 5 (PiPER link_12).
4. No printed part gives PASS; should be NOT CHECKED.
5. A wrong joint label raises KeyError (parts.py 131).

## Should fix
- Owner: lite6, xarm6, xarm7 fail on 0.00012 mm; FANUC and Z1 fail only on a cover by another body, gone 20 deg away; section 25 x 7.8 is not his.
- `Outline.gap` samples too little; an arc's `r` field is believed (rule 1 catches it).
- Tests: 58 mutations, 22 caught (8 of 8 knock-outs, 14 of 50 thresholds and bounds).

## Parity
%d arms: verdicts and codes the same; ring_min_mm differs on %d (exact stop distance): a fix.

## Builder's four questions
1. Counterbore wall: not at 2.0 (it has 1.000 to the centre hole by design); 2.0 from the hole plus a named 1.0 wall: r 15 still fails.
2. Own plate round a head: the build cuts it as it cuts the ribbon; exempt both or neither.
3. Outlines disagree: NOT CHECKED.
4. 135 deg cap: information, not rule 5.

## Unverified
No verdict flip shown for gap() or a label; plan level only.
""" % (eid or 'child issue pending', n_cmp, n_diff)
assert '—' not in M
print('main words', wc(M))
if wc(M) <= 300 and eid:
    cur = run('get', 'EXO-652'); open('/tmp/EXO-652.json', 'w').write(cur)
    json.dump({'body_md': M}, open('/tmp/change652.json', 'w'))
    out = run('update', 'EXO-652', '@/tmp/change652.json', '--expected', '@/tmp/EXO-652.json')
    print(out[:60], '| status', json.loads(out)['result']['results'][0].get('status') if out.startswith('{"ok": true') else '?')
