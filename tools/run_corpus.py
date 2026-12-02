"""EXO-535: plan and score every corpus arm with one planner version and criteria v0.

    python3 -I tools/run_corpus.py --planner-root /tmp/exo535/gen-v0 --planner-tag gen-v0 \
        --out scores/gen-v0__criteria-v0 --phase all [--jobs 5] [--arms a,b]

Phases (each can be re-run alone; `score` and `summary` never re-plan):
  plan     `tools/plan_dump.py` per arm, in parallel processes, each with the planner's own
           time budget (--budget, passed to plan_dump) and a hard wall-clock limit (--hard);
           a run killed at the hard limit keeps the best plan it wrote and is marked TIMEOUT,
           a named failure of rule 1, never a silent skip;
  score    `tools/score_arm.py` per arm, in parallel processes, with its own limit (--score-hard);
  summary  `<out>/summary.md` from the scorecards.
The planner root must be an export of a tag (`git archive <tag> | tar -x -C <dir>`).
Arms run: every in-scope corpus arm plus the development arm (YAM); out-of-scope arms are
listed in the summary and not run. Seeds are fixed in the two tools.
"""
import argparse
import json
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..'))


def arms_of(corpus, only=None):
    """The corpus arms, in the order `only` lists them when it is given."""
    by = dict((a['key'], a) for a in corpus['arms'])
    if only:
        return [by[k] for k in only if k in by]
    return list(corpus['arms'])


def run_one(cmd, log_path, hard):
    t0 = time.time()
    with open(log_path, 'w') as log:
        p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, cwd=REPO)
        try:
            rc = p.wait(timeout=hard)
            killed = False
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()
            rc, killed = None, True
    return {'returncode': rc, 'killed_at_s': (time.time() - t0) if killed else None,
            'wall_s': time.time() - t0, 'hard_limit_s': hard, 'cmd': cmd}


def phase_plan(a, corpus_path, arms):
    dumps = os.path.join(a.out, 'dumps')
    logs = os.path.join(a.out, 'logs')
    os.makedirs(dumps, exist_ok=True)
    os.makedirs(logs, exist_ok=True)

    def job(e):
        key = e['key']
        cmd = [sys.executable, '-I', os.path.join(HERE, 'plan_dump.py'),
               '--planner-root', a.planner_root, '--planner-tag', a.planner_tag,
               '--corpus', corpus_path, '--arm', key, '--budget', str(a.budget),
               '--out', os.path.join(dumps, key + '.plan.json')]
        print('plan  %-20s start' % key, flush=True)
        r = run_one(cmd, os.path.join(logs, key + '.plan.log'), a.hard)
        r['arm'] = key
        with open(os.path.join(dumps, key + '.run.json'), 'w') as fh:
            json.dump(r, fh, indent=1)
        print('plan  %-20s %s in %.0f s' % (key, 'TIMEOUT' if r['killed_at_s'] else
                                            'rc %s' % r['returncode'], r['wall_s']), flush=True)
        return r
    todo = [e for e in arms if e.get('in_scope')]
    if a.skip_done:
        todo = [e for e in todo if not os.path.isfile(os.path.join(dumps, e['key'] + '.run.json'))]
    with ThreadPoolExecutor(max_workers=a.jobs) as ex:
        list(ex.map(job, todo))


def phase_score(a, corpus_path, arms):
    meshes = dict(x.split('=', 1) for x in a.robot_meshes)
    dumps = a.dumps or os.path.join(a.out, 'dumps')
    logs = os.path.join(a.out, 'logs')
    os.makedirs(logs, exist_ok=True)

    def job(e):
        key = e['key']
        dump = os.path.join(dumps, key + '.plan.json')
        if not os.path.isfile(dump):
            print('score %-20s no dump' % key, flush=True)
            return None
        cmd = [sys.executable, '-I', os.path.join(HERE, 'score_arm.py'), '--dump', dump,
               '--corpus', corpus_path, '--arm', key,
               '--out', os.path.join(a.out, key + '.json')]
        if a.out_v1:
            os.makedirs(a.out_v1, exist_ok=True)
            cmd += ['--out-v1', os.path.join(a.out_v1, key + '.json')]
        if key in meshes:
            cmd += ['--robot-meshes', meshes[key]]
        runp = os.path.join(dumps, key + '.run.json')
        if os.path.isfile(runp):
            with open(runp) as fh:
                run = json.load(fh)
            if run.get('killed_at_s'):
                cmd += ['--timeout-s', '%.0f' % run['killed_at_s']]
        print('score %-20s start' % key, flush=True)
        r = run_one(cmd, os.path.join(logs, key + '.score.log'), a.score_hard)
        if r['killed_at_s'] or r['returncode'] != 0:
            stub = {'arm': key, 'verdict': 'FAILED', 'scorer_failed': True,
                    'reasons': ['scorer %s' % ('timeout at %.0f s' % r['killed_at_s']
                                               if r['killed_at_s'] else
                                               'exit %s (see logs/%s.score.log)'
                                               % (r['returncode'], key))],
                    'reason_codes': ['scorer failure'], 'popularity_rank':
                    e.get('popularity_rank'), 'headline': e.get('headline'), 'set': e.get('set')}
            for d_ in [a.out] + ([a.out_v1] if a.out_v1 else []):
                with open(os.path.join(d_, key + '.json'), 'w') as fh:
                    json.dump(stub, fh, indent=1)
        print('score %-20s %s in %.0f s' % (key, 'TIMEOUT' if r['killed_at_s'] else
                                            'rc %s' % r['returncode'], r['wall_s']), flush=True)
        return r
    todo = [e for e in arms if e.get('in_scope')]
    if a.skip_done:
        todo = [e for e in todo if not os.path.isfile(os.path.join(a.out, e['key'] + '.json'))]
    with ThreadPoolExecutor(max_workers=a.jobs) as ex:
        list(ex.map(job, todo))


# ---------------- scorer checker-1: the checker package (EXO-846) ----------------
# The rules are the package's (checker/, EXO-613): this runner only calls checker/run.py, one
# process per arm and part, and merges the two parts with the package's own arm_verdict. The
# package is run from an EXPORT of a commit (--checker-root, `git archive <commit> checker arms
# yam`), like the planners, so a card says which checker judged it.

def _checker_commit(root):
    p = os.path.join(root, 'COMMIT')
    if os.path.isfile(p):
        with open(p) as fh:
            return fh.read().strip()
    return 'working tree (%s)' % root


def _generator_commit(dump):
    """The planner commit a dump was planned at: its tag's commit, else the hexadecimal suffix
    of its export directory (e.g. gen-v4-cand-2dd0880), else unknown."""
    pl = dump.get('planner') or {}
    tag, root = pl.get('tag') or '', os.path.basename((pl.get('root') or '').rstrip('/'))
    suffix = root.rsplit('-', 1)[-1] if '-' in root else ''
    if len(suffix) >= 7 and all(ch in '0123456789abcdef' for ch in suffix):
        return suffix
    try:
        return subprocess.check_output(['git', '-C', REPO, 'rev-parse', '--short',
                                        '%s^{commit}' % tag], stderr=subprocess.DEVNULL,
                                       text=True).strip()
    except Exception:
        return 'unknown (%s)' % (root or tag)


def _dump_search(dump):
    """The search record of a dump, for the tables (information, the checker reads its own);
    a gen-v4 search that stopped early on a passing plan is not 'stopped by budget'."""
    sys.path.insert(0, HERE)
    import score_arm as S
    prov = S.provenance(dump)
    solve = dump.get('solve') or {}
    if solve.get('early_stop') and not solve.get('stopped_by_budget'):
        prov['cut_short'] = False
        prov['label'] = prov['label'].split(',')[0] + ', stopped early on a passing plan'
        prov['search']['stopped_by_budget'] = False
        prov['search']['early_stop'] = solve.get('early_stop')
    return prov


def merge_checker_cards(root, key, parts, dump, e):
    """One card from the checker's partial cards (rules 1, 2, 3, 5 and rule 4 alone), the arm
    verdict by checker.common.results.arm_verdict over the five results."""
    if root not in sys.path:
        sys.path.insert(0, root)
    from checker.common.results import Reason, RuleResult, arm_verdict
    rules, times, results, errors = {}, {}, [], []
    base = None
    for c in parts:
        base = base or c
        for k, r in c['rules'].items():
            if r.get('verdict') == 'skipped':
                continue
            rules[k] = r
            times[k] = (c.get('time_s') or {}).get(k)
            if r['verdict'] == 'error':
                errors.append(k)
                continue
            results.append(RuleResult(r['rule'], r['title'], r['verdict'],
                                      [Reason(x['code'], x['text'], x.get('numbers'))
                                       for x in r.get('reasons') or []],
                                      r.get('numbers'), r.get('not_checked') or [],
                                      r.get('information')))
    verdict, not_judged = arm_verdict(results)
    if errors:
        verdict = 'ERROR'
    prov = _dump_search(dump)
    return {'format': base['format'], 'level': base['level'], 'scorer': 'checker-1',
            'checker_commit': _checker_commit(root), 'generator_commit': _generator_commit(dump),
            'arm': key,
            'generator': base.get('generator'), 'plan_status': base.get('plan_status'),
            'dump': os.path.relpath(base['dump'], REPO) if base['dump'].startswith(REPO)
            else base['dump'], 'urdf': base.get('urdf'), 'verdict': verdict,
            'not_judged': not_judged, 'errors': errors, 'rules': rules, 'time_s': times,
            'provenance': prov, 'set': e.get('set'), 'headline': e.get('headline'),
            'popularity_rank': e.get('popularity_rank'),
            'parts': 'rules 1, 2, 3, 5 in one checker/run.py process, rule 4 alone in another'}


def phase_check(a, corpus_path, arms):
    """Score stored dumps with the checker (scorer checker-1): per arm, checker/run.py with
    rules 1, 2, 3 and 5 (up to --jobs arms at a time), then rule 4 alone, one arm at a time, at
    its stored settings; the merged card in --out-v1."""
    root = os.path.abspath(a.checker_root)
    runner = os.path.join(root, 'checker', 'run.py')
    corpus = os.path.join(root, 'arms', 'corpus.json')
    dumps = a.dumps or os.path.join(a.out, 'dumps')
    out = a.out_v1
    raw = dict((k, os.path.join(out, 'raw', k)) for k in ('rules1235', 'rule4'))
    logs = os.path.join(out, 'logs')
    for d in list(raw.values()) + [logs]:
        os.makedirs(d, exist_ok=True)
    todo = [e for e in arms if e.get('in_scope') and
            os.path.isfile(os.path.join(dumps, e['key'] + '.plan.json'))]
    if a.skip_done:
        todo = [e for e in todo if not os.path.isfile(os.path.join(out, e['key'] + '.json'))]

    def part(e, which, rules):
        key = e['key']
        if os.path.isfile(os.path.join(raw[which], key + '.json')):
            return
        lock = None
        if which == 'rule4' and a.rule4_lock:
            import fcntl
            lock = open(a.rule4_lock, 'a')
            fcntl.flock(lock, fcntl.LOCK_EX)        # one rule 4 at a time, across runs
        cmd = [sys.executable, '-I', runner, '--dump',
               os.path.join(dumps, key + '.plan.json'), '--corpus', corpus, '--rules', rules,
               '--out', raw[which]]
        print('check %-20s rules %s start' % (key, rules), flush=True)
        r = run_one(cmd, os.path.join(logs, '%s.%s.log' % (key, which)), a.score_hard)
        print('check %-20s rules %s %s in %.0f s' % (key, rules, 'TIMEOUT' if r['killed_at_s']
                                                   else 'rc %s' % r['returncode'],
                                                   r['wall_s']), flush=True)
        if lock is not None:
            lock.close()
    with ThreadPoolExecutor(max_workers=a.jobs) as ex:
        list(ex.map(lambda e: part(e, 'rules1235', '1,2,3,5'), todo))
    for e in todo:
        part(e, 'rule4', '4')
        key = e['key']
        ps = [os.path.join(raw[w], key + '.json') for w in ('rules1235', 'rule4')]
        if not all(os.path.isfile(x) for x in ps):
            print('check %-20s no card (a part did not write one: see logs)' % key, flush=True)
            continue
        parts = []
        for x in ps:
            with open(x) as fh:
                parts.append(json.load(fh))
        with open(os.path.join(dumps, key + '.plan.json')) as fh:
            dump = json.load(fh)
        card = merge_checker_cards(root, key, parts, dump, e)
        with open(os.path.join(out, key + '.json') + '.tmp', 'w') as fh:
            json.dump(card, fh, indent=1, sort_keys=True, default=str)
        os.replace(os.path.join(out, key + '.json') + '.tmp', os.path.join(out, key + '.json'))
        print('check %-20s %s' % (key, card['verdict']), flush=True)


def phase_rederive(a, corpus_path, arms):
    """Stored scorecards brought to the owner's rule 1 of 2026-12-01 (score_arm.rederive_rule1):
    rule 1 recomputed from each dump, verdicts and provenance updated, nothing else re-run."""
    sys.path.insert(0, HERE)
    import score_arm as S
    dumps = a.dumps or os.path.join(a.out, 'dumps')
    for e in arms:
        key = e['key']
        p0 = os.path.join(a.out, key + '.json')
        p1 = os.path.join(a.out_v1, key + '.json') if a.out_v1 else None
        dp = os.path.join(dumps, key + '.plan.json')
        if not (os.path.isfile(p0) and os.path.isfile(dp)):
            continue
        with open(p0) as fh:
            c0 = json.load(fh)
        c1 = None
        if p1 and os.path.isfile(p1):
            with open(p1) as fh:
                c1 = json.load(fh)
        if c0.get('scorer_failed') or c0.get('scorer') != S.SCORER_VERSION:
            continue
        with open(dp) as fh:
            dump = json.load(fh)
        timeout = None
        rp = os.path.join(dumps, key + '.run.json')
        if os.path.isfile(rp):
            with open(rp) as fh:
                timeout = json.load(fh).get('killed_at_s')
        urdf = os.path.normpath(os.path.join(os.path.dirname(corpus_path), '..', e['urdf']))
        before = (c0.get('verdict'), c1.get('verdict') if c1 else None)
        S.rederive_rule1(c0, c1, dump, urdf, e, timeout)
        for pth, c in ((p0, c0), (p1, c1)):
            if c is not None:
                with open(pth + '.tmp', 'w') as fh:
                    json.dump(c, fh, indent=1, sort_keys=True)
                os.replace(pth + '.tmp', pth)
        print('rederive %-20s rule 1 %s; v0 %s -> %s; v1 %s -> %s' % (
            key, 'pass' if c0['rules']['1']['pass'] else 'FAIL', before[0], c0['verdict'],
            before[1], c1['verdict'] if c1 else None), flush=True)


def phase_stoponly(a, corpus_path, arms):
    """The stop-only bound beside rule 4 (score_arm.stops_only_bound) into each v1 card that
    has none yet, one arm at a time, in this process."""
    sys.path.insert(0, HERE)
    import score_arm as S
    meshes = dict(x.split('=', 1) for x in a.robot_meshes)
    dumps = a.dumps or os.path.join(a.out, 'dumps')
    for e in arms:
        key = e['key']
        p1 = os.path.join(a.out_v1, key + '.json')
        dp = os.path.join(dumps, key + '.plan.json')
        if not (os.path.isfile(p1) and os.path.isfile(dp)):
            continue
        with open(p1) as fh:
            c1 = json.load(fh)
        if c1.get('scorer_failed') or c1['rules']['4'].get('stops_only') is not None:
            continue
        with open(dp) as fh:
            dump = json.load(fh)
        urdf = os.path.normpath(os.path.join(os.path.dirname(corpus_path), '..', e['urdf']))
        t0 = time.time()
        b = S.stops_only_bound(dump, urdf, e, meshes.get(key))
        with open(p1) as fh:
            c1 = json.load(fh)              # re-read: another phase may have written it
        c1['rules']['4']['stops_only'] = b
        with open(p1 + '.tmp', 'w') as fh:
            json.dump(c1, fh, indent=1, sort_keys=True)
        os.replace(p1 + '.tmp', p1)
        print('stoponly %-20s %s in %.0f s' % (key, None if b is None else '%.3f' % b['C_pose'],
                                              time.time() - t0), flush=True)


def _load_cards(out, corpus):
    cards = {}
    for e in corpus['arms']:
        pth = os.path.join(out, e['key'] + '.json')
        if os.path.isfile(pth):
            with open(pth) as fh:
                cards[e['key']] = json.load(fh)
    return cards


def _mean(xs):
    xs = [x for x in xs if x is not None]
    return (sum(xs) / len(xs)) if xs else None


def _f(x, fmt='%.3f'):
    return '-' if x is None else fmt % x


def _row(e, c):
    if c is None:
        return '| %s | %s | NOT SCORED | | | | | | | | | | | | | |' % (
            e.get('popularity_rank') or '-', e['key'])
    if c.get('scorer_failed'):
        return '| %s | %s | FAILED (scorer) | | | | | | | | | | | | | %s |' % (
            e.get('popularity_rank') or '-', e['key'], c['reasons'][0])
    r, g = c['rules'], c['graded']

    def pf(k):
        return 'pass' if r[k]['pass'] else 'FAIL'
    codes = c.get('reason_codes', [])
    order = ['R1', 'R2', 'R3', 'R4', 'R5']
    first = sorted(codes, key=lambda x: (order.index(x[:2]) if x[:2] in order else 9, x))
    return ('| %s | %s | %s | %s | %s | %s %s/%s | %s | %s | %s/%s | %s | %s | %s | %s | %s | %s | %s |'
            % (e.get('popularity_rank') or '-', e['key'], c['verdict'], pf('1'),
               '%s (%s/%s/%s)' % (pf('2'), 'p' if r['2']['axes']['pass'] else 'F',
                                  'p' if r['2']['encoder']['pass'] else 'F',
                                  'p' if r['2']['end_mount']['pass'] else 'F'),
               pf('3'), r['3'].get('joints_full_range', 0), r['3'].get('joints_total', 0),
               pf('4'), pf('5'), g.get('links_planned'), g.get('links_needed'),
               _f(g.get('C_pos')), _f(g.get('C_pose')), _f(g.get('C_conf')),
               _f(g.get('C_task')),
               _f(g.get('collision_free_share')), _f(g.get('moving_mass_g'), '%.0f'),
               '; '.join(x[3:] for x in first[:3])))


HEAD = ('| rank | arm | verdict | R1 plans | R2 (axes/encoder/end mount) | R3 (joints full) | R4 | '
        'R5 | links | C_pos | C_pose | C_conf | C_task | '
        'coll-free poses | moving mass g | reasons (first three codes) |\n'
        '|---:|---|---|---|---|---|---|---|---|---:|---:|---:|---:|---:|---:|---|')


def write_summary(out, corpus, meta):
    cards = _load_cards(out, corpus)
    allc_ = [c for c in cards.values() if not c.get('scorer_failed')]
    arms = corpus['arms']
    head = [e for e in arms if e.get('headline')]
    ext = [e for e in arms if e.get('set') == 'test' and not e.get('headline')]
    dev = [e for e in arms if e.get('set') == 'development']
    hc = [cards.get(e['key']) for e in head]
    ok = [c for c in hc if c and not c.get('scorer_failed')]
    n_rep = sum(1 for c in hc if c and c.get('verdict') == 'REPRODUCED')
    L = []
    w = L.append
    w('<!-- Generated by tools/run_corpus.py --phase summary from the scorecards in this '
      'directory; do not edit by hand. -->')
    w('')
    w('# Baseline: generator %s, criteria v0, plan-level (EXO-535)' % meta['planner_tag'])
    w('')
    w('Criteria v0 (the five rules approved first, EXO-528) were replaced during the baseline '
      'run by criteria v1, the headline result: `../%s/summary.md`. This table is '
      'the same run scored with v0, kept for comparison.'
      % (meta.get('v1_dirname') or '%s__criteria-v1' % meta['planner_tag']))
    w('')
    w('**%d of %d reproduced** (headline set, plan-level: judged on the planner\'s geometry, '
      'no CAD, no print).' % (n_rep, len(head)))
    w('')
    for key, label in (('C_pos', 'End effector workspace coverage, position (C_pos)'),
                       ('C_pose', 'End effector workspace coverage, full pose (C_pose)'),
                       ('C_conf', 'Configuration coverage, same arm shape (C_conf)'),
                       ('C_task', 'Task coverage (C_task)'),
                       ('C_conf_cf', 'Configuration coverage without device collisions '
                                     '(C_conf_cf, rule 4 proxies)'),
                       ('C_pose_cf', 'Full pose coverage without device collisions '
                                     '(C_pose_cf, lower bound)')):
        vals = [(c['graded'].get(key), c['arm']) for c in ok
                if c['graded'].get(key) is not None]
        if vals:
            worst = min(vals)
            w('- %s: mean %.3f over %d headline arms, worst %.3f (%s).'
              % (label, _mean([v for v, _a in vals]), len(vals), worst[0], worst[1]))
        else:
            w('- %s: not evaluated.' % label)
    def only_end(c):
        codes = set(c.get('reason_codes', []))
        allowed = {'R2 no end mount', 'R2 encoder zero undefined (joint without a stop)',
                   'R3 last joint: no stop carrier'}
        if not codes <= allowed:
            return False
        last = c['rules']['2']['encoder']['joints'][-1]['module'] if \
            c['rules']['2']['encoder'].get('joints') else None
        return all(j['pass'] or j['module'] == last
                   for j in c['rules']['2']['encoder'].get('joints', []))
    w('')
    w('Headline arms that fail only on what gen-v0 builds for no arm (the end mount, and with '
      'it a stop and an encoder zero reference on the last joint): %d of %d.'
      % (sum(1 for c in ok if only_end(c)), len(head)))
    w('')
    w('Scored with: planner tag `%s` (export of the tag under %s), time budget %.0f s of '
      'process CPU time per arm (no new axis-sign combination started past it), hard '
      'wall-clock limit %.0f s per planner run, '
      'scorer limit %.0f s, %d parallel processes, Python %s.'
      % (meta['planner_tag'], meta['planner_root'], meta['budget_s'], meta['hard_s'],
         meta['score_hard_s'], meta['jobs'], meta['python']))
    w('')
    w('## Pass count per rule (headline %d)' % len(head))
    w('')

    def cnt(f):
        return sum(1 for c in ok if f(c))
    w('| rule | pass |')
    w('|---|---:|')
    w('| 1 every link built (complete within the budget; no refusal, no crash; one connected '
      'body each; a planned end link valid) | %d |'
      % cnt(lambda c: c['rules']['1']['pass']))
    w('| 2 axes, encoder zero, end mount (all three) | %d |' % cnt(lambda c: c['rules']['2']['pass']))
    w('| 2a module axis lines on the URDF axes | %d |'
      % cnt(lambda c: c['rules']['2']['axes']['pass']))
    w('| 2b encoder angle to URDF angle map defined | %d |'
      % cnt(lambda c: c['rules']['2']['encoder']['pass']))
    w('| 2c end mount carrying the URDF tip frame | %d |'
      % cnt(lambda c: c['rules']['2']['end_mount']['pass']))
    w('| 3 full URDF range, a stop at each limit (today\'s 330 deg cap) | %d |'
      % cnt(lambda c: c['rules']['3']['pass']))
    for cap in ('340', '350'):
        w('| 3, information: if the single-turn cap were %s deg | %d |'
          % (cap, cnt(lambda c: c['rules']['3'].get('would_pass_at_cap', {}).get(cap))))
    w('| 4 nothing touches through the ranges but the stops (no collision found) | %d |'
      % cnt(lambda c: c['rules']['4']['pass']))
    w('| 5 print and assembly (web, rings, bends, screws) | %d |'
      % cnt(lambda c: c['rules']['5']['pass']))
    w('| all five (REPRODUCED) | %d |' % n_rep)
    w('')
    w('## Graded scores (headline means)')
    w('')
    w('| score | mean | worst |')
    w('|---|---:|---|')
    for key, label in (('links_share', 'links planned / links needed'),
                       ('joints_full_range_share', 'share of joints with full range and stops'),
                       ('range_coverage', 'range coverage (URDF travel the stops leave)'),
                       ('C_pos', 'C_pos: tool point voxels reached'),
                       ('C_pose', 'C_pose: same tip pose reached'),
                       ('C_conf', 'C_conf: same arm shape'),
                       ('C_task', 'C_task: C_pose in the task region, cells once'),
                       ('C_pose_cf', 'C_pose without device collisions'),
                       ('C_conf_cf', 'C_conf without device collisions'),
                       ('C_task_cf', 'C_task without device collisions'),
                       ('collision_free_share', 'collision-free share of random whole-arm poses'),
                       ('free_range_alone', 'free range of each joint alone from home'),
                       ('moving_mass_g', 'moving mass estimate, g'),
                       ('printed_parts', 'printed parts'),
                       ('longest_link_mm', 'longest link, mm (information)')):
        vals = [(c['graded'].get(key), c['arm']) for c in ok
                if c['graded'].get(key) is not None]
        if not vals:
            w('| %s | - | - |' % label)
            continue
        m = _mean([v for v, _a in vals])
        big = key in ('moving_mass_g', 'printed_parts', 'longest_link_mm')
        wv = max(vals) if big else min(vals)
        fmt = '%.0f' if big else '%.3f'
        if key == 'longest_link_mm':
            label += ', %d of %d arms with a link over 256 mm' % (
                sum(1 for v, _a in vals if v > 256.0), len(vals))
        w('| %s | %s | %s (%s) |' % (label, fmt % m, fmt % wv[0], wv[1]))
    w('')
    w('## Failure reasons (headline; arms with the reason)')
    w('')
    tally = {}
    for c in ok + [c for c in hc if c and c.get('scorer_failed')]:
        for code in set(c.get('reason_codes', [])):
            tally.setdefault(code, []).append(c['arm'])
    w('| reason | arms | which |')
    w('|---|---:|---|')
    for code, who in sorted(tally.items(), key=lambda kv: (-len(kv[1]), kv[0])):
        w('| %s | %d | %s |' % (code, len(who), ', '.join(sorted(who))))
    w('')
    # rule 3 classes
    cls = {'stop': 0, 'over_cap': 0, 'turns': 0}
    lost = {'stop': 0.0, 'over_cap': 0.0, 'turns': 0.0}
    for c in ok:
        for j in c['rules']['3'].get('joints', []):
            cls[j['class']] += 1
            lost[j['class']] += j.get('range_lost_deg') or 0.0
    rec = dict((cap, sum(1 for c in ok for j in c['rules']['3'].get('joints', [])
                         if not j['pass'] and j['would_pass_at_cap'].get(cap)))
               for cap in ('340', '350'))
    w('Rule 3 joint classes over the headline arms (information): %d within the 330 deg cap '
      '(%d of them pass), %d over the cap and under 360 deg (%.1f deg lost in all), %d of 360 '
      'deg or more or continuous (they fail as `needs more than one turn or no stop`). A single '
      'turn cap of 340 deg alone would recover %d failing joints, 350 deg %d.'
      % (cls['stop'], sum(1 for c in ok for j in c['rules']['3'].get('joints', [])
                          if j['class'] == 'stop' and j['pass']),
         cls['over_cap'], lost['over_cap'], cls['turns'], rec['340'], rec['350']))
    w('')
    w('## Printer beds (information only)')
    w('')
    w('Each link\'s proxy extents in the tightest frame found, laid on its largest face; '
      '"straight" along the bed edges, "diagonal" at any angle in the bed plane. A link that '
      'fits neither can be split in two bolted pieces (owner, 2026-11-30).')
    w('')
    beds = sorted(set(k[len('bed_'):-len('_all_fit')] for c in allc_ for k in c.get('graded', {})
                      if k.startswith('bed_') and k.endswith('_all_fit')))
    for setname, group in (('headline', [cards.get(e['key']) for e in head]),
                           ('extended', [cards.get(e['key']) for e in ext
                                         if e.get('in_scope')])):
        gs = [c for c in group if c and not c.get('scorer_failed') and
              c['graded'].get('longest_link_mm') is not None]
        for bn in beds:
            st = sum(1 for c in gs if c['graded'].get('bed_%s_all_straight' % bn))
            fit = sum(1 for c in gs if c['graded'].get('bed_%s_all_fit' % bn))
            nei = ['%s %s' % (c['arm'], x) for c in gs
                   for x in c['graded'].get('bed_%s_fit_neither' % bn, [])]
            w('- %s set, %s: every link fits lying straight on %d of %d arms, straight or on '
              'the diagonal on %d; links that fit neither: %s.'
              % (setname, bn, st, len(gs), fit, ', '.join(nei) or 'none'))
    w('')
    w('| arm | longest link | mm (laid flat: height x width x length) | %s |'
      % ' | '.join('%s straight / diagonal' % b for b in beds))
    w('|---|---|---|%s' % ('---|' * len(beds)))
    for e in arms:
        c = cards.get(e['key'])
        if not c or c.get('scorer_failed') or c['graded'].get('longest_link') is None:
            continue
        ln = c['graded']['longest_link']
        row = [L for L in c['rules']['5']['links'] if L['name'] == ln][0]['bed']
        w('| %s | %s | %s | %s |' % (
            e['key'], ln, ' x '.join('%.0f' % v for v in row['extent_mm']),
            ' | '.join('%s / %s' % ('yes' if row[b]['straight'] else 'no',
                                    'yes' if row[b]['diagonal'] else 'no') for b in beds)))
    w('')
    w('## Where the planner put the dead wedge (capped joints, EXO-556)')
    w('')
    dw = []
    for c in allc_:
        for j in c['rules']['3'].get('joints', []):
            d = j.get('dead_wedge')
            if d and d['lost_intervals_deg']:
                dw.append('%s %s: lost %s deg (stop interval centred %+.1f, URDF midpoint %+.1f)'
                          % (c['arm'], j['joint'],
                             ' and '.join('%+.1f..%+.1f' % tuple(x)
                                          for x in d['lost_intervals_deg']),
                             d['stop_interval_centre_deg'], d['urdf_midpoint_deg']))
    w('gen-v0 (`armgen.capped_joint`) centres the stop interval on the URDF midpoint, so the '
      'wedge sits opposite it (a joint of a full turn or more) or splits evenly between the '
      'two ends (over the cap and under 360). %d joints: %s.' % (len(dw), '; '.join(dw)
                                                                   or 'none'))
    w('')
    w('## Headline set (%d)' % len(head))
    w('')
    w(HEAD)
    for e in head:
        w(_row(e, cards.get(e['key'])))
    w('')
    w('## Extended set')
    w('')
    w(HEAD)
    for e in ext:
        if not e.get('in_scope'):
            w('| %s | %s | out of scope (%s), not run | | | | | | | | | | | | | |'
              % (e.get('popularity_rank') or '-', e['key'], e.get('in_scope_reason', '')))
        else:
            w(_row(e, cards.get(e['key'])))
    ext_ok = [cards[e['key']] for e in ext if cards.get(e['key']) and
              not cards[e['key']].get('scorer_failed')]
    w('')
    w('Extended set: %d of %d in scope reproduced.'
      % (sum(1 for c in ext_ok if c['verdict'] == 'REPRODUCED'),
         sum(1 for e in ext if e.get('in_scope'))))
    w('')
    w('## Development arm')
    w('')
    w(HEAD)
    for e in dev:
        w(_row(e, cards.get(e['key'])))
    w('')
    w('## Flags')
    w('')
    allc = [c for c in cards.values() if not c.get('scorer_failed')]
    seed = sorted(c['arm'] for c in allc if c.get('seed_rule_applied'))
    w('- First-joint seed rule applied (gen-v0 `first_hint` would raise there; rule 1 fails '
      'them as a crash, the rest is scored on the seeded plan): %d arms: %s.'
      % (len(seed), ', '.join(seed)))
    part = sorted('%s (%s of %s combinations)' % (c['arm'], c['solve'].get('combos_tried'),
                                                 c['solve'].get('combos_total'))
                  for c in allc if c.get('plan_status') == 'partial')
    w('- Time budget reached before every axis-sign combination was tried (rule 1 fails; the '
      'best plan of those tried is scored): %s.' % (', '.join(part) or 'none'))
    tout = sorted(c['arm'] for c in allc if any(x == 'R1 timeout' for x in
                                                 c.get('reason_codes', [])))
    w('- Killed at the hard limit (TIMEOUT): %s.' % (', '.join(tout) or 'none'))
    ph = sorted(c['arm'] for c in allc if c.get('flags', {}).get('placeholder_limits'))
    w('- Placeholder limits in the URDF (scored as given; every joint reads as over the cap): '
      '%s.' % (', '.join(ph) or 'none'))
    no0 = []
    for c in allc:
        for j in c['rules']['3'].get('joints', []):
            if j.get('drawn_pose_outside_range'):
                no0.append('%s %s (stop gap at the drawn pose %+.1f deg; %s)'
                           % (c['arm'], j['joint'], j.get('stop_gap_at_drawn_pose_deg', 0.0),
                              'stops at the URDF limits' if j['pass'] else
                              '; '.join(j['problems'])[:120]))
    w('- Joints whose URDF range excludes zero (the planner draws them at q = 0; what it does '
      'there): %s.' % ('; '.join(no0) or 'none'))
    dims = sorted(set(d for c in allc for d in c.get('flags', {}).get('module_dims_vs_doc', [])))
    w('- Module dimensions in the dumps vs .knuth/docs/exo-joint.md: %s.'
      % ('all equal' if not dims else '; '.join(dims)))
    tell = [c for c in allc if c['rules']['4'].get('robot_self_collision', {}).get('could_tell')]
    w('- Robot self-collision is not subtracted from rule 4. Could tell (primitive collision '
      'geometry on every chain link) on %d of %d arms%s.'
      % (len(tell), len(allc), '' if not tell else ': ' + '; '.join(
          '%s: the robot also collides at %d of %d witness poses and %d of %d colliding random '
          'poses' % (c['arm'], c['rules']['4']['robot_self_collision'][
              'witnesses_robot_also_collides'],
              c['rules']['4']['robot_self_collision']['witnesses_checked'],
              c['rules']['4']['robot_self_collision'][
                  'random_colliding_poses_robot_also_collides'],
              c['rules']['4']['robot_self_collision']['random_colliding_poses'])
          for c in tell)))
    w('')
    w('## Parameters')
    w('')
    pr = next((c['parameters'] for c in allc), None)
    if pr:
        w('- Proxies: %s' % pr['proxies'])
        w('- Rule 2: axis angle <= %g rad, origin off the axis line <= %g mm, re-checked at %d '
          'random poses by the product of exponentials on the exo axes against the URDF; the '
          'encoder map counts as defined when the joint has a carried stop at a known URDF '
          'angle (the zero reference), since the link goes on the rotor in any of four '
          'positions (EXO-370).' % (pr['AXIS_ANG_TOL_RAD'], pr['AXIS_POS_TOL_MM'],
                                    pr['FK_CHECK_POSES']))
        w('- Rule 3: limits from the original URDF; contacts within %g deg of each limit; the '
          'two stop blocks must engage at least %g mm radially and axially.'
          % (pr['STOP_TOL_DEG'], pr['STOP_ENGAGE_MIN_MM']))
        w('- Rule 4: one joint alone at %g deg steps (reference: q = 0, or the nearest in-range '
          'angle), neighbouring joints on a %g deg grid, %d random whole-arm poses (seed %d); '
          '%g deg inside each limit of the range the device can move through inside the URDF '
          'range (its stop interval where the plan has a stop; one full turn for a stop-less '
          'joint of 360 deg or more, or continuous); overlaps under %g mm are not counted; '
          'exempt only: each joint\'s link stop '
          'against its joint stop, and each joint\'s fused rotor top against its own stator, '
          'actuator and stop rim. A pass means no collision was found in those poses, not that '
          'none exists.' % (pr['SINGLE_STEP_DEG'], pr['PAIR_STEP_DEG'], pr['RANDOM_POSES'],
                            pr['RANDOM_SEED'], pr['SWEEP_MARGIN_DEG'], pr['COLLISION_TOL_MM']))
        w('- Rule 5: web >= %g mm (plate wall round the actuator opening on both faces, and the '
          'opening to the ribbon where a face entry crosses a face), rings >= %g mm, bend '
          'centre line r >= %g mm with >= %g mm left on the inside wall, no material within an '
          'M3 head envelope (rotor pad: counterbore r 3.1 from the pad face to the head top '
          'z 9.0; inserts: r %g under the free face, %g deep) at the reference pose. Bed fit '
          'is information only (%s).'
          % (pr['WEB_MIN_MM'], pr['RING_MIN_MM'], pr['BEND_R_MIN_MM'], pr['BEND_WALL_MIN_MM'],
             pr['M3_HEAD_R'] + pr['INSERT_HEAD_CLEAR'], pr['M3_HEAD_H'],
             ', '.join('%s %s mm' % (k, ' x '.join('%g' % v for v in d))
                       for k, d in sorted(pr['BEDS'].items()))))
        w('- Coverage (scorer %s), EXO-549 names, sampled estimates (seed %d). Targets: robot '
          'shapes uniform in the original URDF box, a joint of more than one turn over one turn '
          'from its lower limit, a continuous one over one turn, shapes where the robot hits '
          'itself redrawn where a robot collision model exists; the target is the robot flange '
          '(a fixed descendant of the tip link named flange or link8, else the tip link); a pose '
          'reached by k robot shapes weighs k. Every witness, the same joint angles included, is '
          'confirmed by the device FK within %g mm and %g deg; search: the same shape, then '
          'damped least squares from the clamped shape and the %d nearest device samples (%d '
          'steps), then %d more seeds (%d steps), duplicates within %g deg skipped, up to %d '
          'distinct witnesses checked against device collisions. Outcomes: covered, reached '
          'only in collision, unresolved (the search gave up), proven unreachable (beyond the '
          'device reach bound). Rule 4 = C_pose_cf = covered share, a lower bound, in batches of '
          '%d targets until its 95 %% Wilson interval clears 0.95 or %d targets. C_conf: same '
          'shape inside the stops and FK confirmed; C_pos: flange voxels of reach / %g from %d '
          'shapes; C_task: C_pose over %d task-region targets, cells counted once.'
          % (pr.get('SCORER', ''), pr['C_SEED'], pr['C_POSE_TOL_MM'], pr['C_POSE_TOL_DEG'],
             pr['C_IK_SEEDS'], pr['C_IK_ITERS'], pr['C_IK_SEEDS2'], pr['C_IK_ITERS2'],
             pr['C_DEDUPE_DEG'], pr['C_CF_TRIES'], pr['C_POSE_SAMPLES'], pr['C_POSE_MAX'],
             pr['C_POS_VOXEL_DIV'], pr['C_POS_ROBOT_SAMPLES'], pr['C_TASK_SAMPLES']))
        w('- Mass: printed parts %g g/cm3 solid (an upper bound), XL330 %g g, bearing %g g, '
          'stator and rotor bottom volumes from the module doc.'
          % (pr['PLA_G_CM3'], pr['XL330_G'], pr['BEARING_G']))
    w('')
    w('## What the number does not cover')
    w('')
    w('- Plan level only: no CAD build, no exported solids, no print, no fit or stiffness test.')
    w('- Robot self-collision is not subtracted (see Flags), so rule 4 can fail an arm at poses '
      'the robot cannot reach either.')
    w('- Rule 4 samples; it can miss a collision between samples and it is not a certificate.')
    w('- Proxies leave out fillets, rounds, labels, cables and the operator.')
    w('- Workspace coverage is a sampled estimate and a lower bound.')
    w('- A partial plan (time budget) is scored as the best of the combinations tried, which '
      'may differ from what gen-v0 would return given unlimited time.')
    w('')
    with open(os.path.join(out, 'summary.md'), 'w') as fh:
        fh.write('\n'.join(L) + '\n')
    print('summary: %d of %d reproduced (headline)' % (n_rep, len(head)))


HEAD_V1 = ('| rank | arm | budget, search | verdict v1 | R1 plans | R2 all | R2 without end mount | '
           'R3a limits | R4 C_pose cf [95 % interval] (unresolved) | stops only, no links (info) | '
           'with a tool box (info) | C_pos cf | R5 | 3b robot also reaches | '
           'passes 1, 2 (no end), 3a, 5 | reasons (first three codes) |\n'
           '|---:|---|---|---|---|---|---|---|---:|---:|---:|---:|---|---:|---|---|')


def _r4(r4):
    """Rule 4 as printed everywhere: the value with its 95 % interval, or why there is none."""
    v, ci = r4.get('value'), r4.get('ci95')
    if r4.get('home_in_collision'):
        txt = '0 (home clash)'
    elif v is None:
        txt = 'not evaluated'
    else:
        txt = '%.3f [%.3f, %.3f]' % (v, ci[0], ci[1]) if ci else '%.3f' % v
    if r4.get('scoreable') is False:
        txt = 'not scoreable (placeholder limits; %s)' % txt
    return txt


def _budgets(cards):
    """The planner budgets of a set of scorecards (s of process CPU time per arm)."""
    return sorted(set(c.get('solve', {}).get('budget_s') for c in cards
                      if c and not c.get('scorer_failed') and c.get('solve')), key=str)


def _budget_txt(b):
    b = [x for x in b if x is not None]
    if not b:
        return 'planner budget: not recorded'
    return 'planner budget %s s of process CPU time per arm' % ' / '.join('%.0f' % x for x in b)


def glance(c):
    """Fable's per-arm reading (EXO-592): runs as shipped; links planned; axes; stops on the
    other joints; rule 4 with interval; rule 5; end link."""
    r = c['rules']
    prov = c.get('provenance') or {}
    shipped = bool(prov.get('counts_in_headline'))
    se = prov.get('search') or {}
    srch = '%s of %s solved in full%s%s' % (
        prov.get('combos_tried'), prov.get('combos_total'),
        ', %.0f s CPU' % se['cpu_s'] if se.get('cpu_s') else '',
        ', stopped by budget' if prov.get('cut_short') else '')
    if prov.get('label') == 'no plan':
        why = 'no plan'
    elif prov.get('rescued'):
        why = 'crash, rescued by the adapter seed (%s)' % srch
    elif prov.get('crashed'):
        why = 'crash (%s)' % srch
    else:
        why = 'runs (%s)' % srch
    rows = r['1'].get('links') or []
    planned = sum(1 for x in rows if x.get('status') == 'planned')
    valid = sum(1 for x in rows if x.get('status') == 'planned' and x.get('connected')
                and not x.get('problems'))
    need = r['1'].get('links_needed', 0)
    links_ok = planned == need and valid == need
    j3 = r['3']['3a']['joints']
    others = j3[:-1]
    other_ok = bool(j3) and all(j['passes'] for j in others)
    last = j3[-1] if j3 else None
    enc = (r['2'].get('encoder') or {}).get('joints') or []
    enc_last = bool(enc and enc[-1].get('pass'))
    end_ok = bool((r['2'].get('end_mount') or {}).get('pass') and last and last['passes']
                  and enc_last)
    return {'shipped': shipped, 'shipped_txt': why, 'links_ok': links_ok,
            'links_txt': '%d of %d planned, %d valid' % (planned, need, valid),
            'axes': bool((r['2'].get('axes') or {}).get('pass')),
            'other_stops': other_ok,
            'other_stops_txt': 'pass' if other_ok else 'FAIL (%s)' % ', '.join(
                j['joint'] for j in others if not j['passes']),
            'r4': bool(r['4'].get('pass')), 'r4_txt': _r4(r['4']),
            'r5': bool(r['5']['pass']), 'end': end_ok}


FOCUS = ('yam', 'franka_panda', 'wx250s', 'ur5e', 'so101', 'vx300s', 'kuka_iiwa14')


CELL_V = {'pass': 'pass', 'fail': 'FAIL', 'not checked': 'n/c', 'error': 'ERR',
          'not implemented': 'n/i', 'skipped': '-'}


def is_checker(c):
    return bool(c) and c.get('scorer') == 'checker-1'


def norm_card(c):
    """One reading of a scorer-3 v1 card or a checker-1 card for the tables: verdict, a cell
    per rule, rule 4 with its interval, the stop-only bound, the search, the first failure."""
    if not is_checker(c):
        r = c['rules']
        cells = dict((k, 'pass' if r[k]['pass'] else
                      ('n/c' if (k == '4' and r['4'].get('scoreable') is False) else 'FAIL'))
                     for k in '12345')
        so = r['4'].get('stops_only')
        return {'verdict': c['verdict'], 'cells': cells, 'r4': _r4(r['4']),
                'stops_only': ('%.3f' % so['C_pose']) if so else '-',
                'first': _first_failure(c), 'scorer': c.get('scorer') or 'scorer-1',
                'codes': c.get('reason_codes') or []}
    r = c['rules']
    cells = dict((k, CELL_V.get((r.get(k) or {}).get('verdict'), '-')) for k in '12345')
    n4 = (r.get('4') or {}).get('numbers') or {}
    i4 = (r.get('4') or {}).get('information') or {}
    v = n4.get('covered_share')
    if v is None:
        r4 = cells['4']
    else:
        r4 = '%.3f [%.3f, %.3f]' % (v, n4.get('ci95_low') or 0.0, n4.get('ci95_high') or 0.0)
        if n4.get('home_moved_deg'):
            r4 += ', home moved %.1f deg' % n4['home_moved_deg']
        if cells['4'] != 'pass':
            r4 = '%s (%s)' % (r4, cells['4'])
    so = i4.get('stop_only_bound')
    so_v = so.get('value') if isinstance(so, dict) else so
    first = '-'
    if c['verdict'] != 'REPRODUCED':
        for k in '12345':
            rr = r.get(k) or {}
            if rr.get('verdict') in ('fail', 'not checked', 'error'):
                x = (rr.get('reasons') or [{}])[0]
                first = ('rule %s %s: %s' % (k, CELL_V.get(rr['verdict']),
                                             x.get('text') or x.get('code') or
                                             rr.get('error', ''))).replace('|', '/')
                first = first if len(first) <= 150 else first[:147] + '...'
                break
    codes = [x['code'] for k in '12345' for x in ((r.get(k) or {}).get('reasons') or [])]
    return {'verdict': c['verdict'], 'cells': cells, 'r4': r4,
            'stops_only': ('%.3f' % so_v) if isinstance(so_v, (int, float)) else '-',
            'first': first, 'scorer': 'checker-1', 'codes': codes}


def _first_failure(c):
    """The one measurement that fails, from the first failing rule's first reason."""
    if c.get('verdict') == 'REPRODUCED':
        return '-'
    for k, pre in (('1', 'rule 1'), ('2', 'rule 2'), ('3', 'rule 3a'), ('4', 'rule 4'),
                   ('5', 'rule 5')):
        if not c['rules'][k]['pass']:
            for x in c.get('reasons', []):
                if x.startswith(pre):
                    x = x.replace('|', '/')
                    return x if len(x) <= 150 else x[:147] + '...'
            return 'rule %s' % k
    return '?'


def write_focus(w, corpus, versions):
    """The focus set (Esteban, 2026-12-01: the six best ranked arms and YAM): one row per arm,
    one column group per generator version."""
    ents = dict((e['key'], e) for e in corpus['arms'])
    vcards = []
    for lab, d in versions:
        cs = {}
        for k in FOCUS:
            pth = os.path.join(d, k + '.json')
            if os.path.isfile(pth):
                with open(pth) as fh:
                    cs[k] = json.load(fh)
        vcards.append((lab, cs))
    w('## Focus set: the six best ranked arms and YAM, every generator version')
    w('')
    w('PLAN LEVEL ONLY (nothing here is built). Per version: verdict under criteria v1; rules '
      '1 / 2 / 3a / 5; rule 4 = C_pose over collision-free device shapes reachable from home '
      'with its 95 % interval, and the stop-only bound beside it (the stops alone, no links: '
      'information); the budget and the search status (sign combinations solved in full, CPU, '
      'stopped by budget); and, where the arm is not reproduced, the one measurement that '
      'fails first. One run per arm: a repeat run can give another plan.')
    w('')
    desc = []
    for lab, cs in vcards:
        cks = [c for c in cs.values() if c]
        if not cks:
            continue
        if is_checker(cks[0]):
            desc.append('%s: generator commit %s, judged by the checker at %s' % (
                lab, ', '.join(sorted(set(str(c.get('generator_commit')) for c in cks))),
                ', '.join(sorted(set(str(c.get('checker_commit'))[:12] for c in cks)))))
        else:
            tags = sorted(set(str((c.get('planner') or {}).get('tag')) for c in cks))
            desc.append('%s: generator %s, judged by %s' % (
                lab, ', '.join(tags), ', '.join(sorted(set(str(c.get('scorer') or 'scorer-1')
                                                         for c in cks)))))
    if desc:
        w('Versions: %s.' % '; '.join(desc))
        w('')
    head = '| arm |' + ''.join(' %s verdict | %s rules 1/2/3a/5 | %s rule 4 [95 %%] (stops only) | '
                                '%s budget, search | %s fails |' % ((lab,) * 5)
                                for lab, _c in vcards)
    w(head)
    w('|---|' + '---|---|---|---|---|' * len(vcards))

    def pf(x):
        return 'pass' if x else 'FAIL'
    for k in FOCUS:
        cells = ['%s (%s)' % (k, ents[k].get('popularity_rank') or 'dev')]
        for lab, cs in vcards:
            c = cs.get(k)
            if c is None or c.get('scorer_failed'):
                cells += ['not run' if c is None else 'scorer failed', '', '', '', '']
                continue
            nc = norm_card(c)
            pv = c.get('provenance') or {}
            se = pv.get('search') or {}
            cells += [nc['verdict'],
                      '/'.join(nc['cells'][x] for x in ('1', '2', '3', '5')),
                      '%s (%s)' % (nc['r4'], nc['stops_only']),
                      '%s s; %s of %s in full%s%s' % (
                          '%.0f' % se['budget_s'] if se.get('budget_s') else '?',
                          pv.get('combos_tried'), pv.get('combos_total'),
                          ', %.0f s CPU' % se['cpu_s'] if se.get('cpu_s') else '',
                          ', stopped by budget' if pv.get('cut_short') else
                          ', stopped early on a passing plan' if se.get('early_stop') else
                          ', finished'),
                      nc['first']]
        w('| ' + ' | '.join(cells) + ' |')
    w('')


S3_ROBOT_MODELS = ('yam', 'sawyer')   # the arms scorer-3 had a robot collision model for


def difference_causes(ck, s3):
    """Each rule whose verdict differs between the checker card and the scorer-3 card, with
    its named cause read off the checker card (numbers, information, codes)."""
    a, b = norm_card(ck), norm_card(s3)
    out = []
    for k in '12345':
        if a['cells'][k] == b['cells'][k]:
            continue
        rr = ck['rules'].get(k) or {}
        num, inf = rr.get('numbers') or {}, rr.get('information') or {}
        codes = [x['code'] for x in rr.get('reasons') or []]
        cause = []
        if k == '4':
            if num.get('home_moved_deg'):
                cause.append('home moved %.1f deg off a contact at the URDF zero (scorer-3 scored '
                             '0 for a clash at home)' % num['home_moved_deg'])
            if inf.get('robot_model') and ck.get('arm') not in S3_ROBOT_MODELS:
                src = str(inf.get('robot_collision_model') or '')
                cause.append('robot model (%s%s): %s of %s drawn targets where the robot hits '
                             'itself drawn again (scorer-3 had none)'
                             % ('vendored meshes' if 'mesh' in src else 'URDF primitives',
                                ', partial' if inf.get('robot_model_partial') else '',
                                inf.get('targets_rejected_robot_self_collision'),
                                inf.get('targets_drawn')))
            if 'R4 not checked: placeholder URDF limits' in codes:
                cause.append('placeholder URDF limits: NOT CHECKED (scorer-3: not scoreable)')
            if any('gave up' in c_ for c_ in codes):
                cause.append('the search gave up on the targets that decide it: NOT CHECKED')
            if not cause:
                cause.append('certified moves from home and witnesses inside the URDF limits '
                             '(rule 4 README, changes from scorer-3)')
        elif k == '5':
            if 'R5 web under 3.0' in b['codes'] and 'R5 web under 3.0' not in codes:
                cause.append('the 1e-3 mm tolerance on lengths (scorer-3 1e-6): webs of '
                             '2.99988 mm pass')
            freed = [(pn, h) for pn, pv in sorted((inf.get('parts') or {}).items())
                     for h in (pv or {}).get('heads_freed_by_turning') or []]
            if 'R5 plate or wall on a screw head' in b['codes'] and freed:
                cause.append('; '.join(
                    '%s %s under %s, another body: freed by turning %s' % (
                        pn, h.get('screw'), ', '.join(h.get('under') or []),
                        ', '.join('%s %.1f deg' % (j_, a_) for j_, a_ in
                                  (h.get('freed') or {}).values()))
                    for pn, h in freed))
        elif k == '3':
            if any('placeholder' in c_.lower() for c_ in codes):
                cause.append('placeholder URDF limits: those joints NOT CHECKED')
        elif k == '2':
            if any('pattern' in c_ for c_ in codes):
                cause.append('the corpus names a flange pattern, the face is blank (owner)')
        if not cause:
            cause.append('checker codes %s, scorer-3 codes %s' % (
                ', '.join(codes) or 'none', ', '.join(x for x in b['codes'] if x[:2] == 'R' + k)
                or 'none'))
        out.append('rule %s %s (scorer-3 %s): %s' % (k, a['cells'][k], b['cells'][k],
                                                     '; '.join(cause)))
    return out


def write_summary_checker(out, s3_dir, corpus, meta):
    """The summary of a checker-1 run: the focus table, scorer-3's verdict beside the
    checker's with every difference's named cause, one row per arm."""
    arms = corpus['arms']
    cards = {}
    for e in arms:
        pth = os.path.join(out, e['key'] + '.json')
        if os.path.isfile(pth):
            with open(pth) as fh:
                cards[e['key']] = json.load(fh)
    s3 = {}
    for e in arms:
        pth = os.path.join(s3_dir, e['key'] + '.json') if s3_dir else ''
        if pth and os.path.isfile(pth):
            with open(pth) as fh:
                s3[e['key']] = json.load(fh)
    commits = sorted(set(c.get('checker_commit', '?') for c in cards.values()))
    gcommits = sorted(set(c.get('generator_commit', '?') for c in cards.values()))
    L = []
    w = L.append
    w('<!-- Generated by tools/run_corpus.py --phase summary --scorer checker-1 from the checker '
      'cards in this directory; do not edit by hand. -->')
    w('')
    w('# Generator %s, criteria v1, the checker (checker-1), PLAN LEVEL ONLY (EXO-846)'
      % meta['planner_tag'])
    w('')
    w('**PLAN LEVEL ONLY: every verdict judges the planner\'s geometry as data; nothing here is '
      'built.** Judged by the `checker/` package (EXO-613) at commit %s, run from an export of '
      'that commit; rules 1, 2, 3 and 5 in one checker/run.py process per arm, rule 4 alone in '
      'another at its stored settings, merged by checker.common.results.arm_verdict. A rule that '
      'could not be judged is NOT CHECKED (n/c), never a pass; the arm is then NOT CHECKED. Real '
      'CPU per arm and the search status are in every row; versions were not given equal real '
      'CPU (gen-v0 and gen-v2 1,800 s of process CPU per arm, gen-v3 2,700 of its own work '
      'units). One run per arm. Generator %s at commit %s.'
      % (', '.join(c[:12] for c in commits), meta['planner_tag'], ', '.join(gcommits)))
    w('')
    if meta.get('note'):
        w('**%s**' % meta['note'])
        w('')
    if meta.get('focus_dirs'):
        write_focus(w, corpus, meta['focus_dirs'])
    w('## The checker beside scorer-3, arm by arm')
    w('')
    w('| arm | checker | scorer-3 | rules 1 2 3 4 5 (checker) | rule 4 checker (stop-only) | '
      'rule 4 scorer-3 | real CPU, search | every verdict difference and its cause |')
    w('|---|---|---|---|---|---|---|---|')
    for e in arms:
        c = cards.get(e['key'])
        if c is None:
            continue
        a = norm_card(c)
        b = norm_card(s3[e['key']]) if e['key'] in s3 else None
        pv = c.get('provenance') or {}
        se = pv.get('search') or {}
        srch = '%s of %s in full%s, %s' % (
            pv.get('combos_tried'), pv.get('combos_total'),
            ', %.0f s CPU' % se['cpu_s'] if se.get('cpu_s') else '',
            'stopped by budget' if pv.get('cut_short') else
            'stopped early on a passing plan' if se.get('early_stop') else 'finished')
        diffs = difference_causes(c, s3[e['key']]) if b else ['no scorer-3 card']
        w('| %s | %s | %s | %s | %s (%s) | %s | %s | %s |' % (
            e['key'], a['verdict'], b['verdict'] if b else '-',
            ' '.join(a['cells'][k] for k in '12345'), a['r4'], a['stops_only'],
            b['r4'] if b else '-', srch, '; '.join(diffs) or 'none'))
    w('')
    w('## Every FAIL and NOT CHECKED, by arm')
    w('')
    for e in arms:
        c = cards.get(e['key'])
        if c is None or c['verdict'] == 'REPRODUCED':
            continue
        w('- **%s** (%s):' % (e['key'], c['verdict']))
        for k in '12345':
            rr = c['rules'].get(k) or {}
            if rr.get('verdict') in ('fail', 'not checked', 'error'):
                for x in rr.get('reasons') or [{'code': 'error', 'text': rr.get('error', '')}]:
                    w('  rule %s %s, %s: %s' % (k, CELL_V.get(rr['verdict']), x['code'],
                                               (x.get('text') or '').replace('\n', ' ')))
    w('')
    with open(os.path.join(out, 'summary.md'), 'w') as fh:
        fh.write('\n'.join(L) + '\n')
    print('summary checker-1: %d arms' % len(cards))


def write_glance(w, cards, groups, budget):
    w('## At a glance: one row per arm (Fable\'s reading, EXO-592, re-scored)')
    w('')
    w('Columns: the unmodified generator runs (no crash, no seed rescue; its search status as '
      'information); links planned and valid under rule 1 (the end link is its own column); axes on the URDF axes (2a); '
      'every joint but the last held inside its URDF limits by an engaging stop (3a); rule 4 '
      'with its 95 %% interval; rule 5; an end link (the end mount, a stop and an encoder zero '
      'on the last joint). %s.' % (budget[0].upper() + budget[1:]))
    w('')
    for title, group in groups:
        sc = [cards.get(e['key']) for e in group if e.get('in_scope')]
        sc = [c for c in sc if c and not c.get('scorer_failed')]
        gl = [glance(c) for c in sc]
        w('**%s**: generator runs %d; links planned and valid %d; axes %d; stops on the other '
          'joints %d; rule 4 >= 95 %% %d; rule 5 %d; end link %d (of %d scored).'
          % (title, sum(g['shipped'] for g in gl), sum(g['links_ok'] for g in gl),
             sum(g['axes'] for g in gl), sum(g['other_stops'] for g in gl),
             sum(g['r4'] for g in gl), sum(g['r5'] for g in gl), sum(g['end'] for g in gl),
             len(gl)))
        w('')
        w('| rank | arm | generator | links | axes | stops on the other joints | '
          'rule 4 [95 % interval] | rule 5 | end link |')
        w('|---:|---|---|---|---|---|---|---|---|')
        for e in group:
            if not e.get('in_scope'):
                continue
            c = cards.get(e['key'])
            if c is None or c.get('scorer_failed'):
                w('| %s | %s | not scored | | | | | | |' % (e.get('popularity_rank') or '-',
                                                       e['key']))
                continue
            g = glance(c)
            w('| %s | %s | %s | %s | %s | %s | %s | %s | %s |' % (
                e.get('popularity_rank') or '-', e['key'], g['shipped_txt'], g['links_txt'],
                'pass' if g['axes'] else 'FAIL', g['other_stops_txt'], g['r4_txt'],
                'pass' if g['r5'] else 'FAIL', 'yes' if g['end'] else 'no'))
        w('')


def _row_v1(e, c):
    if c is None:
        return '| %s | %s | | NOT SCORED | | | | | | | | | | | | |' % (
            e.get('popularity_rank') or '-', e['key'])
    if c.get('scorer_failed'):
        return '| %s | %s | | FAILED (scorer) | | | | | | | | | | | | %s |' % (
            e.get('popularity_rank') or '-', e['key'], c['reasons'][0])
    r = c['rules']
    pv = c.get('provenance') or {}
    se = pv.get('search') or {}
    prov = '%s s; %s: %s of %s in full%s' % (
        '%.0f' % se['budget_s'] if se.get('budget_s') else '?', pv.get('label', '?'),
        pv.get('combos_tried'), pv.get('combos_total'),
        ', %.0f s CPU' % se['cpu_s'] if se.get('cpu_s') else '')
    unres = (r['4'].get('unresolved_share'))
    r4txt = '%s (%s)' % (_r4(r['4']), _f(unres))
    so = r['4'].get('stops_only')
    stops = ('%.3f [%.3f, %.3f]' % (so['C_pose'], so['ci95'][0], so['ci95'][1])) if so else \
        'not computed'
    if str(r['1'].get('end_link', '')).startswith('none planned'):
        tool = 'n/a (no end link)'
    elif r['4'].get('C_pose_cf_tool_box') is not None:
        tool = _f(r['4']['C_pose_cf_tool_box'])
    else:
        tool = 'not computed'

    def pf(x):
        return 'pass' if x else 'FAIL'
    b3 = r['3']['3b']
    order = ['R1', 'R2', 'R3', 'R4', 'R5']
    codes = sorted(c.get('reason_codes', []),
                   key=lambda x: (order.index(x[:2]) if x[:2] in order else 9, x))
    return ('| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |'
            % (e.get('popularity_rank') or '-', e['key'], prov, c['verdict'],
               pf(r['1']['pass']), pf(r['2']['pass']), pf(r['2']['pass_without_end_mount']),
               pf(r['3']['pass']), r4txt, stops, tool,
               _f(r['4'].get('C_pos_cf')), pf(r['5']['pass']),
               _f(b3.get('share_robot_also_reaches')) if b3.get('computed') else
               'not computed', 'yes' if c.get('passes_1_2noend_3a_5') else 'no',
               '; '.join(x for x in codes[:3])))


def _plan_time(dump_dir, key):
    dd = dump_dir if os.path.basename(dump_dir) == 'dumps' else os.path.join(dump_dir, 'dumps')
    pth = os.path.join(dd, key + '.plan.json')
    run = os.path.join(dd, key + '.run.json')
    if not os.path.isfile(pth):
        return None
    with open(pth) as fh:
        d = json.load(fh)
    s = d.get('solve') or {}
    cpu = d.get('cpu_s') or None
    killed = None
    if os.path.isfile(run):
        with open(run) as fh:
            killed = json.load(fh).get('killed_at_s')
    return {'status': 'TIMEOUT' if killed else d.get('status'), 'wall_s': d.get('time_s'),
            'cpu_s': cpu, 'tried': s.get('combos_tried'), 'total': s.get('combos_total')}


def _fmt_time(pt):
    if pt is None:
        return '-'
    return '%s %s/%s, %s s%s' % (pt['status'], pt['tried'], pt['total'],
                                 '%.0f' % pt['wall_s'] if pt['wall_s'] else '-',
                                 '' if not pt['cpu_s'] else ' (%.0f cpu)' % pt['cpu_s'])


def compare_v1(w, out, v0_dir, cards, corpus, other_v1, other_v0, label_this, label_other):
    """Per rule and per arm, criteria v1, this generator against another one."""
    other = {}
    for e in corpus['arms']:
        pth = os.path.join(other_v1, e['key'] + '.json')
        if os.path.isfile(pth):
            with open(pth) as fh:
                other[e['key']] = json.load(fh)
    head = [e for e in corpus['arms'] if e.get('headline')]

    def good(c):
        return c is not None and not c.get('scorer_failed')
    w('## %s against %s (criteria v1, headline %d)' % (label_this, label_other, len(head)))
    w('')
    b_other = _budgets([other.get(e['key']) for e in corpus['arms']])
    b_this = _budgets([cards.get(e['key']) for e in corpus['arms']])
    w('%s: %s; %s: %s.' % (label_other, _budget_txt(b_other), label_this, _budget_txt(b_this)))
    w('')
    if b_other != b_this or len(b_this) != 1:
        w('Not compared: the two runs do not share one planner budget (Fable EXO-588: a '
          'comparison at unequal budgets mixes the generator with the time it was given).')
        w('')
        return
    scorers = sorted(set(str(c.get('scorer') or 'scorer-1') for c in
                         list(other.values()) + list(cards.values()) if good(c)))
    w('Both scored by %s, the same seeds (paired samples). Arms present in both: %d.'
      % (', '.join(scorers), sum(1 for e in corpus['arms'] if good(other.get(e['key'])) and
                                 good(cards.get(e['key'])))))
    w('')
    w('| rule | %s | %s |' % (label_other, label_this))
    w('|---|---:|---:|')
    tests = (('REPRODUCED', lambda c: c['verdict'] == 'REPRODUCED'),
             ('1 every link plans', lambda c: c['rules']['1']['pass']),
             ('2 with the end mount', lambda c: c['rules']['2']['pass']),
             ('2 without the end mount', lambda c: c['rules']['2']['pass_without_end_mount']),
             ('3a no joint passes a URDF limit', lambda c: c['rules']['3']['pass']),
             ('4 at 95 percent', lambda c: c['rules']['4']['at'].get('95')),
             ('4 at 90 percent (information)', lambda c: c['rules']['4']['at'].get('90')),
             ('4 at 99 percent (information)', lambda c: c['rules']['4']['at'].get('99')),
             ('5 print and assembly', lambda c: c['rules']['5']['pass']),
             ('1, 2 without end mount, 3a, 5 together', lambda c: c.get('passes_1_2noend_3a_5')))
    for name, f in tests:
        a = sum(1 for e in head if good(other.get(e['key'])) and f(other[e['key']]))
        b = sum(1 for e in head if good(cards.get(e['key'])) and f(cards[e['key']]))
        w('| %s | %d | %d |' % (name, a, b))
    for lab, src in ((label_other, other), (label_this, cards)):
        vals = [src[e['key']]['rules']['4']['value'] for e in head if good(src.get(e['key']))
                and src[e['key']]['rules']['4']['value'] is not None]
        w('| rule 4 mean, %s | %s | |' % (lab, _f(_mean(vals))))
    w('| arms scored | %d | %d |' % (sum(1 for e in head if good(other.get(e['key']))),
                                    sum(1 for e in head if good(cards.get(e['key'])))))
    w('')
    w('| rank | arm | verdict %s / %s | R1 | R2 no end | R3a | R4 C_pose cf | R5 | planner %s | '
      'planner %s |' % (label_other, label_this, label_other, label_this))
    w('|---:|---|---|---|---|---|---|---|---|---|')

    def pf(c, f):
        if not good(c):
            return '-'
        return 'pass' if f(c) else 'FAIL'
    for e in head + [x for x in corpus['arms'] if not x.get('headline') and x.get('in_scope')]:
        k = e['key']
        a, b = other.get(k), cards.get(k)
        if a is None and b is None:
            continue
        w('| %s | %s | %s / %s | %s / %s | %s / %s | %s / %s | %s / %s | %s / %s | %s | %s |' % (
            e.get('popularity_rank') or '-', k,
            a['verdict'] if good(a) else '-', b['verdict'] if good(b) else '-',
            pf(a, lambda c: c['rules']['1']['pass']), pf(b, lambda c: c['rules']['1']['pass']),
            pf(a, lambda c: c['rules']['2']['pass_without_end_mount']),
            pf(b, lambda c: c['rules']['2']['pass_without_end_mount']),
            pf(a, lambda c: c['rules']['3']['pass']), pf(b, lambda c: c['rules']['3']['pass']),
            _f(a['rules']['4']['value']) if good(a) else '-',
            _f(b['rules']['4']['value']) if good(b) else '-',
            pf(a, lambda c: c['rules']['5']['pass']), pf(b, lambda c: c['rules']['5']['pass']),
            _fmt_time(_plan_time(other_v0, k)), _fmt_time(_plan_time(v0_dir, k))))
    w('')


def write_summary_v1(out, v0_dir, corpus, meta, compare=None):
    cards = {}
    for e in corpus['arms']:
        pth = os.path.join(out, e['key'] + '.json')
        if os.path.isfile(pth):
            with open(pth) as fh:
                cards[e['key']] = json.load(fh)
    arms = corpus['arms']
    head = [e for e in arms if e.get('headline')]
    ext = [e for e in arms if e.get('set') == 'test' and not e.get('headline')]
    dev = [e for e in arms if e.get('set') == 'development']
    ok_all = [cards[e['key']] for e in head if cards.get(e['key']) and
              not cards[e['key']].get('scorer_failed')]
    # only a candidate the unmodified generator returned with its search finished counts
    # toward a pass in the headline (Codex EXO-579); the rest is shown, labelled, apart
    ok = [c for c in ok_all if (c.get('provenance') or {}).get('counts_in_headline')]
    n_rep = sum(1 for c in ok if c['verdict'] == 'REPRODUCED')
    L = []
    w = L.append
    w('<!-- Generated by tools/run_corpus.py --phase summary from the criteria v1 scorecards '
      'in this directory; do not edit by hand. -->')
    w('')
    w('# Baseline: generator %s, criteria v1, PLAN LEVEL ONLY (EXO-535)' % meta['planner_tag'])
    w('')
    w('**PLAN LEVEL ONLY: every verdict here judges the planner\'s geometry as data. Nothing '
      'scored here is buildable as is: the Fusion build path does not draw the end link yet '
      '(Codex EXO-596), no CAD is made, nothing is printed.** One run per arm at one budget; '
      'the planner\'s results depend on the budget and can change between repeat runs (Codex '
      'EXO-596: YAM complete at 900 s but not always at 300 s; SO-101 link A45 missing even at '
      '900 s), and no repeat runs were made here, so a verdict is that run\'s. The planner\'s '
      'own `coverage` estimate is recorded in the dumps and never used or shown as a result '
      '(it counts same-angle matches only). Versions were not given equal real CPU: gen-v0 and '
      'gen-v2 1,800 s of process CPU per arm; gen-v3 2,700 of its own work units, meant as '
      '1,800 s but not calibrated (YAM used 3,946 s); the real CPU is in every row.')
    w('')
    w('Criteria v1 (Esteban, 2026-11-30, EXO-528) replace the five rules of v0, which the '
      'baseline started with; the v0 table of the same run is `../%s/'
      'summary.md`. v1: 1 every link plans; 2 axes, encoder zero and end mount match the URDF '
      '(shown with and without the end mount, which gen-v0 never builds); 3 the device cannot '
      'reach a configuration the robot cannot: 3a joint limits, exact, is the verdict, 3b '
      'robot self-collision is reported only; 4 C_pose over collision-free device shapes, pass '
      'at 95 percent; 5 print and assembly. Dropped as a rule: "nothing touches but the '
      'stops" (its collisions now lower rule 4) and "full range with a stop at each limit" '
      '(information).' % (meta.get('v0_dirname') or '%s__criteria-v0' % meta['planner_tag']))
    w('')
    budget = _budget_txt(_budgets(list(cards.values())))
    if meta.get('focus_dirs'):
        write_focus(w, corpus, meta['focus_dirs'])
    srcs = {}
    for c in cards.values():
        if c and not c.get('scorer_failed'):
            em = c['rules']['2'].get('end_mount') or {}
            s_ = em.get('flange_source') or 'pinned rule (no corpus flange_link)'
            srcs.setdefault(s_, []).append('%s %s' % (c['arm'], em.get('flange_link', '?')))
    w('Flange frame: one definition for robot and device and for every generator version. '
      'Rule 2c checks the device\'s mount face against it; rule 4 samples the robot\'s flange '
      'pose and asks the device to carry the same frame, fixed on its last rotor. Source: %s.'
      % '; '.join('%s for %d arms (%s)' % (k, len(v), ', '.join(sorted(v)))
                  for k, v in sorted(srcs.items())))
    w('')
    write_glance(w, cards, (('Headline (%d)' % len(head), head),
                            ('Extended', ext), ('Development arm', dev)), budget)
    w('**%d of %d reproduced under v1** (headline set, plan-level: the planner\'s geometry, '
      'no CAD, no print). Scorer %s; %s.' % (n_rep, len(head), (ok_all[0].get('scorer') if ok_all
                                                                 else '?'), budget))
    w('')
    rep_all = [(e, cards[e['key']]) for e in arms if cards.get(e['key']) and
               cards[e['key']].get('verdict') == 'REPRODUCED']
    w('Reproduced under criteria v1, any set: %s.' % ('; '.join(
        '%s (%s; %s)' % (e['key'], e.get('set') if not e.get('headline') else 'headline',
                         glance(c)['shipped_txt']) for e, c in rep_all) or 'none'))
    if meta.get('note'):
        w('')
        w('**%s**' % meta['note'])
    w('')
    w('Rule 1 (owner, 2026-12-01): the plan the generator returns within the common budget '
      'must be complete and valid: every link between joints present, each one connected '
      'body reaching its interfaces, none refused. A crash, a refusal, a missing or '
      'disconnected link, or no complete plan within the budget fails it. The end link is '
      'judged by rule 2 (the gripper mount): a version that plans none fails rule 2c and what '
      'follows from the missing stop (2b, 3a); an end link a version does plan must be valid '
      '(refused, disconnected or off its rotor fails rule 1). Whether the search '
      'finished or the budget stopped it is information (the "generator" column). A plan the '
      'adapter rescued with its first-joint seed fails rule 1 (the unmodified generator '
      'crashed); it is scored and shown so the other rules have numbers. Native candidates: '
      '%d of %d headline arms.' % (len(ok), len(head)))
    w('')
    w('By candidate (%s):' % budget)
    w('')
    w('| candidate | arms | R1 | R2 | R2 without end mount | R3a | R4 >= 95 % | R5 | '
      'rule 4 mean |')
    w('|---|---:|---:|---:|---:|---:|---:|---:|---:|')
    for lab in ('native, finished', 'native, stopped by budget', 'rescued, finished',
                'rescued, stopped by budget', 'native, cut short', 'rescued, cut short',
                'no plan'):
        grp = [c for c in ok_all if (c.get('provenance') or {}).get('label') == lab]
        if not grp:
            continue
        w('| %s | %d | %d | %d | %d | %d | %d | %d | %s |' % (
            lab, len(grp), sum(c['rules']['1']['pass'] for c in grp),
            sum(c['rules']['2']['pass'] for c in grp),
            sum(c['rules']['2']['pass_without_end_mount'] for c in grp),
            sum(c['rules']['3']['pass'] for c in grp),
            sum(bool(c['rules']['4']['pass']) for c in grp),
            sum(c['rules']['5']['pass'] for c in grp),
            _f(_mean([c['rules']['4']['value'] for c in grp]))))
    w('')
    vals = [(c['rules']['4']['value'], c['arm']) for c in ok
            if c['rules']['4']['value'] is not None]
    vals_all = [(c['rules']['4']['value'], c['arm']) for c in ok_all
                if c['rules']['4']['value'] is not None]
    if vals_all:
        w('- Rule 4 over all %d scored headline candidates, any provenance (information): mean '
          '%.3f, worst %.3f (%s).' % (len(vals_all), _mean([v for v, _a in vals_all]),
                                     min(vals_all)[0], min(vals_all)[1]))
    if vals:
        w('- Rule 4, C_pose over collision-free device shapes, native finished candidates: '
          'mean %.3f over %d arms, worst %.3f (%s); C_pos the same way: mean %s.'
          % (_mean([v for v, _a in vals]), len(vals), min(vals)[0], min(vals)[1],
             _f(_mean([c['rules']['4'].get('C_pos_cf') for c in ok]))))
    w('- Arms passing rules 1, 2 without the end mount, 3a and 5 together: %d of %d.'
      % (sum(1 for c in ok if c.get('passes_1_2noend_3a_5')), len(head)))
    w('')
    w('## Pass count per rule (headline %d)' % len(head))
    w('')
    w('%s; native finished candidates only.' % (budget[0].upper() + budget[1:]))
    w('')

    def cnt(f):
        return sum(1 for c in ok if f(c))
    w('| rule | pass |')
    w('|---|---:|')
    w('| 1 every link built (complete within the budget; no refusal, no crash; one connected '
      'body each; a planned end link valid) | %d |'
      % cnt(lambda c: c['rules']['1']['pass']))
    w('| 2 axes, encoder zero and end mount | %d |' % cnt(lambda c: c['rules']['2']['pass']))
    w('| 2 without the end mount (axes and encoder zero) | %d |'
      % cnt(lambda c: c['rules']['2']['pass_without_end_mount']))
    w('| 2a axes on the URDF axes | %d |'
      % cnt(lambda c: (c['rules']['2'].get('axes') or {}).get('pass')))
    w('| 2b encoder zero defined | %d |'
      % cnt(lambda c: (c['rules']['2'].get('encoder') or {}).get('pass')))
    w('| 2c end mount | %d |'
      % cnt(lambda c: (c['rules']['2'].get('end_mount') or {}).get('pass')))
    w('| 3a no stop lets a joint pass a URDF limit (the rule 3 verdict) | %d |'
      % cnt(lambda c: c['rules']['3']['pass']))
    w('| 3b robot self-collision (reported only): computed on | %d arms |'
      % cnt(lambda c: c['rules']['3']['3b'].get('computed')))
    for m in ('90', '95', '99'):
        w('| 4 C_pose over collision-free device shapes >= %s percent%s | %d |'
          % (m, ' (the pass mark)' if m == '95' else ' (information)',
             cnt(lambda c: c['rules']['4']['at'].get(m))))
    w('| 5 print and assembly | %d |' % cnt(lambda c: c['rules']['5']['pass']))
    w('| all (REPRODUCED under v1) | %d |' % n_rep)
    w('')
    w('## Failure reasons under v1 (headline; arms with the reason)')
    w('')
    tally = {}
    for c in ok:
        for code in set(c.get('reason_codes', [])):
            tally.setdefault(code, []).append(c['arm'])
    w('| reason | arms | which |')
    w('|---|---:|---|')
    for code, who in sorted(tally.items(), key=lambda kv: (-len(kv[1]), kv[0])):
        w('| %s | %d | %s |' % (code, len(who), ', '.join(sorted(who))))
    w('')
    over = []
    for c in ok:
        for j in c['rules']['3']['3a']['joints']:
            if not j['passes']:
                over.append('%s %s' % (c['arm'], j['joint']))
    w('Rule 3a failures by joint (headline): %s.' % ('; '.join(over) or 'none'))
    w('')
    for title, group in (('Headline set (%d)' % len(head), head), ('Extended set', ext),
                         ('Development arm', dev)):
        w('## ' + title)
        w('')
        w('%s.' % (budget[0].upper() + budget[1:]))
        w('')
        w(HEAD_V1)
        for e in group:
            if not e.get('in_scope'):
                w('| %s | %s | | out of scope (%s), not run | | | | | | | | | | | | |'
                  % (e.get('popularity_rank') or '-', e['key'], e.get('in_scope_reason', '')))
            else:
                w(_row_v1(e, cards.get(e['key'])))
        w('')
    b3 = [(e['key'], cards[e['key']]['rules']['3']['3b']) for e in arms
          if cards.get(e['key']) and not cards[e['key']].get('scorer_failed') and
          cards[e['key']]['rules']['3']['3b'].get('computed')]
    w('## Rule 3b, reported only')
    w('')
    w('Of the device\'s configurations inside the URDF limits and free of device collisions '
      '(%s samples each), the share the robot can also take without hitting itself; robot '
      'self-collision only, no table, non-adjacent links. Computed where a robot collision '
      'model exists: %s. Every other arm: not computed, needs robot meshes (not a pass).'
      % (b3[0][1]['samples'] if b3 else '-', '; '.join(
          '%s %.3f (%d of %d, model: %s)' % (k, v['share_robot_also_reaches'],
                                             v['robot_also_free'], v['device_collision_free'],
                                             v['model'])
          for k, v in b3) or 'none'))
    w('')
    if compare:
        compare_v1(w, out, v0_dir, cards, corpus, *compare)
    w('## Information carried over from v0')
    w('')
    w('- "Full range with a stop at each limit" (v0 rule 3) and "nothing touches but the '
      'stops" (v0 rule 4) are kept in each v1 scorecard under `information`, with the dead '
      'wedge per capped joint, the degrees lost, the collision-free share of random poses and '
      'the witness poses. Full table: `../%s/summary.md`.'
      % (meta.get('v0_dirname') or '%s__criteria-v0' % meta['planner_tag']))
    w('- Rule 4 counts only device shapes the rule 4 proxies find free of collisions, so a '
      'device collision or a joint blocked before its stop lowers the percentage. A shape is '
      'checked for collisions up to %s times per sample (the same shape first, then other '
      'least-squares solutions): the percentage is a lower bound.'
      % (ok[0]['parameters'].get('C_CF_TRIES') if ok else '-'))
    w('- What the number does not cover: plan level only (no CAD, no print, no stiffness); '
      'sampled estimates for rule 4 and 3b; proxies leave out fillets, rounds, cables and the '
      'operator.')
    w('')
    with open(os.path.join(out, 'summary.md'), 'w') as fh:
        fh.write('\n'.join(L) + '\n')
    print('summary v1: %d of %d reproduced (headline)' % (n_rep, len(head)))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--planner-root', required=True)
    ap.add_argument('--planner-tag', required=True)
    ap.add_argument('--corpus', default=os.path.join(REPO, 'arms', 'corpus.json'))
    ap.add_argument('--out', required=True)
    ap.add_argument('--phase', default='all',
                    choices=['plan', 'score', 'check', 'rederive', 'stoponly', 'summary', 'all'])
    ap.add_argument('--rule4-lock', default='',
                    help='a lock file: --phase check runs rule 4 only while holding it')
    ap.add_argument('--checker-root', default='',
                    help='an export of the checker (git archive <commit> checker arms yam, with '
                         'a COMMIT file): --phase check scores with it as scorer checker-1')
    ap.add_argument('--jobs', type=int, default=2)
    ap.add_argument('--budget', type=float, default=2700.0,
                    help='planner time budget per arm, s of process CPU time (plan_dump stops '
                         'starting axis-sign combinations)')
    ap.add_argument('--hard', type=float, default=5400.0,
                    help='hard wall-clock limit per planner run, s (killed: TIMEOUT)')
    ap.add_argument('--score-hard', type=float, default=5400.0,
                    help='hard wall-clock limit per scorer run, s')
    ap.add_argument('--arms', default='', help='comma separated keys, run in this order '
                    '(default: all, corpus order)')
    ap.add_argument('--skip-done', action='store_true',
                    help='skip arms whose plan run (plan phase) or scorecard (score phase) '
                         'already exists')
    ap.add_argument('--out-v1', default='', help='criteria v1 scorecards and summary here')
    ap.add_argument('--dumps', default='', help='read the plan dumps from this directory '
                    '(default OUT/dumps): re-score stored plans without planning again')
    ap.add_argument('--compare-v1', default='',
                    help='OTHER_V1_DIR,OTHER_V0_DIR,LABEL: add a comparison table to the v1 '
                         'summary')
    ap.add_argument('--note', default='', help='a sentence for the v1 summary header')
    ap.add_argument('--scorer', default='scorer-3', choices=['scorer-3', 'checker-1'],
                    help='the summary phase: which cards --out-v1 holds')
    ap.add_argument('--scorer3-v1', default='',
                    help='with --scorer checker-1: the scorer-3 v1 cards to compare with')
    ap.add_argument('--focus', default='', help='LABEL=V1_DIR,...: the focus-set table at the top '
                    'of the v1 summary, one column group per generator version')
    ap.add_argument('--robot-meshes', action='append', default=[],
                    help='ARM=DIR: the robot\'s own mesh files for rule 3b of v1 (data only)')
    a = ap.parse_args(argv)
    a.out = os.path.abspath(a.out)
    a.out_v1 = os.path.abspath(a.out_v1) if a.out_v1 else ''
    a.dumps = os.path.abspath(a.dumps) if a.dumps else ''
    os.makedirs(a.out, exist_ok=True)
    corpus_path = os.path.abspath(a.corpus)
    with open(corpus_path) as fh:
        corpus = json.load(fh)
    only = [x for x in a.arms.split(',') if x]
    arms = arms_of(corpus, only)
    meta = {'planner_tag': a.planner_tag, 'planner_root': os.path.abspath(a.planner_root),
            'budget_s': a.budget, 'hard_s': a.hard, 'score_hard_s': a.score_hard,
            'jobs': a.jobs, 'corpus': os.path.relpath(corpus_path, REPO),
            'python': sys.version.split()[0]}
    mp = os.path.join(a.out, 'run_meta.json')
    old = {}
    if os.path.isfile(mp):
        with open(mp) as fh:
            old = json.load(fh)
    old.update(meta)
    old.setdefault('phases', []).append({'phase': a.phase, 'arms': sorted(only) or 'all',
                                         'started': time.strftime('%Y-%m-%d %H:%M:%S')})
    with open(mp, 'w') as fh:
        json.dump(old, fh, indent=1)
    if a.phase in ('plan', 'all'):
        phase_plan(a, corpus_path, arms)
    if a.phase in ('score', 'all'):
        phase_score(a, corpus_path, arms)
    if a.phase == 'rederive':
        phase_rederive(a, corpus_path, arms)
    if a.phase == 'stoponly':
        phase_stoponly(a, corpus_path, arms)
    if a.phase == 'check':
        if not a.checker_root or not a.out_v1:
            raise SystemExit('--phase check needs --checker-root and --out-v1')
        phase_check(a, corpus_path, arms)
    if a.phase in ('summary', 'all'):
        old['v0_dirname'] = os.path.basename(a.out)
        old['v1_dirname'] = os.path.basename(a.out_v1) if a.out_v1 else ''
        old['note'] = a.note
        old['focus_dirs'] = [(x.split('=', 1)[0], os.path.abspath(x.split('=', 1)[1]))
                             for x in a.focus.split(',') if x]
        if a.scorer == 'checker-1':
            write_summary_checker(os.path.abspath(a.out_v1), a.scorer3_v1, corpus, old)
            return 0
        write_summary(a.out, corpus, old)
        if a.out_v1:
            cmp_ = None
            if a.compare_v1:
                ov1, ov0, lab = a.compare_v1.split(',')
                cmp_ = (os.path.abspath(ov1), os.path.abspath(ov0), a.planner_tag, lab)
            old['v0_dirname'] = os.path.basename(a.out)
            old['v1_dirname'] = os.path.basename(a.out_v1)
            write_summary_v1(os.path.abspath(a.out_v1), a.dumps or a.out, corpus, old, cmp_)
    return 0


if __name__ == '__main__':
    sys.exit(main())
