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
    out = []
    for a in corpus['arms']:
        if only and a['key'] not in only:
            continue
        out.append(a)
    return out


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
    with ThreadPoolExecutor(max_workers=a.jobs) as ex:
        list(ex.map(job, todo))


def phase_score(a, corpus_path, arms):
    dumps = os.path.join(a.out, 'dumps')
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
            with open(os.path.join(a.out, key + '.json'), 'w') as fh:
                json.dump(stub, fh, indent=1)
        print('score %-20s %s in %.0f s' % (key, 'TIMEOUT' if r['killed_at_s'] else
                                            'rc %s' % r['returncode'], r['wall_s']), flush=True)
        return r
    todo = [e for e in arms if e.get('in_scope')]
    with ThreadPoolExecutor(max_workers=a.jobs) as ex:
        list(ex.map(job, todo))


def write_summary(out, corpus, meta):
    raise SystemExit('summary: not written yet')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--planner-root', required=True)
    ap.add_argument('--planner-tag', required=True)
    ap.add_argument('--corpus', default=os.path.join(REPO, 'arms', 'corpus.json'))
    ap.add_argument('--out', required=True)
    ap.add_argument('--phase', default='all', choices=['plan', 'score', 'summary', 'all'])
    ap.add_argument('--jobs', type=int, default=5)
    ap.add_argument('--budget', type=float, default=2700.0,
                    help='planner time budget per arm, s (plan_dump stops starting combinations)')
    ap.add_argument('--hard', type=float, default=4500.0,
                    help='hard wall-clock limit per planner run, s (killed: TIMEOUT)')
    ap.add_argument('--score-hard', type=float, default=5400.0,
                    help='hard wall-clock limit per scorer run, s')
    ap.add_argument('--arms', default='', help='comma separated keys (default: all)')
    a = ap.parse_args(argv)
    a.out = os.path.abspath(a.out)
    os.makedirs(a.out, exist_ok=True)
    corpus_path = os.path.abspath(a.corpus)
    with open(corpus_path) as fh:
        corpus = json.load(fh)
    only = set(x for x in a.arms.split(',') if x)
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
    if a.phase in ('summary', 'all'):
        write_summary(a.out, corpus, old)
    return 0


if __name__ == '__main__':
    sys.exit(main())
