"""EXO-672 item 4: NEVER HAND BACK A WORSE PLAN. Plans every focus arm (EXO-615: the six best
ranked arms of arms/corpus.json and YAM) with the current planner, one fresh process per arm,
one arm at a time, and compares each with the record kept in tools/test_gen_focus.json. A
change that makes any arm worse fails:

  * complete -> partial (`plan_status`), or more parts refused;
  * more device contacts at the reference pose (one makes rule 4 zero);
  * the end link lost (planned, with a stop or an index mark, and a mount on the flange), or
    its face's tool side blocked at q = 0 (rule 2c);
  * the planner's own device coverage (`coverage.share_device`, rule 4's quantity on the
    planner's proxies) lower by more than COV_TOL.

Better results are reported; `--record` writes them as the new record (review the diff).

    python3 tools/test_gen_focus.py                 # replay: minutes
    python3 tools/test_gen_focus.py --search        # plan at QUICK_BUDGET: about an hour
    python3 tools/test_gen_focus.py --slow          # plan at the full budget: hours
    python3 tools/test_gen_focus.py --arms ur5e,so101
    python3 tools/test_gen_focus.py --search --record   # store this run as the record
    python3 tools/test_gen_focus.py --search --arms yam,ur5e --out /tmp/a.json   # one half
    python3 tools/test_gen_focus.py --merge /tmp/a.json,/tmp/b.json   # store halves as record

Three modes, one record each. REPLAY (the default, a few minutes): each arm's recorded answer
(sign combination, slides, stop windows, from the last --search or --slow record) is sized
again by `plan_at` and judged again (parts, contacts at the reference pose, end link, device
coverage on COV_SAMPLES configurations): it catches a change in routing, end link, proxies
or coverage, not in the search. SEARCH: `plan_arm` at QUICK_BUDGET work units (about CPU
seconds, sweepgen.WORK_*), the range gate off. SLOW: `plan_arm` at SLOW_BUDGET with the
gate. The planner's numbers are its own estimate; the judge is the independent scorer
(EXO-611).
"""
import json
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..'))
RECORD = os.path.join(HERE, 'test_gen_focus.json')
FOCUS = ['yam', 'franka_panda', 'wx250s', 'ur5e', 'so101', 'vx300s', 'kuka_iiwa14']
QUICK_BUDGET = 450.0
SLOW_BUDGET = 1800.0
COV_TOL = 0.01


def _spec(key):
    sys.path.insert(0, os.path.join(HERE, '_adsk_stub'))
    sys.path.insert(0, os.path.join(REPO, 'fusion_scripts', 'BuildArm'))
    import sweepgen as s
    cp = os.path.join(REPO, 'arms', 'corpus.json')
    # EXO-916: every arm from its corpus entry, YAM too (the scored plans use it; the hand
    # written BuildArmGen.YAM_SPEC labels its joints Y1..Y6)
    return s, s.spec_from_entry(s.corpus_entry(key, cp), cp)


def replay_one(key, answer):
    """Size and judge a recorded answer again (no search)."""
    s, spec = _spec(key)
    import rangegate as RG
    c0 = time.process_time()
    sp = dict(spec)
    if answer.get('stop_windows'):
        sp['stop_windows'] = dict((k, tuple(v)) for k, v in answer['stop_windows'].items())
    if answer.get('stop_lanes'):
        sp['stop_lanes'] = dict(answer['stop_lanes'])      # EXO-916 2: each joint's stop lane
    if answer.get('route_variants'):
        sp['route_variants'] = dict(answer['route_variants'])   # EXO-916 5: link shapes
    plan = s.plan_at(sp, answer['combo'], answer['slides'])
    plan['home_contacts'], plan['tool_contacts'] = RG.rest_contacts(plan)
    plan['face_blocked'] = RG.face_blocked(plan)
    cov, st = RG.coverage(plan)
    plan['coverage'] = {'share': cov, 'stats': st, 'share_device': st.get('share_device', 0.0)}
    plan['status'], plan['refused'], plan['joints_without_stop'] = s.plan_status(plan)
    plan['search'] = {'phase_cpu_s': {}, 'phase_work': {}}
    return record_of(plan, key, None, time.process_time() - c0)


def plan_one(key, budget, gate):
    """Plan one arm in THIS process and return its record (plain data)."""
    s, spec = _spec(key)
    c0 = time.process_time()
    plan = s.plan_arm(spec, budget_s=budget, gate=gate)
    return record_of(plan, key, budget, time.process_time() - c0)


def record_of(plan, key, budget, cpu):
    E = plan.get('end_link')
    end_ok = bool(E is not None and not E.get('refused') and not E.get('flange_refused')
                  and (E.get('stop') or E.get('index')) and E.get('mount_ring'))
    cov = plan.get('coverage') or {}
    se = plan['search']
    return {'arm': key, 'budget': budget, 'status': plan['status'],
            'refused': list(plan['refused']),
            'joints_without_stop': list(plan['joints_without_stop']),
            'home_contacts': [list(p) for p in plan.get('home_contacts') or []],
            'tool_contacts': list(plan.get('tool_contacts') or []),
            'face_blocked': list(plan.get('face_blocked') or []),
            'end_link': end_ok,
            'coverage_device': round(cov.get('share_device') or 0.0, 4),
            'coverage_tool': round(cov.get('share') or 0.0, 4),
            'coverage_samples': (cov.get('stats') or {}).get('samples'),
            'outside_stops': (cov.get('stats') or {}).get('outside_stops'),
            'branch': (cov.get('stats') or {}).get('branch'),
            'windows': se.get('wedges'),
            'combos': [len(se.get('full') or []), se.get('combos_total')],
            'finished': se.get('finished'), 'taken': [se.get('taken_k'), se.get('taken_from')],
            'cpu_s': round(cpu, 1), 'work': round(se.get('work') or 0.0, 1),
            'phase_cpu_s': dict((k, round(v, 1)) for k, v in se['phase_cpu_s'].items()),
            'phase_work': dict((k, round(v, 1)) for k, v in se['phase_work'].items()),
            'stops': dict((k, {'travel_deg': round(v_['travel_deg'], 3),
                               'lane': v_['lane_r_out'], 'sf_low': round(v_['sf'][0], 3),
                               'chords_mm': [round(c_, 3) for c_ in v_['root_chord_mm']],
                               'under_safety': v_['under_safety']})
                          for k, v_ in ((r_['joint'], r_) for r_ in
                                        _strength(plan))),
            'answer': {'combo': plan['combo'], 'slides': plan['slides'],
                       'stop_windows': dict((k, list(v['window']))
                                            for k, v in plan['stops'].items()
                                            if v.get('window')),
                       'stop_lanes': dict((k, v.get('stop_lane'))
                                          for k, v in plan['stops'].items()),
                       'route_variants': dict(plan.get('route_variants') or {})}}


def _strength(plan):
    import sweepgen as s
    return plan.get('stop_strength') or s.stop_strength(plan)


def worse(new, old):
    """The ways `new` is worse than the record `old` (empty: not worse)."""
    out = []
    if old.get('status') == 'complete' and new['status'] != 'complete':
        out.append('complete -> %s (refused %s, no stop %s)' % (
            new['status'], new['refused'], new['joints_without_stop']))
    if len(new['refused']) > len(old.get('refused', [])):
        out.append('refused %s -> %s' % (old.get('refused'), new['refused']))
    if len(new['home_contacts']) > len(old.get('home_contacts', [])):
        out.append('contacts at the reference pose %d -> %d: %s' % (
            len(old.get('home_contacts', [])), len(new['home_contacts']),
            new['home_contacts'][:3]))
    if len(new.get('face_blocked', [])) > len(old.get('face_blocked', [])):
        out.append('the mount face\'s tool side is blocked at q = 0: %s' % new['face_blocked'])
    if old.get('end_link') and not new['end_link']:
        out.append('the end link (stop or index, mount) is lost')
    # EXO-916 2: a stop block whose root chord is under the owner's 3 mm wall, or a stop under
    # its safety factor, is a worse stop
    def weak(rec):
        return sorted(k for k, v in (rec.get('stops') or {}).items()
                      if v['under_safety'] or min(v['chords_mm']) < 3.0)
    if len(weak(new)) > len(weak(old)):
        out.append('stops under the 3 mm chord or the safety factor %s -> %s'
                   % (weak(old), weak(new)))
    if new['coverage_device'] < old.get('coverage_device', 0.0) - COV_TOL:
        out.append('device coverage %.3f -> %.3f' % (old['coverage_device'],
                                                    new['coverage_device']))
    return out


def main(argv):
    if '--merge' in argv:
        # EXO-916: store the records of --out files (comma separated) as the record
        record = {}
        if os.path.exists(RECORD):
            with open(RECORD) as fh:
                record = json.load(fh)
        for path in argv[argv.index('--merge') + 1].split(','):
            with open(path) as fh:
                for mode_, got_ in json.load(fh).items():
                    record.setdefault(mode_, {}).update(got_)
                    print('merged %s (%s) from %s' % (sorted(got_), mode_, path))
        with open(RECORD, 'w') as fh:
            json.dump(record, fh, indent=1, sort_keys=True)
        return 0
    if '--one' in argv:
        key = argv[argv.index('--one') + 1]
        if '--replay' in argv:
            rec = replay_one(key, json.loads(argv[argv.index('--replay') + 1]))
        else:
            budget = float(argv[argv.index('--budget') + 1])
            rec = plan_one(key, budget, gate='--gate' in argv)
        print('RESULT ' + json.dumps(rec))
        return 0
    slow = '--slow' in argv
    mode = 'slow' if slow else 'search' if '--search' in argv else 'replay'
    budget = SLOW_BUDGET if slow else QUICK_BUDGET
    arms = FOCUS
    if '--arms' in argv:
        arms = argv[argv.index('--arms') + 1].split(',')
    record = {}
    if os.path.exists(RECORD):
        with open(RECORD) as fh:
            record = json.load(fh)
    got, fails = {}, []
    for key in arms:
        cmd = [sys.executable, os.path.abspath(__file__), '--one', key, '--budget', str(budget)]
        if slow:
            cmd.append('--gate')
        if mode == 'replay':
            src_ = (record.get('slow') or {}).get(key) or (record.get('search') or {}).get(key)
            if not src_ or not src_.get('answer'):
                print('skip %s: no recorded answer to replay (run --search --record)' % key)
                continue
            cmd += ['--replay', json.dumps(src_['answer'])]
        t0 = time.time()
        p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                           universal_newlines=True)
        line = [ln for ln in p.stdout.splitlines() if ln.startswith('RESULT ')]
        if p.returncode != 0 or not line:
            print('FAIL %s: the planner crashed\n%s' % (key, p.stderr[-2000:]))
            fails.append(key)
            continue
        rec = json.loads(line[-1][len('RESULT '):])
        got[key] = rec
        old = (record.get(mode) or {}).get(key)
        bad = worse(rec, old) if old else []
        print('%s %-12s %s, refused %s, home contacts %d, tool %s, end link %s, device coverage '
              '%.3f (with tool %.3f; %s outside the stops, %s by another branch), %d of %s '
              'combinations in full, %.0f s CPU for %.0f units (%.0f s wall)%s'
              % ('FAIL' if bad else 'ok  ', key, rec['status'], rec['refused'],
                 len(rec['home_contacts']), 'free' if not rec['tool_contacts'] else
                 'meets %s' % rec['tool_contacts'][:2], 'yes' if rec['end_link'] else 'NO',
                 rec['coverage_device'], rec['coverage_tool'], rec['outside_stops'],
                 rec['branch'], rec['combos'][0], rec['combos'][1], rec['cpu_s'],
                 rec['work'], time.time() - t0,
                 '' if old else ' (no record yet)'))
        for b in bad:
            print('       WORSE than the record: %s' % b)
        if bad:
            fails.append(key)
    if '--out' in argv:
        # EXO-916: this run's records alone, so two halves can run side by side (--merge)
        with open(argv[argv.index('--out') + 1], 'w') as fh:
            json.dump({mode: got}, fh, indent=1, sort_keys=True)
    if '--record' in argv:
        record.setdefault(mode, {}).update(got)
        with open(RECORD, 'w') as fh:
            json.dump(record, fh, indent=1, sort_keys=True)
        print('recorded %d arms (%s) in %s' % (len(got), mode, RECORD))
    print()
    if fails:
        print('FAILED (%d): %s' % (len(fails), fails))
        return 1
    print('all focus arms at least as good as the record (%s)' % mode)
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
