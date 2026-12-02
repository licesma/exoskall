"""Scratch helpers for the EXO-643 review (not part of the repo)."""
import sys, os, json
SRC = os.environ.get('EXO643_SRC', '/tmp/exo643_fable/src')
sys.path.insert(0, SRC)
from checker.common.testing import (arm_of, forget_urdf_hash, load_fixture, patched_dump,
                                    stored_arm, stored_dump, urdf_with_limits)
from checker.common.arm import DEFAULT_CORPUS, corpus_entry, urdf_path_of, load_arm
from checker.rule3_no_extra_reach import check
C = sys.modules['checker.rule3_no_extra_reach.check']

def judge(arm, samples=0):
    return check(arm, r3b_samples=samples)

def link(dump, name):
    return [L for L in dump['links'] if L['name'] == name][0]

def show(r, mods=None):
    print('  verdict:', r.verdict, '| codes:', r.codes)
    for j in r.information['joints']:
        if mods and j['module'] not in mods:
            continue
        print('   %s %-18s lim %s  eng %s  contacts %s from %s  win %s  pass %s  code %s' % (
            j['module'], j['joint'],
            None if j['urdf_limits_deg'] is None else [round(v, 3) for v in j['urdf_limits_deg']],
            None if j['engagement_mm'] is None else {k: round(v, 3) for k, v in j['engagement_mm'].items()},
            None if j['contacts_deg'] is None else [round(v, 4) for v in j['contacts_deg']],
            j['contacts_measured_from_deg'], j.get('planner_window_deg'), j['passes'], j['code']))
