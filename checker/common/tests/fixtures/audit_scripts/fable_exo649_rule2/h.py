"""Scratch harness for EXO-649 (reads the exported commit only)."""
import sys, math, copy, json
sys.path.insert(0, '/tmp/exo649/src')
sys.dont_write_bytecode = True
from checker.common.testing import arm_of, stored_dump, stored_arm, load_fixture, patched_dump
from checker.common.transforms import *
from checker.rule2_matches_robot import check
from checker.rule2_matches_robot import check as _c
import importlib; C = importlib.import_module("checker.rule2_matches_robot.check")
from checker.rule2_matches_robot.tests.planted import (panda_with_end_link, slide_last_module,
    frame_record, module, link, FLIP_ABOUT_X)

def show(tag, r, info=False):
    print('== %s: %s' % (tag, r.verdict.upper()))
    for x in r.reasons:
        print('   -', x.code, '|', x.text[:160])
    print('   numbers', {k: (round(v, 6) if isinstance(v, float) else v) for k, v in r.numbers.items()})
    if info:
        print('   info', json.dumps(r.information, default=str)[:1500])

def run(tag, d, key=None, info=False):
    try:
        r = check(arm_of(d, key))
    except Exception as e:
        import traceback
        print('== %s: EXCEPTION %s: %s' % (tag, type(e).__name__, e))
        traceback.print_exc(limit=4)
        return None
    show(tag, r, info)
    return r

def rotz(deg):
    a = math.radians(deg)
    return ((math.cos(a), -math.sin(a), 0.0), (math.sin(a), math.cos(a), 0.0), (0.0, 0.0, 1.0))
