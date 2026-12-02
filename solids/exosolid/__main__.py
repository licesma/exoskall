"""python -m exosolid <dump.plan.json> --out <dir> [--pose ...] [--check-pose ...]

Builds the arm a plan dump (exo-plan-dump/1) describes as B-rep solids, headless: a STEP
assembly, the device as a URDF package (one mesh per part), PNG views and a JSON build report
in <dir>.

Exit codes: 0 built (COMPLETE; or PARTIAL because the planner refused a part; or BUILT, NOT ALL
CHECKS PERFORMED, the result naming them); 1 FAIL (a builder failure, an invalid solid, a
failed check, a check that raised, pairs not checked; what could be built is written, marked
partial); 2 input the builder cannot read (one line says why); 3 nothing to build (the dump's
status says the planner did not finish).
"""
import argparse
import os
import sys
import traceback

from . import build as B
from . import dump as D
from . import parts as P

VALUE_OPTIONS = ('--pose', '--check-pose')


def join_negative(argv):
    """`--pose -122.1,95.7` reads the angles as an option to argparse; join such a value to its
    option (`--pose=-122.1,95.7`) first (EXO-713)."""
    out, i = [], 0
    while i < len(argv):
        a = argv[i]
        if a in VALUE_OPTIONS and i + 1 < len(argv) and argv[i + 1].startswith('-') and not argv[i + 1].startswith('--'):
            out.append('%s=%s' % (a, argv[i + 1]))
            i += 2
            continue
        out.append(a)
        i += 1
    return out


class InputError(ValueError):
    pass


class Parser(argparse.ArgumentParser):
    def error(self, message):
        raise InputError('%s (python -m exosolid --help)' % message)


def main(argv=None):
    ap = Parser(prog='python -m exosolid', description=__doc__.split('\n')[0],
                epilog=__doc__.split('\n\n', 2)[-1], formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('dump', help='a scores/*/dumps/<arm>.plan.json')
    ap.add_argument('--out', required=True, help='output directory')
    ap.add_argument('--pose', default=None,
                    help='joint angles in deg: "A4=-25,A2=10" (labels or URDF joint names) or one '
                         'value per arm joint "0,0,0,-25,0,0"; unnamed joints stay at the plan\'s '
                         'reference pose')
    ap.add_argument('--check-pose', action='append', default=[],
                    help='an extra pose (same syntax) for the pairwise interference check; repeatable')
    ap.add_argument('--module-step', default=None,
                    help='a real module STEP in the module frame to place at every joint instead of '
                         'the stand-in drawn from the dump (needs --module-map)')
    ap.add_argument('--module-map', default=None,
                    help='the module STEP\'s body sides (exo-module-map/1 JSON: which body rides the '
                         'stator, which the rotor, whether the STEP carries the rotor screws)')
    ap.add_argument('--no-render', action='store_true')
    ap.add_argument('--no-interference', action='store_true')
    ap.add_argument('--no-witnesses', action='store_true',
                    help='skip the collision witnesses the dump records (planner_range_gate) and '
                         'solids/witness_poses.json')
    ap.add_argument('--prefix', default=None, help='file name prefix (default <tag>__<arm>)')
    argv = sys.argv[1:] if argv is None else list(argv)
    argv = join_negative(argv)

    def input_error(why):
        """EXO-876: an input error (a retired option, a module STEP without its map) removes this
        input's earlier outputs, so they never look current, and nobody else's."""
        try:
            known = ap.parse_known_args(argv)[0]
            B.clear_for_input(known.out, known.dump, known.prefix)
        except InputError:
            pass
        print('ERROR: %s' % why, flush=True)
        return B.EXIT_INPUT
    try:
        a = ap.parse_args(argv)
    except InputError as e:
        return input_error(str(e))
    if a.module_step and not a.module_map:
        return input_error('--module-step needs --module-map (which bodies ride the stator and which the rotor '
                           'must be stated, not guessed)')
    try:
        rep = B.build(a.dump, a.out, pose_text=a.pose, check_poses=a.check_pose, module_step=a.module_step,
                      module_map=a.module_map, render=not a.no_render, interference=not a.no_interference,
                      prefix=a.prefix, witnesses=not a.no_witnesses)
    except (D.DumpError, P.ModuleMapError) as e:
        print('ERROR: %s' % str(e).replace('\n', ' '), flush=True)
        return B.EXIT_INPUT
    except Exception as e:
        err = B.write_error(a.out, a.dump, a.prefix, traceback.format_exc())
        print('FAIL: the builder stopped: %s: %s (trace in %s)' % (type(e).__name__, str(e).split('\n')[0], err),
              flush=True)
        return B.EXIT_FAIL
    if rep.get('exit_code') == B.EXIT_NOT_BUILT:
        print('%s; report in %s' % (rep['result'], a.out), flush=True)
        return B.EXIT_NOT_BUILT
    print('report in %s' % os.path.join(a.out, '%s.report.json' % (a.prefix or '%s__%s' % (rep['planner_tag'], rep['arm']))),
          flush=True)
    for ln in B.summary_lines(rep):          # the result (FAIL: ...) is the last line printed
        print(ln, flush=True)
    return rep['exit_code']


if __name__ == '__main__':
    sys.exit(main())
