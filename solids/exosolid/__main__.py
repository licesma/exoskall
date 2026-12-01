"""python -m exosolid <dump.plan.json> --out <dir> [--pose ...] [--check-pose ...]

Builds the arm a plan dump (exo-plan-dump/1) describes as B-rep solids, headless: a STEP
assembly, PNG views and a JSON build report in <dir>.
"""
import argparse
import sys

from . import build as B


def main(argv=None):
    ap = argparse.ArgumentParser(prog='python -m exosolid', description=__doc__.split('\n')[0])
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
                         'the stand-in drawn from the dump')
    ap.add_argument('--no-render', action='store_true')
    ap.add_argument('--no-interference', action='store_true')
    ap.add_argument('--no-brep-check', action='store_true',
                    help='skip the B-rep boolean beside every mesh overlap (much faster with a real module)')
    ap.add_argument('--no-auto-poses', action='store_true',
                    help='skip the three automatic poses (every joint at 25, 50 and 75 percent of its window)')
    ap.add_argument('--prefix', default=None, help='file name prefix (default <tag>__<arm>)')
    a = ap.parse_args(argv)
    res = B.build(a.dump, a.out, pose_text=a.pose, check_poses=a.check_pose, module_step=a.module_step,
                  render=not a.no_render, interference=not a.no_interference, prefix=a.prefix,
                  brep_check=not a.no_brep_check, auto_poses=not a.no_auto_poses)
    rep = res[0] if isinstance(res, tuple) else res
    ok = rep.get('all_parts_one_valid_closed_solid')
    print('done: %s parts, all one valid closed solid: %s; missing: %s; report in %s'
          % (len(rep.get('parts') or []), ok, [m['part'] for m in rep.get('missing') or []], a.out))
    return 0 if ok or ok is None else 1


if __name__ == '__main__':
    sys.exit(main())
