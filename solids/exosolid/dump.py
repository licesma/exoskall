"""Reading an `exo-plan-dump/1` (tools/plan_dump.py is the authority on the format)."""
import hashlib
import json
import os

FORMAT = 'exo-plan-dump/1'
REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))


class DumpError(ValueError):
    pass


def load(path):
    with open(path) as fh:
        d = json.load(fh)
    if d.get('format') != FORMAT:
        raise DumpError('%s: format %r, expected %r' % (path, d.get('format'), FORMAT))
    d['_path'] = os.path.abspath(path)
    return d


def tag(d):
    return (d.get('planner') or {}).get('tag') or '?'


def urdf_path(d):
    """The URDF the dump names (repo-relative), and whether its sha256 matches the dump's."""
    p = d.get('urdf')
    if not p:
        return None, None
    full = p if os.path.isabs(p) else os.path.join(REPO, p)
    if not os.path.isfile(full):
        return full, None
    with open(full, 'rb') as fh:
        sha = hashlib.sha256(fh.read()).hexdigest()
    return full, sha == d.get('urdf_sha256')


def modules(d):
    return d.get('modules') or []


def module_by_label(d):
    return dict((m['label'], m) for m in modules(d))


def frame_of(m):
    """(R, t) of a dump module."""
    return m['R'], m['t']


def reference_pose_deg(d):
    """The plan's reference pose {label: deg} and where it came from. gen-v2 and later record
    the planner's own (`planner_reference_pose_deg`); gen-v0 and gen-v1 dumps carry none, so
    their plan is drawn at q = 0, the pose its frames are given in."""
    ref = d.get('planner_reference_pose_deg')
    labels = [m['label'] for m in modules(d)]
    if ref:
        return dict((lab, float(ref.get(lab, 0.0))) for lab in labels), 'planner_reference_pose_deg'
    return dict((lab, 0.0) for lab in labels), 'none in the dump: q = 0 (the frames the plan is drawn at)'


def end_link(d):
    return d.get('end_link')


def tool_of(E):
    """The end link's tool box (gen-v3 records it as planner_tool), or None."""
    if not E:
        return None
    return E.get('planner_tool') or E.get('tool')
