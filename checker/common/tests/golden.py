"""Canonical forms of what common computes, so its outputs can be compared with scorer-3's by
digest. fixtures/scorer3_golden.json holds the digests scorer-3 (tools/score_arm.py at
df7949b) produced for these forms on stored dumps (generated once, outside the package, by
running scorer-3 itself; see test_scorer3_golden.py). The functions work on any object with
the attributes scorer-3 and checker.common share, so the same code builds both sides."""
import hashlib
import math
import random

GOLDEN_ARMS = (('gen-v0', 'yam'), ('gen-v0', 'piper'), ('gen-v0', 'franka_panda'),
               ('gen-v0', 'ur5e'), ('gen-v0', 'kinova_gen3'), ('gen-v0', 'sawyer'),
               ('gen-v0', 'xarm6'), ('gen-v2', 'yam'), ('gen-v2', 'so101'),
               ('gen-v2', 'franka_panda'))
POSE_SEED = 614


def digest(obj):
    """sha256 of the repr: floats print their shortest round-trip form, so equal digests mean
    bit-identical numbers."""
    return hashlib.sha256(repr(obj).encode()).hexdigest()


def prim_sig(p):
    if p is None:
        return None
    return (p.kind, repr(p.dims), p.R, p.t, p.c, p.r,
            None if p.ero is None else (p.ero.kind, repr(p.ero.dims), p.ero.c, p.ero.r))


def part_sig(pt):
    return (pt.name, pt.body, pt.joint, pt.role, pt.sym_axis, pt.c, pt.r,
            [prim_sig(p) for p in pt.prims])


def model_form(model, dump):
    """Parts, exempt pairs, axes, frames, body spheres, notes, link placement, end link."""
    return ([part_sig(p) for p in model.parts], model.exempt_list, model.axis, model.frames,
            model.body_sphere, model.notes, [model.link_module(L) for L in dump['links']],
            model.end_attach)


def poses(n_joints, k=6):
    """k fixed joint vectors (deg) for posed comparisons."""
    rnd = random.Random(POSE_SEED)
    return [[rnd.uniform(-170.0, 170.0) for _ in range(n_joints)] for _ in range(k)]


def posed_form(model):
    """Body transforms and every body pair's hits at the fixed poses."""
    out = []
    for qd in poses(model.n):
        Ts = model.body_T([math.radians(v) for v in qd])
        hits = []
        for bi in range(model.n + 1):
            for bj in range(bi + 1, model.n + 1):
                hits.append([(a.name, b.name, a.prims.index(h[0]), b.prims.index(h[1]))
                             for a, b, h in model.pair_hits(bi, bj, Ts)])
        out.append((Ts, hits))
    return out


def stops_form(rows):
    """Per joint: (device_free, device_interval_deg, engagement {'radial', 'axial'} or None)."""
    return [(r['device_free'], r.get('device_interval_deg'), r.get('engagement_mm') or None)
            for r in rows]


def urdf_form(urdf, entry):
    """Every joint record, and every arm link's frame at the fixed poses."""
    names = list(entry['arm_joints'])
    frames = []
    for qd in poses(len(names), 3):
        q = dict(zip(names, [math.radians(v) for v in qd]))
        frames.append([urdf.link_frame(urdf.joints[jn]['child'], q) for jn in names])
    return (sorted((k, sorted(v.items())) for k, v in urdf.joints.items()), frames)


def planted_windows(dump, urdf, entry):
    """Planner stop windows (gen-v3 `planner_stop_windows_deg`) planted on a stored dump: four
    kinds in turn (inside the limits, reaching past the lower limit so ignored, near the upper
    limit, a 1 deg window at the lower limit), so the branch rule of joint_stops is exercised."""
    win = {}
    for k, (m, jn) in enumerate(zip(dump['modules'], entry['arm_joints'])):
        j = urdf.joints[jn]
        if j['lower'] is None:
            continue
        lo, hi = math.degrees(j['lower']), math.degrees(j['upper'])
        win[m['label']] = [[lo + 20.0, hi], [lo - 5.0, hi], [hi - 30.0, hi], [lo, lo + 1.0]][k % 4]
    return win


def windows_form(rows):
    """Per joint: the interval, the reference it was measured from, the window and its match."""
    return [(r.get('device_interval_deg'), r.get('contacts_measured_from_deg'),
             r.get('planner_window_deg'), r.get('planner_window_matches')) for r in rows]
