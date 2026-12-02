"""One arm from one plan dump: parts, the device URDF package, poses, checks, clash volumes,
STEP, PNG views, JSON report.

EXO-713: every part the plan names is accounted for (`inventory`), in one of the states
BUILT, REFUSED_BY_PLANNER (the dump says so), BUILDER_FAILURE, INVALID_SOLID, NOT_IN_PLAN or
NOT_DRAWN (a screw head whose carrier was lost); every check is PASS, FAIL or NOT_PERFORMED
with its reason.
EXO-816: the device is exported as a URDF package (export.py) and posed by pinocchio on it
(pose.Device); clash volumes by manifold3d (clash.py) with the intended contacts as data
(contacts.py). The outcome: FAIL (exit 1) on a builder failure, an invalid solid, a failed
check, a check that raised, or pairs NOT CHECKED; COMPLETE only when every check was performed
and passed; a check not performed for a stated reason (an option, nothing measurable) gives
exit 0 with the result saying which; a planner refusal alone gives exit 0, labelled PARTIAL.
"""
import json
import math
import os
import platform
import shutil
import time
import traceback

import numpy as np

from . import check as CK
from . import clash as CL
from . import constants as C
from . import contacts as CT
from . import dump as D
from . import export as X
from . import geom as G
from . import meshes as MS
from . import parts as P
from . import pose as K

EXIT_OK, EXIT_FAIL, EXIT_INPUT, EXIT_NOT_BUILT = 0, 1, 2, 3
WITNESS_FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'witness_poses.json')
SLIDE_TOL_MM = 1e-5
FK_TOL_MM = 1e-6               # the device URDF's body motions against the robot URDF's
FK_TOL_DEG = 1e-6


def _round(x, nd=6):
    """Floats to 9 significant digits (small residuals stay visible), nan and inf to None."""
    if isinstance(x, float):
        return float('%.9g' % x) if math.isfinite(x) else None
    if hasattr(x, 'tolist'):
        return _round(x.tolist(), nd)
    if isinstance(x, dict):
        return dict((k, _round(v, nd)) for k, v in x.items())
    if isinstance(x, (list, tuple)):
        return [_round(v, nd) for v in x]
    return x


# ---------------- the summary ----------------

def _max(rows, key):
    vals = [r[key] for r in rows if isinstance(r.get(key), (int, float))]
    return max(vals) if vals else None


def summarize(rep):
    """The few numbers to read first, all taken from the rest of the report. A measurement
    that did not run is named NOT MEASURED with its reason, never shown as a zero error."""
    inv = rep.get('inventory') or []
    out = {'result': rep.get('result'), 'exit_code': rep.get('exit_code'),
           'dump_status': rep.get('dump_status'),
           'parts': len(rep.get('parts') or []),
           'states': dict((s, [r['part'] for r in inv if r['state'] == s])
                          for s in ('REFUSED_BY_PLANNER', 'BUILDER_FAILURE', 'INVALID_SOLID', 'NOT_DRAWN', 'NOT_IN_PLAN')),
           'checks': dict((k, v.get('state') + (': ' + v['why'] if v.get('why') else ''))
                          for k, v in (rep.get('checks') or {}).items()),
           'failures': rep.get('failures') or []}
    meas = rep.get('measured') or {}
    ax = list(meas.get('module_axes_at_drawn_pose') or []) + list(meas.get('module_axes_at_q0') or []) + list(
        (meas.get('module_axes_at_probe_pose') or {}).get('rows') or [])
    ax_ok = [a for a in ax if 'axis_vs_urdf_deg' in a]
    ax_not = [a for a in ax if 'axis_vs_urdf_deg' not in a]
    if ax_ok:
        out['axis_vs_urdf_max_deg'] = _max(ax_ok, 'axis_vs_urdf_deg')
        out['origin_off_urdf_axis_max_mm'] = _max(ax_ok, 'origin_off_urdf_axis_mm')
        sl = [abs(a['slide_measured_mm'] - a['slide_plan_mm']) for a in ax_ok if 'slide_plan_mm' in a]
        out['slide_vs_plan_max_mm'] = max(sl) if sl else 'NOT MEASURED'
    else:
        out['axis_vs_urdf_max_deg'] = 'NOT MEASURED'
    if ax_not:
        out['axes_not_measured'] = sorted(set('%s: %s' % (a.get('joint'), a.get('not_measured') or a.get('error'))
                                              for a in ax_not))
    fk = rep.get('device_fk_vs_robot') or {}
    if fk.get('rows'):
        out['device_fk_vs_robot_max'] = '%.3g mm, %.3g deg over %d poses' % (
            fk['max_mm'], fk['max_deg'], len(fk['poses']))
    holes, missing, not_meas, sec = [], 0, [], []
    turn, step, n_st, n_meas, n_j, n_jm, n_seg, n_segm = [], [], 0, 0, 0, 0, 0, 0
    radii, unsized, n_links, n_jna = [], [], 0, 0
    for nm, m in sorted((meas.get('links') or {}).items()):
        if 'error' in m:
            not_meas.append('%s: %s' % (nm, m['error']))
            continue
        n_links += 1
        for k in ('rotor_holes', 'counterbores', 'insert_holes'):
            h = m.get(k) or {}
            if h.get('max_pos_err_mm') is not None:
                holes.append(h['max_pos_err_mm'])
            missing += h.get('missing', 0)
        for k in ('journal', 'pad'):
            if m.get(k + '_r_mm') is None:
                not_meas.append('%s: %s radius not found where it should be' % (nm, k))
            else:
                radii.append(abs(m[k + '_r_mm'] - m[k + '_r_plan_mm']))
        s = m.get('section') or {}
        n_st += s.get('n_stations', 0)
        n_meas += s.get('n_measured', 0)
        n_seg += s.get('segments', 0)
        n_segm += s.get('segments_measured', 0)
        n_j += len(s.get('junctions') or [])
        n_jm += s.get('junctions_measured', 0)
        n_jna += len([j for j in s.get('junctions') or [] if 'not_applicable' in j])
        if not s.get('sized_stations'):
            pr = s.get('probes') or {}
            unsized.append('%s (line probes: W %s, T %s)' % (nm, pr.get('W'), pr.get('T')))
        if s.get('turn_from_carried_max_deg') is not None:
            turn.append(s['turn_from_carried_max_deg'])
        if s.get('width_err_max_mm') is not None:
            sec.append((s.get('width_err_max_mm'), s.get('thickness_err_max_mm')))
        if s.get('junction_step_max_deg') is not None:
            step.append(s['junction_step_max_deg'])
    if meas.get('links') is not None:
        out['link_holes_max_pos_err_mm'] = max(holes) if holes else 'NOT MEASURED'
        out['link_holes_missing'] = missing if holes or missing else 'NOT MEASURED'
        out['end_radii_vs_plan_max_mm'] = max(radii) if radii else 'NOT MEASURED'
        out['section_stations_measured'] = '%d of %d' % (n_meas, n_st)
        out['section_segments_measured'] = '%d of %d' % (n_segm, n_seg)
        out['section_turn_from_carried_max_deg'] = max(turn) if turn else 'NOT MEASURED'
        out['section_size_err_max_mm'] = (max(max(abs(a or 0), abs(b or 0)) for a, b in sec) if sec else 'NOT MEASURED')
        out['section_size_by_sections_on_links'] = '%d of %d' % (n_links - len(unsized), n_links)
        if unsized:
            out['section_size_by_line_probes_on'] = unsized
        out['junctions_measured'] = '%d of %d (%d not applicable: a side shows no free ribbon face)' % (n_jm, n_j, n_jna)
        out['junction_step_max_deg'] = max(step) if step else 'NOT MEASURED'
    else:
        out['links_measured'] = 'NOT MEASURED'
    if not_meas:
        out['link_measures_not_done'] = not_meas
    out['dump_normals_off_carried'] = rep.get('dump_normals_off_carried') or {}
    out['plan_findings_on_holes'] = rep.get('plan_findings_on_holes') or []
    ms = rep.get('meshes') or {}
    if ms:
        out['meshes'] = '%s of %s usable; worst |mesh - B-rep| / (area x chord) %s' % (
            ms.get('summary', {}).get('usable'), ms.get('summary', {}).get('parts'),
            '%.3g' % ms['summary']['worst_diff_over_bound'] if ms.get('summary', {}).get('worst_diff_over_bound') is not None else '?')
    poses = {}
    for k, v in (rep.get('interference') or {}).items():
        if 'not_performed' in v:
            poses[k] = 'NOT PERFORMED: %s' % v['not_performed']
            continue
        rows = v['rows']
        poses[k] = {'pose_deg': v.get('pose_deg'), 'source': v.get('source'),
                    'pairs_checked': v.get('pairs_checked'),
                    'not_checked': len(v.get('not_checked') or []),
                    'clashes': ['%s x %s %.1f mm3' % (r['a'], r['b'], r['outside_zone_mm3'])
                                for r in rows if r['class'].startswith('CLASH')],
                    'unresolved_near_the_line': ['%s x %s reads %.3g mm3' % (r['a'], r['b'], r['outside_zone_mm3'])
                                                 for r in rows if r['class'].startswith(CL.UNRESOLVED)],
                    'within_chord_reading_under_the_line': len(v.get('near_line') or []),
                    'slivers': len([r for r in rows if r['class'].startswith('sliver')]),
                    'stop_contacts': ['%s x %s %.2f mm3' % (r['a'], r['b'], r['volume_mm3'])
                                      for r in rows if r['class'].startswith('stop contact')]}
    out['interference'] = poses if poses else 'NOT PERFORMED'
    cov = rep.get('interference_coverage')
    if cov:
        out['interference_coverage'] = ('%d poses (drawn 1, --check-pose %d, sampled %d, witnesses %d), %d pairs each, '
                                        '%d pose-pairs checked, %d not checked; chord %g mm; %s' % (
                                            cov['poses'], cov['check_poses'], cov['sampled'], cov['witnesses'],
                                            cov['pairs_per_pose'], cov['pose_pairs_checked'],
                                            cov['pose_pairs_not_checked'], cov['chord_mm'], cov['words']))
    st = rep.get('stops')
    if st is None:
        out['stops_pass'] = 'NOT MEASURED'
    else:
        out['stops_pass'] = '%d of %d joints with a stop pass; %d joints have no stop on the device (not applicable)%s' % (
            sum(1 for x in st if x.get('pass')), sum(1 for x in st if 'pass' in x or 'not_performed' in x),
            sum(1 for x in st if 'not_applicable' in x),
            '; NOT PERFORMED at %s' % [x['joint'] for x in st if 'not_performed' in x]
            if any('not_performed' in x for x in st) else '')
    return out


def summary_lines(rep):
    """The printed summary: one line per state and check, then RESULT."""
    s = rep.get('summary') or summarize(rep)
    lines = ['%s %s (dump status %r): %s' % (rep.get('planner_tag'), rep.get('arm'), rep.get('dump_status'),
                                            rep.get('result'))]
    st = s.get('states') or {}
    lines.append('  parts: %d built (%d planned links and end link: %d built)' % (
        sum(1 for r in rep.get('inventory') or [] if r['state'] == 'BUILT'),
        sum(1 for r in rep.get('inventory') or [] if r['kind'] in ('link', 'end_link') and r['state'] != 'NOT_IN_PLAN'),
        sum(1 for r in rep.get('inventory') or [] if r['kind'] in ('link', 'end_link') and r['state'] == 'BUILT')))
    pose = rep.get('pose') or {}
    if pose:
        oor = pose.get('outside_urdf_limits') or []
        lines.append('  pose drawn: %s; %s' % (pose.get('drawn_is'), 'outside the URDF range: %s' % ', '.join(
            '%s %.4g (%.4g .. %.4g)' % (r['joint'], r['deg'], r['lower'], r['upper']) for r in oor)
            if oor else 'every joint inside its URDF range'))
    for k in ('REFUSED_BY_PLANNER', 'BUILDER_FAILURE', 'INVALID_SOLID', 'NOT_DRAWN', 'NOT_IN_PLAN'):
        if st.get(k):
            why = dict((r['part'], r.get('why')) for r in rep.get('inventory') or [])
            lines.append('  %s: %s' % (k.lower().replace('_', ' '), '; '.join('%s (%s)' % (n, (why.get(n) or '')[:160])
                                                                             for n in st[k])))
    pk = rep.get('urdf_package') or {}
    if pk.get('dir'):
        lines.append('  device URDF: %s/%s (%d meshes)%s' % (pk['dir'], pk['urdf'], pk.get('meshes', 0),
                                                            '; DISCONNECTED after %s' % ', '.join(
                                                                g['missing'] for g in pk['disconnected'])
                                                            if pk.get('disconnected') else ''))
    for k, v in (s.get('checks') or {}).items():
        lines.append('  check %s: %s' % (k, v))
    for k in ('device_fk_vs_robot_max', 'axis_vs_urdf_max_deg', 'link_holes_missing', 'section_segments_measured',
              'section_stations_measured', 'section_size_by_sections_on_links', 'section_size_by_line_probes_on',
              'section_turn_from_carried_max_deg', 'junctions_measured', 'junction_step_max_deg', 'meshes',
              'stops_pass', 'interference_coverage'):
        if k in s:
            lines.append('  %s: %s' % (k, s[k]))
    off = s.get('dump_normals_off_carried') or {}
    if off:
        lines.append('  the dump\'s stored section normals differ from the carried frame (drawn carried): %s'
                     % ', '.join('%s %.2f deg' % (k, v) for k, v in sorted(off.items())))
    for f in s.get('plan_findings_on_holes') or []:
        lines.append('  plan finding: %s' % f)
    inter = s.get('interference')
    if isinstance(inter, dict):
        for k, v in inter.items():
            if isinstance(v, str):
                lines.append('  interference %s: %s' % (k, v))
            else:
                lines.append('  interference %s: %d pairs checked, %d not checked, clashes %s%s'
                             % (k, v['pairs_checked'] or 0, v['not_checked'], v['clashes'] or 'none',
                                '; %s: %s' % (CL.UNRESOLVED, v['unresolved_near_the_line'])
                                if v.get('unresolved_near_the_line') else ''))
    else:
        lines.append('  interference: %s' % inter)
    if rep.get('failures'):
        lines.append('FAIL: %s' % '; '.join(rep['failures']))
    else:
        lines.append(rep.get('result') if not rep.get('result', '').startswith('COMPLETE') else 'OK: %s' % rep.get('result'))
    return lines


# ---------------- windows and poses ----------------

DEVICE_STOP, ROBOT_LIMIT, UNBOUNDED = 'device stop', 'robot limit', 'none'


def windows_deg(d, robot, built=None):
    """What bounds each joint, and its window in deg: {label: (lo, hi, bound, from)} (EXO-876).
    `device stop` where the link or end link the joint's rotor carries has a stop block (and is
    built, `built` the names built; None: as planned): the planner's stop window, else the capped
    URDF range it sized the stop for; `robot limit` where the device has no stop there but the
    robot's URDF has limits; `none` (lo, hi None: a continuous joint) where nothing bounds it."""
    w = d.get('planner_stop_windows_deg') or {}
    carriers = dict((L['a'], L) for L in (d.get('links') or []) + ([d['end_link']] if d.get('end_link') else []))
    out = {}
    for m in d['modules']:
        lab = m['label']
        L = carriers.get(lab)
        stop = bool(L and L.get('status') == 'planned' and L.get('stop_block') and (built is None or L['name'] in built))
        lim = robot.limits_deg(m['joint'])
        if stop and lab in w:
            out[lab] = (float(w[lab][0]), float(w[lab][1]), DEVICE_STOP, 'planner_stop_windows_deg')
        elif stop and m.get('planner_limits_rad'):
            lo, hi = (math.degrees(v) for v in m['planner_limits_rad'])
            out[lab] = (lo, hi, DEVICE_STOP, 'planner_limits_rad')
        elif lim:
            out[lab] = (lim[0], lim[1], ROBOT_LIMIT, 'the robot URDF (%s)' % (
                'the dump states no window for its stop' if stop else 'no stop on the device: %s' % CK.bound_why(d, lab)))
        else:
            out[lab] = (None, None, UNBOUNDED, 'nothing bounds it: no stop on the device (%s), the robot\'s joint is '
                                               'continuous' % CK.bound_why(d, lab) if not stop else
                        'the dump states no window for its stop and the robot\'s joint is continuous')
    return out


def sample_range(win):
    """(lo, hi) deg a joint is sampled and shown in: its window, a turn where nothing bounds it."""
    return (win[0], win[1]) if win[0] is not None else (-180.0, 180.0)


SAMPLE_SEED = 876
SAMPLE_RANDOM = 9
SAMPLE_FRACTIONS = (0.25, 0.5, 0.75)


def sampled_poses(labels, wins, seed=SAMPLE_SEED, n=SAMPLE_RANDOM):
    """The default clash sample inside each joint's window (EXO-876; the retired 25, 50, 75 percent
    poses found 7 clash pairs on gen-v0 UR5e): every joint at 25, 50, 75 percent of its window,
    then n poses drawn uniformly inside the windows by numpy's generator with this seed.
    [(key, {label: deg})]. Sampled, not a proof of clearance."""
    rng = np.random.default_rng(seed)
    rg = [sample_range(wins[lab]) for lab in labels]
    out = [('sample: every joint at %d%% of its window' % round(100 * f),
            dict((lab, lo + f * (hi - lo)) for lab, (lo, hi) in zip(labels, rg))) for f in SAMPLE_FRACTIONS]
    for k in range(n):
        u = rng.uniform(0.0, 1.0, len(labels))
        out.append(('sample: random %d (seed %d)' % (k + 1, seed),
                    dict((lab, lo + x * (hi - lo)) for lab, (lo, hi), x in zip(labels, rg, u))))
    return out


def witness_poses(d, ref):
    """The collision witnesses the dump itself records (EXO-713), as full poses: the planner's
    range gate (single joints lost, with their first touching pose; neighbour pairs and triples
    with a contact pose; the reference pose when something touches there) and the planner's
    interference list at its reference; plus the poses of solids/witness_poses.json for this
    arm. [{'key', 'pose_deg', 'source', 'planner_touching'}]."""
    out = []
    labels = [m['label'] for m in d['modules']]
    gate = d.get('planner_range_gate') if isinstance(d.get('planner_range_gate'), dict) else {}
    base = dict(ref)
    for lab, v in (gate.get('reference_deg') or {}).items():
        if lab in base and isinstance(v, (int, float)) and math.isfinite(v):
            base[lab] = float(v)

    def add(key, pose, source, touching):
        q = dict(base)
        for lab, v in pose.items():
            if lab in q and isinstance(v, (int, float)) and math.isfinite(v):
                q[lab] = float(v)
        for w in out:
            if all(abs(w['pose_deg'][k] - q[k]) < 1e-9 for k in labels):
                w['source'] += '; ' + source
                w['planner_touching'] += [t for t in touching if t not in w['planner_touching']]
                return
        out.append({'key': key, 'pose_deg': q, 'source': source, 'planner_touching': list(touching)})
    home = list(gate.get('home') or []) + [t for t in (d.get('planner_interference') or []) if isinstance(t, list)]
    if home:
        add('witness: planner reference pose', {}, 'planner_range_gate.home / planner_interference', home)
    for lab, j in sorted((gate.get('joints') or {}).items()):
        for k, lost in enumerate(j.get('lost') or []):
            if isinstance(lost, dict) and lost.get('witness_deg') is not None:
                add('witness: %s %.4g' % (lab, lost['witness_deg']), {lab: lost['witness_deg']},
                    'planner_range_gate.joints.%s.lost[%d].witness_deg' % (lab, k), lost.get('touching') or [])
    for grp in ('pairs', 'triples'):
        for k, row in enumerate(gate.get(grp) or []):
            w = (row or {}).get('witness') if isinstance(row, dict) else None
            if w and isinstance(w.get('pose_deg'), dict):
                add('witness: %s' % ', '.join('%s %.4g' % kv for kv in sorted(w['pose_deg'].items())),
                    w['pose_deg'], 'planner_range_gate.%s[%d].witness' % (grp, k), w.get('touching') or [])
    for k, row in enumerate(gate.get('poses') or []):
        if isinstance(row, dict) and isinstance(row.get('pose_deg'), dict):
            add('witness: gate pose %d' % k, row['pose_deg'], 'planner_range_gate.poses[%d]' % k, row.get('touching') or [])
    try:
        with open(WITNESS_FILE) as fh:
            extra = json.load(fh).get('poses') or []
    except (OSError, ValueError):
        extra = []
    for e in extra:
        if e.get('tag') == D.tag(d) and e.get('arm') == d.get('arm'):
            v = e['pose_deg']
            pose = dict(zip(labels, v)) if isinstance(v, list) else v
            q = dict((lab, float(pose.get(lab, 0.0))) for lab in labels)
            out.append({'key': 'witness: %s' % ', '.join('%g' % q[lab] for lab in labels), 'pose_deg': q,
                        'source': 'solids/witness_poses.json: %s' % e.get('source'), 'planner_touching': []})
    return out


# the planner's proxy pieces of a module and the side of the module they sit on
PIECE_SIDE = {'stator': 'stator', 'jointstop': 'stator', 'xl330': 'stator', 'rotorface': 'rotor'}


def proxy_parts(name, parts):
    """Our part names for one of the planner's proxy names ('link_A12.plate', 'A6.stator',
    'A1.pad', 'end_A6.tool', 'A1.rotorheads', 'link_A56.insertheads', 'A2.xl330'). A module
    STEP's bodies answer by the side the module map gives them (EXO-816: replay credited a
    rotor body's clash to 'A1.stator')."""
    obj, _dot, piece = name.partition('.')
    if obj.startswith('link_') or obj.startswith('end_'):
        if piece == 'tool':
            return [p.name for p in parts if p.kind == 'tool_box' and p.meta.get('a') and p.name.startswith(obj)]
        if piece == 'insertheads':
            return [p.name for p in parts if p.kind == 'insert_head' and p.meta.get('carrier') == obj]
        return [p.name for p in parts if p.name == obj]
    if piece in ('pad', 'fusedtop', 'stop', 'top'):
        return [p.name for p in parts if p.kind in ('link', 'end_link') and p.meta.get('a') == obj]
    if piece == 'rotorheads':
        return [p.name for p in parts if p.kind == 'rotor_head' and p.meta.get('joint') == obj]
    kind = {'stator': 'stator', 'jointstop': 'joint_stop', 'rotorface': 'rotor', 'xl330': 'actuator'}.get(piece)
    side = PIECE_SIDE.get(piece)
    return [p.name for p in parts if p.meta.get('joint') == obj and
            (p.kind == kind or (kind and p.kind == 'module_step' and p.meta.get('side') == side))]


def replay(res, touching, parts):
    """The planner's touching pairs at a witness pose against the solids' rows there."""
    out = []
    for pair in touching:
        if not (isinstance(pair, (list, tuple)) and len(pair) == 2):
            continue
        A, B = proxy_parts(pair[0], parts), proxy_parts(pair[1], parts)
        hits = [r for r in res['rows'] if (r['a'] in A and r['b'] in B) or (r['a'] in B and r['b'] in A)]
        best = max(hits, key=lambda r: r.get('outside_zone_mm3') or r.get('volume_mm3') or 0.0) if hits else None
        out.append({'planner_pair': list(pair), 'solid_parts': [A, B],
                    'solids': ('%s x %s: %s, %.4g mm3 (%.4g outside any intended zone)'
                               % (best['a'], best['b'], best['class'], best['volume_mm3'] or 0.0,
                                  best.get('outside_zone_mm3') or 0.0) if best and best.get('volume_mm3') is not None
                               else (best['class'] if best else
                                     'no overlap on the solids' if A and B else 'no such part drawn'))})
    return out


# ---------------- parts ----------------

def build_parts(d, module_step=None, module_map=None, source=None):
    """All parts of the arm at q = 0, and the inventory of what the plan names.
    Returns (parts, missing, source, inventory); `missing` (the first version's list) holds the
    inventory rows that are not BUILT."""
    mods = D.module_by_label(d)
    parts, inv = [], []
    links = d.get('links') or []
    built = set()
    for L in links:
        if L.get('status') != 'planned':
            inv.append({'part': L['name'], 'kind': 'link', 'state': 'REFUSED_BY_PLANNER',
                        'why': 'refused by the planner: %s' % L.get('reason')})
            continue
        why = D.link_problems(d, L)
        if why:
            inv.append({'part': L['name'], 'kind': 'link', 'state': 'BUILDER_FAILURE',
                        'why': 'the dump\'s link cannot be built: %s' % why})
            continue
        try:
            parts.append(P.build_link(d, L, mods))
            built.add(L['name'])
            inv.append({'part': L['name'], 'kind': 'link', 'state': 'BUILT'})
        except Exception as e:
            inv.append({'part': L['name'], 'kind': 'link', 'state': 'BUILDER_FAILURE',
                        'why': 'the builder failed: %s: %s' % (type(e).__name__, e),
                        'trace': traceback.format_exc()[-1500:]})
    E = D.end_link(d)
    if E is None:
        inv.append({'part': 'end link', 'kind': 'end_link', 'state': 'NOT_IN_PLAN',
                    'why': d.get('end_mount_why') or 'the plan has no end link'})
    elif E.get('status') != 'planned':
        inv.append({'part': E['name'], 'kind': 'end_link', 'state': 'REFUSED_BY_PLANNER',
                    'why': 'refused by the planner: %s' % E.get('reason')})
        if D.tool_of(E):
            inv.append({'part': '%s tool box (reference)' % E['name'], 'kind': 'tool_box',
                        'state': 'REFUSED_BY_PLANNER', 'why': 'its end link was refused by the planner'})
    else:
        why = D.end_link_problems(d, E)
        try:
            if why:
                raise D.DumpError(why)
            parts.append(P.build_end_link(d, E))
            built.add(E['name'])
            inv.append({'part': E['name'], 'kind': 'end_link', 'state': 'BUILT'})
        except Exception as e:
            inv.append({'part': E['name'], 'kind': 'end_link', 'state': 'BUILDER_FAILURE',
                        'why': 'the builder failed: %s: %s' % (type(e).__name__, e),
                        'trace': traceback.format_exc()[-1500:]})
        t = None
        try:
            t = P.build_tool(d, E)
        except Exception as e:
            inv.append({'part': '%s tool box (reference)' % E['name'], 'kind': 'tool_box',
                        'state': 'BUILDER_FAILURE', 'why': 'the builder failed: %s: %s' % (type(e).__name__, e)})
        if t is not None:
            parts.append(t)
            inv.append({'part': t.name, 'kind': 'tool_box', 'state': 'BUILT'})
        elif not any(r['kind'] == 'tool_box' for r in inv):
            inv.append({'part': '%s tool box' % E['name'], 'kind': 'tool_box', 'state': 'NOT_IN_PLAN',
                        'why': 'no tool box in this dump (gen-v3 adds it)'})
    if source is None:
        source = (P.StepModule(module_step, P.load_module_map(module_map) if module_map else None)
                  if module_step else P.StandInModule(P.module_numbers(d)))
    mparts = P.build_modules(d, source)
    parts += mparts
    inv += [{'part': p.name, 'kind': p.kind, 'state': 'BUILT'} for p in mparts]
    rotor_heads = not (module_step and getattr(source, 'rotor_screws_in_step', False))
    heads, skipped = P.build_heads(d, links, E if E is not None and E.get('status') == 'planned' else None,
                                   rotor_heads=rotor_heads, built=built)
    parts += heads
    inv += [{'part': p.name, 'kind': p.kind, 'state': 'BUILT'} for p in heads]
    inv += [dict(s, kind='screw heads', state='NOT_DRAWN') for s in skipped]
    missing = [r for r in inv if r['state'] != 'BUILT']
    return parts, missing, source, inv


def export_step(parts, M, path, title, head_group):
    from build123d import Color, Compound, export_step as _export
    groups = {}
    order = []
    for p in parts:
        g = {'link': 'links', 'end_link': 'end link', 'tool_box': 'reference',
             'rotor_head': head_group, 'insert_head': head_group}.get(p.kind)
        if g is None:
            g = 'module %s' % p.meta.get('joint')
        if g not in groups:
            groups[g] = []
            order.append(g)
        s = G.motion(p.shape, M[p.body])
        s.label = p.name
        s.color = Color(*p.color, 0.35 if p.kind == 'tool_box' else 1.0)   # the reference box is see-through
        groups[g].append(s)
    asm = Compound(children=[Compound(children=groups[g], label=g) for g in order], label=title)
    _export(asm, path)
    return path


def output_names(prefix):
    """The files and folder a run of this prefix writes: STEP, report, error trace, URDF package
    and the views by their exact names (EXO-876: prefix `p` removed the views of `p_x`)."""
    from .render import VIEW_NAMES
    return (('%s.step' % prefix, '%s.report.json' % prefix, '%s.error.txt' % prefix, '%s_urdf' % prefix) +
            tuple('%s_%s.png' % (prefix, v) for v in VIEW_NAMES))


def clear_outputs(out_dir, prefix):
    """Remove a previous run's files of this prefix (STEP, report, views, URDF package, error
    trace), so a new run, failed or not, never leaves an older output selectable beside its own."""
    gone = []
    if not os.path.isdir(out_dir):
        return gone
    names = output_names(prefix)
    for f in sorted(os.listdir(out_dir)):
        p = os.path.join(out_dir, f)
        if f in names:
            if os.path.isdir(p):
                shutil.rmtree(p)
            else:
                os.remove(p)
            gone.append(f)
    return gone


def clear_for_input(out_dir, dump_path, prefix=None):
    """An input error: remove the outputs that could look like this input's (EXO-876), never
    another run's. With a prefix, that prefix's; else the prefix the file still names; else the
    outputs whose report names this same dump file (`D.dump_ref`), and the unprefixed error trace
    when it names it."""
    if prefix:
        return clear_outputs(out_dir, prefix)
    guess = D.prefix_guess(dump_path)
    if guess:
        return clear_outputs(out_dir, guess)
    gone = clear_error_file(out_dir, dump_path)
    ref = D.dump_ref(dump_path)
    for f in sorted(os.listdir(out_dir)) if os.path.isdir(out_dir) else []:
        if f.endswith('.report.json'):
            try:
                with open(os.path.join(out_dir, f)) as fh:
                    mine = json.load(fh).get('dump') == ref
            except (OSError, ValueError):
                continue
            if mine:
                gone += clear_outputs(out_dir, f[:-len('.report.json')])
    return gone


ERROR_FILE = 'exosolid.error.txt'


def clear_error_file(out_dir, dump_path):
    """The unprefixed error trace, when its first line names this dump."""
    p = os.path.join(out_dir, ERROR_FILE)
    try:
        with open(p) as fh:
            if fh.readline().strip() != 'dump: %s' % D.dump_ref(dump_path):
                return []
        os.remove(p)
        return [ERROR_FILE]
    except OSError:
        return []


def write_error(out_dir, dump_path, prefix, trace):
    """The trace of a builder that stopped, named by the prefix (or the unprefixed file when the
    dump names none), its first line naming the dump; returns the path."""
    os.makedirs(out_dir, exist_ok=True)
    pre = prefix or D.prefix_guess(dump_path)
    path = os.path.join(out_dir, '%s.error.txt' % pre if pre else ERROR_FILE)
    with open(path, 'w') as fh:
        fh.write('dump: %s\n%s' % (D.dump_ref(dump_path), trace))
    return path


def _items(measured, failed, na, np_, what):
    """A check over items (EXO-876): `measured` the items measured, `failed` [why], `na`
    [(item, why)] NOT APPLICABLE (the thing does not exist there), `np_` [(item, why)] NOT
    PERFORMED (it exists and was not measured). FAIL on any failure; PARTLY_PERFORMED or
    NOT_PERFORMED when an item that exists was not measured (the build is then not COMPLETE);
    PASS when every item that exists was measured; NOT_APPLICABLE when nothing exists to measure."""
    n = len(measured) + len(np_)
    if failed:
        state, why = 'FAIL', '; '.join(failed)
    elif np_:
        state = 'PARTLY_PERFORMED' if measured else 'NOT_PERFORMED'
        why = '%s measured on %d of %d %s; NOT PERFORMED: %s' % (
            'partly performed:' if measured else 'not performed:', len(measured), n, what,
            '; '.join('%s (%s)' % x for x in np_))
    elif measured:
        state, why = 'PASS', None
    else:
        state, why = 'NOT_APPLICABLE', 'nothing of this kind on this build: %s' % '; '.join('%s (%s)' % x for x in na)
    return _check(state, why, items='%d of %d %s measured, %d not applicable' % (len(measured), n, what, len(na)),
        not_applicable=['%s: %s' % x for x in na], not_performed=['%s: %s' % x for x in np_])


def _check(state, why=None, **kw):
    out = {'state': state}
    if why:
        out['why'] = why
    out.update(kw)
    return out


def _error(e):
    """A check that raised: NOT_PERFORMED with error=True (the run fails on it)."""
    return _check('NOT_PERFORMED', 'error: %s: %s' % (type(e).__name__, e), error=True)


def _write(rep, out_dir, prefix):
    with open(os.path.join(out_dir, '%s.report.json' % prefix), 'w') as fh:
        json.dump(_round(rep), fh, indent=1)


def section_items(name, L, m, sec, d, part):
    """The ribbon items of one measured link into `sec` (EXO-876): W and T (sized sections, else
    the line probes), the turn, each junction: measured, NOT APPLICABLE (no free ribbon face) or
    failed."""
    s = m['section']
    if s.get('sized_stations'):
        sec['measured'] += ['%s W' % name, '%s T' % name]
        if s['width_err_max_mm'] > CK.SECTION_TOL_MM or s['thickness_err_max_mm'] > CK.SECTION_TOL_MM:
            sec['failed'].append('%s: section off W x T by %.3g x %.3g mm' % (name, s['width_err_max_mm'],
                                                                                s['thickness_err_max_mm']))
    else:
        pr = s['probes']
        for k in ('W', 'T'):
            if pr[k] == 'FAIL':
                sec['measured'].append('%s %s' % (name, k))
                worst = max(pr['sides'][k + x]['worst_mm'] for x in '+-')
                sec['failed'].append('%s: %s off the plan by up to %.3g mm on a free ribbon face (line probes)'
                                     % (name, k, worst))
            elif pr[k].startswith('MEASURED'):
                sec['measured'].append('%s %s' % (name, k))
            else:
                sec['na'].append(('%s %s' % (name, k), 'no free ribbon face on either side at any probe: it lies '
                                                       'inside the pad or the plate'))
    if s.get('n_measured'):
        sec['measured'].append('%s turn' % name)
        if s['turn_from_carried_max_deg'] > CK.SECTION_TOL_DEG:
            sec['failed'].append('%s: section turned %.4g deg from the transported frame' % (name, s['turn_from_carried_max_deg']))
    else:
        sec['na'].append(('%s turn' % name, 'no section shows a ribbon face edge'))
    if s.get('errors'):
        sec['failed'].append('%s: %d section stations with no ribbon where it should be' % (name, len(s['errors'])))
    for j in s.get('junctions') or []:
        item = '%s junction after segment %d' % (name, j['after_segment'])
        if 'step_deg' in j:
            sec['measured'].append(item)
            if j['step_deg'] > CK.SECTION_TOL_DEG:
                sec['failed'].append('%s: section steps %.4g deg at a junction' % (name, j['step_deg']))
        elif 'not_performed' in j:
            sec['np'].append((item, j['not_performed']))
        else:
            sec['na'].append((item, j['not_applicable']))


def stop_why(r):
    """Why a measured stop fails."""
    out = []
    js = r.get('joint_stop') or {}
    if not js.get('ok'):
        out.append('the built joint stop (r %s, arc %s deg from %s, z %s) is not its record (r %s, arc %.6g deg from '
                   '%.6g, z %s)' % (js.get('r_mm'), ['%.6g' % a for a in js.get('arc_deg') or []],
                                    ['%.6g' % a for a in js.get('start_deg') or []], js.get('z_mm'), js.get('r_plan_mm'),
                                    js.get('arc_plan_deg', 0), js.get('start_plan_deg', 0), js.get('z_plan_mm')))
    for k in ('lower', 'upper'):
        if not (r.get(k + '_inside_mm3', 1.0) < 1e-3 and r.get(k + '_outside_mm3', 0.0) > 1e-3):
            out.append('first contact not at the %s window end %.6g deg (0.25 deg inside %.4g mm3, outside %.4g mm3)'
                       % (k, r['window_deg'][0 if k == 'lower' else 1], r.get(k + '_inside_mm3', -1),
                          r.get(k + '_outside_mm3', -1)))
    return '; '.join(out)


def fk_vs_robot(device, robot, parts, poses):
    """The device URDF's body motions (pinocchio on the export, joints from the dump's module
    frames) against the robot URDF's (pinocchio on the robot's own file): for each body, the
    largest distance between where the two move the corners of the body's parts' box, and the
    angle between the two rotations."""
    labels, names = device.labels, device.names
    jn = [names[lab] for lab in labels]
    R0 = robot.placements({}, jn)
    corners = {}
    for p in parts:
        bb = p.shape.bounding_box()
        corners.setdefault(p.body, []).extend([[x, y, z] for x in (bb.min.X, bb.max.X)
                                               for y in (bb.min.Y, bb.max.Y) for z in (bb.min.Z, bb.max.Z)])
    rows, wmm, wdeg = [], 0.0, 0.0
    for key, q in poses:
        Md = device.motions(q)
        Pr = robot.placements(device.by_name(q), jn)
        emm, edeg = 0.0, 0.0
        for k, n in enumerate(jn, start=1):
            Sd, Sr = K.se3(Md[k]), K.se3(Pr[n]) * K.se3(R0[n]).inverse()
            for c in corners.get(k, []):
                emm = max(emm, float(np.linalg.norm(Sd.act(np.array(c)) - Sr.act(np.array(c)))))
            edeg = max(edeg, math.degrees(float(np.linalg.norm(K.pin.log3(Sd.rotation.T @ Sr.rotation)))))
        rows.append({'pose': key, 'pose_deg': q, 'max_mm': emm, 'max_deg': edeg})
        wmm, wdeg = max(wmm, emm), max(wdeg, edeg)
    return {'rows': rows, 'poses': [r['pose'] for r in rows], 'max_mm': wmm, 'max_deg': wdeg,
            'rule': 'per body: the corners of its parts\' boxes moved by the device URDF and by the robot URDF '
                    '(pinocchio, the same joint angles by name); largest distance and rotation angle'}


def device_of(d, parts, inv, out_dir, prefix='device'):
    """Write the URDF package of these parts into out_dir and pose it: (device, meshes,
    package, robot). For tools and tests that need the device without a whole build."""
    robot = K.Chain(D.urdf_path(d)[0])
    ms = MS.MeshSet(parts, X.body_frames(d))
    ref, ref_src = D.reference_pose_deg(d)
    pkg = X.write_package(d, parts, ms, inv, out_dir, prefix, robot, windows_deg(d, robot),
                          {'reference_deg': ref, 'reference_from': ref_src, 'witnesses': []})
    labels = [m['label'] for m in d['modules']]
    names = dict((m['label'], m['joint']) for m in d['modules'])
    return K.Device(os.path.join(pkg['path'], pkg['urdf']), labels, names), ms, pkg, robot


# ---------------- the build ----------------

def build(dump_path, out_dir, pose_text=None, check_poses=(), module_step=None, render=True,
          interference=True, prefix=None, log=print, module_map=None, witnesses=True):
    """Build one arm. Returns the report dict (rep['exit_code'], rep['result']). Raises
    D.DumpError (or P.ModuleMapError) for input the builder cannot read: one line. The
    outputs of this prefix are removed BEFORE the input is read, so an input error never
    leaves an older STEP and report in place (EXO-816)."""
    t0 = time.time()
    os.makedirs(out_dir, exist_ok=True)
    try:
        d = D.load(dump_path)
    except D.DumpError:
        clear_for_input(out_dir, dump_path, prefix)
        raise
    tag = D.tag(d)
    prefix = prefix or '%s__%s' % (tag, d.get('arm'))
    cleared = clear_outputs(out_dir, prefix) + clear_error_file(out_dir, dump_path)
    rep = {'format': 'exo-solids-report/4', 'dump': D.dump_ref(d['_path']),
           'arm': d.get('arm'), 'planner_tag': tag, 'dump_status': d.get('status'),
           'planner_plan_status': d.get('planner_plan_status'),
           'dump_failures': d.get('failures'), 'builder': 'solids/exosolid (EXO-633, EXO-713, EXO-816)',
           'builder_commit': X.builder_commit()[0], 'kernel': None, 'constants_from_modules': C.PROVENANCE,
           'previous_outputs_removed': cleared}
    try:
        import build123d
        import OCP
        import pinocchio
        import manifold3d
        rep['kernel'] = 'build123d %s on OCP %s (OpenCascade); pinocchio %s; manifold3d; Python %s' % (
            build123d.__version__, getattr(OCP, '__version__', '?'), pinocchio.__version__, platform.python_version())
    except Exception:
        pass
    D.preflight(d)                     # status and units first: a running dump stops here cleanly
    if d.get('status') in D.NOTHING_TO_BUILD:
        rep['result'] = 'NOT BUILT: the dump\'s status is %r (the planner had not finished a plan)' % d.get('status')
        rep['exit_code'] = EXIT_NOT_BUILT
        _write(rep, out_dir, prefix)
        log(rep['result'])
        return rep
    urdf_path, sha_ok = D.urdf_path(d)
    if urdf_path is None or not os.path.isfile(urdf_path):
        raise D.DumpError('the URDF %r named by the dump is not in this checkout' % d.get('urdf'))
    try:
        robot = K.Chain(urdf_path)
    except Exception as e:
        raise D.DumpError('the URDF %s cannot be read by pinocchio: %s' % (d.get('urdf'), str(e).split('\n')[0]))
    D.preflight(d, robot)
    rep['urdf'] = {'path': os.path.relpath(urdf_path, D.REPO) if urdf_path.startswith(D.REPO) else urdf_path,
                   'sha256_matches_dump': sha_ok}
    labels = [m['label'] for m in d['modules']]
    names = dict((m['label'], m['joint']) for m in d['modules'])
    ref, ref_src = D.reference_pose_deg(d)
    q = dict(ref)
    try:
        q.update(K.parse_pose(pose_text, labels, names))
        extra = []
        for txt in check_poses:
            qq = dict(ref)
            qq.update(K.parse_pose(txt, labels, names))
            extra.append((txt, qq))
    except ValueError as e:
        raise D.DumpError(str(e))
    source = None
    if module_step:
        source = P.StepModule(module_step, P.load_module_map(module_map) if module_map else None)
        source.bodies()                 # the map validated against the STEP before anything is built
    log('%s %s: building parts' % (tag, d.get('arm')))
    parts, missing, source, inv = build_parts(d, module_step, module_map, source=source)
    rep['module_model'] = source.name
    rep['module_is_stand_in'] = isinstance(source, P.StandInModule)
    rep['screw_heads'] = P.head_provenance(d)
    if module_step:
        rep['rotor_screws'] = ('from the module STEP (the map says it carries them)' if source.rotor_screws_in_step
                               else 'synthesized (the map says the module STEP does not carry them)')
    rep['inventory'] = inv
    rep['missing'] = missing
    drawn_from = ('the dump\'s reference pose (planner_reference_pose_deg)' if ref_src == 'planner_reference_pose_deg'
                  else 'q = 0: the dump records no reference pose')
    rep['pose'] = {'reference_deg': ref, 'reference_from': ref_src, 'drawn_deg': q,
                   'drawn_is': drawn_from if not pose_text else 'the --pose given, other joints at %s' % drawn_from,
                   'outside_urdf_limits': [{'joint': a, 'deg': b, 'lower': c, 'upper': e}
                                           for a, b, c, e in K.out_of_range(robot, labels, names, q)],
                   'rule': 'pinocchio forward kinematics on the exported device URDF (joint lines from the dump\'s '
                           'module frames); body k turns with joints 1..k'}
    checks = {}
    built = set(r['part'] for r in inv if r['state'] == 'BUILT')
    wins = windows_deg(d, robot, built)
    rep['windows_deg'] = dict((k, list(v)) for k, v in wins.items())
    wit = witness_poses(d, ref) if witnesses else []
    # ---- meshes in the body frames, the URDF package, the device posed by pinocchio ----
    ms = None
    try:
        ms = MS.MeshSet(parts, X.body_frames(d))
        rep['meshes'] = {'chord_mm': MS.TOL, 'angle_rad': MS.ANG, 'weld_mm': MS.MERGE,
                         'summary': ms.summary(), 'parts': ms.report()}
        nu = rep['meshes']['summary']['not_usable']
        checks['meshes'] = _check('FAIL' if nu else 'PASS',
                                  ('%d part meshes not usable: %s' % (len(nu), ', '.join('%s (%s)' % x for x in nu[:6])))
                                  if nu else None, items_measured=len(parts))
    except Exception as e:
        ms = None
        checks['meshes'] = _error(e)
    device, pkg = None, None
    if ms is not None:
        try:
            pkg = X.write_package(d, parts, ms, inv, out_dir, prefix, robot, wins,
                                  {'reference_deg': ref, 'reference_from': ref_src, 'witnesses': wit}, source)
            val = X.validate(pkg['path'], pkg['urdf'], [names[lab] for lab in labels], pkg['meshes'])
            rep['urdf_package'] = dict((k, v) for k, v in pkg.items() if k not in ('path', 'contacts', 'joints'))
            rep['urdf_package']['validation'] = val
            rep['urdf_package']['joints'] = pkg['joints']
            ic = pkg['contacts']
            rep['intended_contacts'] = {'file': '%s/contacts.json' % pkg['dir'], 'pairs': len(ic), 'rules': CT.describe(ic)}
            if len(ic) <= 400:              # the list itself where it is short (a module STEP gives thousands)
                rep['intended_contacts']['list'] = ['%s x %s: %s' % (e['a'], e['b'], ', '.join(
                    ['%s (%s)' % (z['name'], z['class']) for z in e['zones']] +
                    (['own overlap %.4g mm3' % e['allowance_mm3']] if not e['zones'] else []))) for e in ic]
            device = K.Device(os.path.join(pkg['path'], pkg['urdf']), labels, names)
            checks['urdf_package'] = _check('PASS' if val['ok'] else 'FAIL', val['why'],
                                            readers='yourdfpy %s, pinocchio %s' % (
                                                val['yourdfpy'].get('loaded'), val['pinocchio'].get('loaded')))
        except Exception as e:
            checks['urdf_package'] = _error(e)
            rep['urdf_package_error'] = traceback.format_exc()[-1500:]
    else:
        checks['urdf_package'] = _check('NOT_PERFORMED', 'no meshes to write', error=True)
    if device is not None:
        M = device.motions(q)
    else:
        M = [K.IDENT] * (len(labels) + 1)
        rep['pose']['drawn_is'] += ' (NOT POSED: the device URDF did not load; drawn at q = 0)'
        rep['pose']['drawn_deg'] = dict((lab, 0.0) for lab in labels)
    rows = []
    for p in parts:
        v = CK.validity(p.shape)
        posed_bb = G.motion(p.shape, M[p.body]).bounding_box()
        rows.append({'name': p.name, 'kind': p.kind, 'body': p.body,
                     'joint': p.meta.get('joint') or p.meta.get('a'), **v,
                     'bbox_posed_mm': [[posed_bb.min.X, posed_bb.min.Y, posed_bb.min.Z],
                                       [posed_bb.max.X, posed_bb.max.Y, posed_bb.max.Z]],
                     'one_closed_solid': v['valid'] and v['solids'] == 1 and v['closed'] and v['volume_mm3'] > 0,
                     'skipped': p.skipped, 'build_checks': p.checks or None,
                     'note': p.meta.get('reference') or p.meta.get('provenance')})
    rep['parts'] = rows
    bad = [r['name'] for r in rows if not r['one_closed_solid']]
    for r in inv:
        if r['part'] in bad:
            r['state'] = 'INVALID_SOLID'
            r['why'] = 'not one valid closed solid (BRepCheck valid, one solid, closed shells, volume > 0)'
    rep['all_parts_one_valid_closed_solid'] = not bad
    rep['parts_not_one_valid_closed_solid'] = bad
    off = dict((p.name, p.checks['dump_normals_off_carried_max_deg']) for p in parts
               if p.kind == 'link' and p.checks.get('dump_normals_off_carried_max_deg', 0.0) > 1e-6)
    rep['dump_normals_off_carried'] = off
    rep['dump_normals_rule'] = ('drawn: the first n0 carried along the path (the scorer\'s and the Fusion sweep\'s '
                                'section); listed: links whose stored n0 / n1 differ from it by more than 1e-6 deg '
                                '(read from the dump\'s vectors, as lines; per segment and junction in parts[].build_checks)')
    log('  %d parts, %d not one valid closed solid %s; not built: %s'
        % (len(parts), len(bad), bad, [(m['part'], m['state']) for m in missing if m['state'] != 'NOT_IN_PLAN']))
    # ---- the device URDF against the robot URDF; axes measured on the solids ----
    zero = dict((lab, 0.0) for lab in labels)
    probe = dict((lab, 20.0 + 7.0 * i) for i, lab in enumerate(labels))
    mixed = dict((lab, (-1) ** i * (35.0 + 11.0 * i)) for i, lab in enumerate(labels))
    if device is not None:
        try:
            fk = fk_vs_robot(device, robot, parts, [('q = 0', zero), ('drawn pose', q), ('probe pose', probe),
                                                    ('mixed pose', mixed)])
            rep['device_fk_vs_robot'] = fk
            fail = fk['max_mm'] > FK_TOL_MM or fk['max_deg'] > FK_TOL_DEG
            checks['device_fk_vs_robot'] = _check('FAIL' if fail else 'PASS',
                                                  ('the device URDF moves its bodies %.3g mm, %.3g deg off the robot '
                                                   'URDF (tolerance %g mm, %g deg)' % (fk['max_mm'], fk['max_deg'],
                                                                                       FK_TOL_MM, FK_TOL_DEG))
                                                  if fail else None, max_mm=fk['max_mm'], max_deg=fk['max_deg'])
        except Exception as e:
            checks['device_fk_vs_robot'] = _error(e)
    else:
        checks['device_fk_vs_robot'] = _check('NOT_PERFORMED', 'the device URDF did not load', error=True)
    meas = {}
    if device is not None:
        try:
            meas['module_axes_at_drawn_pose'] = CK.module_axes(d, parts, robot, q, M)
            meas['module_axes_at_q0'] = CK.module_axes(d, parts, robot, zero, device.motions(zero))
            meas['module_axes_at_probe_pose'] = {'pose_deg': probe,
                                                 'rows': CK.module_axes(d, parts, robot, probe, device.motions(probe))}
            ax = (meas['module_axes_at_drawn_pose'] + meas['module_axes_at_q0'] + meas['module_axes_at_probe_pose']['rows'])
            ok = [a for a in ax if 'axis_vs_urdf_deg' in a]
            notm = dict((a['joint'], a.get('not_measured')) for a in ax if 'axis_vs_urdf_deg' not in a)
            failed = []
            if ok:
                worst = (max(a['axis_vs_urdf_deg'] for a in ok), max(a['origin_off_urdf_axis_mm'] for a in ok),
                         max([abs(a['slide_measured_mm'] - a['slide_plan_mm']) for a in ok if 'slide_plan_mm' in a] or [0.0]))
                if worst[0] > CK.AXIS_TOL_DEG or worst[1] > CK.AXIS_TOL_MM or worst[2] > SLIDE_TOL_MM:
                    failed.append('axis %.3g deg, line %.3g mm, slide %.3g mm off the URDF (tolerance %g deg, %g mm, '
                                  '%g mm)' % (worst + (CK.AXIS_TOL_DEG, CK.AXIS_TOL_MM, SLIDE_TOL_MM)))
            checks['axes_vs_urdf'] = _items(sorted(set(a['joint'] for a in ok) - set(notm)), failed, [],
                                            sorted(notm.items()), 'modules')
        except Exception as e:
            checks['axes_vs_urdf'] = _error(e)
    else:
        checks['axes_vs_urdf'] = _check('NOT_PERFORMED', 'the device URDF did not load', error=True)
    order = D.module_order_problem(d, robot)
    checks['module_order'] = _check('FAIL' if order else 'PASS', order)
    checks['urdf_sha256'] = (_check('PASS') if sha_ok else
                             _check('FAIL', 'the URDF file\'s sha256 is not the one the dump was planned against'))
    # ---- the links measured on the solid ----
    links = dict((L['name'], L) for L in d.get('links') or [])
    meas['links'] = {}
    link_fail, link_err, findings = [], [], []
    sec = {'measured': [], 'failed': [], 'na': [], 'np': []}
    for p in parts:
        if p.kind == 'link':
            try:
                m = CK.link_measures(d, p, links[p.name])
                meas['links'][p.name] = m
                why = []
                for k in ('rotor_holes', 'counterbores', 'insert_holes'):
                    if m[k]['missing']:
                        why.append('%s %d of %d not found (one to one, radius, one run over the depth, a clear screw '
                                   'gauge)' % (k, m[k]['missing'], m[k]['n_plan']))
                    for i in m[k].get('blocked') or []:
                        findings.append('%s %s %d: the hole runs %s instead of %s mm: other material of the part '
                                        'reaches into the cut (the screw cannot go in)'
                                        % (p.name, k, i + 1, ['%.3f' % z for z in m[k]['z_measured_mm'][i]],
                                           m[k]['z_plan_mm']))
                for k in ('journal', 'pad'):
                    if m[k + '_r_mm'] is None or abs(m[k + '_r_mm'] - m[k + '_r_plan_mm']) > 1e-6:
                        why.append('%s radius %s (plan %g)' % (k, m[k + '_r_mm'], m[k + '_r_plan_mm']))
                if not all(any(abs(a - b) <= 1e-5 for a in m['plate_faces_z_mm']) for b in m['plate_z_plan_mm']):
                    why.append('plate faces at %s in the plate frame (plan %s)' % (m['plate_faces_z_mm'], m['plate_z_plan_mm']))
                if why:
                    link_fail.append('%s: %s' % (p.name, '; '.join(why)))
                section_items(p.name, links[p.name], m, sec, d, p)
            except Exception as e:
                meas['links'][p.name] = {'error': '%s: %s' % (type(e).__name__, e)}
                link_err.append('%s (%s: %s)' % (p.name, type(e).__name__, e))
        if p.kind == 'end_link':
            try:
                m = CK.end_link_measures(d, p, D.end_link(d))
                meas['end_link'] = m
                why = []
                for k in ('flange_holes', 'pin', 'rotor_holes', 'counterbores'):
                    if k in m and m[k]['missing']:
                        why.append('%s %d of %d not found' % (k, m[k]['missing'], m[k]['n_plan']))
                    for i in (m.get(k) or {}).get('blocked') or []:
                        findings.append('%s %s %d: the hole runs %s instead of %s mm: other material of the part '
                                        'reaches into the cut (the screw cannot go in)'
                                        % (p.name, k, i + 1, ['%.3f' % z for z in m[k]['z_measured_mm'][i]],
                                           m[k]['z_plan_mm']))
                if m['mount_face_z_mm'] is None or abs(m['mount_face_z_mm'] - m['mount_face_z_plan_mm']) > 1e-6:
                    why.append('mount face at %s (plan %g)' % (m['mount_face_z_mm'], m['mount_face_z_plan_mm']))
                if why:
                    link_fail.append('%s: %s' % (p.name, '; '.join(why)))
            except Exception as e:
                meas['end_link'] = {'error': '%s: %s' % (type(e).__name__, e)}
                link_err.append('%s (%s: %s)' % (p.name, type(e).__name__, e))
    rep['measured'] = meas
    rep['plan_findings_on_holes'] = findings
    n_links = sum(1 for p in parts if p.kind in ('link', 'end_link'))
    if not n_links:
        checks['link_features'] = _check('NOT_APPLICABLE', 'no link or end link was built')
    elif link_err:
        checks['link_features'] = _check('NOT_PERFORMED', 'measurement raised on %s%s' % (
            ', '.join(link_err), ('; failed on the others: %s' % '; '.join(link_fail)) if link_fail else ''),
            error=True, failed=link_fail)
    else:
        checks['link_features'] = _check('FAIL' if link_fail else 'PASS', '; '.join(link_fail) if link_fail else None,
                                         parts_measured=n_links)
    if not any(p.kind == 'link' for p in parts):
        checks['ribbon_section'] = _check('NOT_APPLICABLE', 'no link was built')
    elif link_err:
        checks['ribbon_section'] = _check('NOT_PERFORMED', 'measurement raised (see link_features)', error=True)
    else:
        checks['ribbon_section'] = _items(sec['measured'], sec['failed'], sec['na'], sec['np'],
                                          'ribbon items (W, T, turn, junctions per link)')
    log('  measured axes, links (%.0f s)' % (time.time() - t0))
    # ---- clash volumes at the poses ----
    rep['interference'] = {}
    sample = sampled_poses(labels, wins)
    if not interference:
        checks['interference'] = _check('NOT_PERFORMED', 'interference not asked for (--no-interference)', on_request=True)
        checks['stops'] = _check('NOT_PERFORMED', 'needs the interference step (--no-interference)', on_request=True)
    elif device is None or ms is None:
        checks['interference'] = _check('NOT_PERFORMED', 'no device URDF or no meshes', error=True)
        checks['stops'] = _check('NOT_PERFORMED', 'no device URDF or no meshes', error=True)
    else:
        poses = [('drawn_pose', q, rep['pose']['drawn_is'], [])]
        poses += [(txt, qq, '--check-pose', []) for txt, qq in extra]
        poses += [(k, qq, 'the default sample inside the windows (seed %d)' % SAMPLE_SEED, []) for k, qq in sample]
        poses += [(w['key'], w['pose_deg'], w['source'], w['planner_touching']) for w in wit]
        nc_total, err_at, n_pairs = 0, [], 0
        try:
            entries = CT.by_pair(pkg['contacts'])
            zones = CL.Zones(X.body_frames(d))
            fixed = {}
        except Exception as e:
            entries, err_at = None, ['intended contacts: %s: %s' % (type(e).__name__, e)]
        for key, qq, src, touching in (poses if entries is not None else []):
            try:
                res = CL.run(parts, ms, device.placements(qq), entries, zones, fixed)
                res['pose_deg'] = qq
                res['source'] = src
                res['outside_urdf_limits'] = [a for a, _b, _c, _e in K.out_of_range(robot, labels, names, qq)]
                if touching:
                    res['planner_touching_replayed'] = replay(res, touching, parts)
                nc_total += len(res['not_checked'])
                n_pairs += res['pairs_checked']
            except Exception as e:
                res = {'not_performed': 'error: %s: %s' % (type(e).__name__, e), 'pose_deg': qq, 'source': src}
                err_at.append(key)
            rep['interference'][key] = res
            log('  interference at %s: %s' % (key, res.get('not_performed') or '%d pairs checked, %d rows, clashes %s' % (
                res['pairs_checked'], len(res['rows']), [('%s x %s %.1f' % (r['a'], r['b'], r['outside_zone_mm3']))
                                                         for r in res['rows'] if r['class'].startswith('CLASH')])))
        rep['interference_coverage'] = {
            'poses': len(poses), 'pairs_per_pose': len(parts) * (len(parts) - 1) // 2, 'pose_pairs_checked': n_pairs,
            'pose_pairs_not_checked': nc_total, 'drawn': 1, 'check_poses': len(extra), 'sampled': len(sample),
            'sample': {'seed': SAMPLE_SEED, 'fractions': list(SAMPLE_FRACTIONS), 'random': SAMPLE_RANDOM,
                       'generator': 'numpy.random.default_rng(%d).uniform inside each joint\'s window (a turn where '
                                    'nothing bounds it)' % SAMPLE_SEED},
            'witnesses': len(wit), 'chord_mm': MS.TOL, 'errors': CL.error_text(),
            'words': 'sampled, not a proof of clearance'}
        if err_at:
            checks['interference'] = _check('NOT_PERFORMED', 'error at %s' % ', '.join(err_at), error=True)
        else:
            checks['interference'] = _check('FAIL' if nc_total else 'PASS',
                                            '%d pairs NOT CHECKED (part meshes not usable)' % nc_total if nc_total else None,
                                            poses=len(poses), pose_pairs_checked=n_pairs, engine=CL.engine_text(),
                                            note='clashes are findings about the plan, not failures of the build; '
                                                 'sampled, not a proof of clearance')
        try:
            rep['stops'] = CK.stop_brackets(d, parts, device, ref, ms, wins)
            st = rep['stops']
            checks['stops'] = _items(
                [r['joint'] for r in st if 'pass' in r],
                ['stop at %s: %s' % (r['joint'], stop_why(r)) for r in st if r.get('pass') is False],
                [(r['joint'], r['not_applicable']) for r in st if 'not_applicable' in r],
                [(r['joint'], r['not_performed']) for r in st if 'not_performed' in r], 'joints')
        except Exception as e:
            checks['stops'] = _error(e)
        log('  clashes, stop brackets (%.0f s)' % (time.time() - t0))
    # ---- the outcome ----
    fails = []
    lost = [r['part'] for r in inv if r['state'] == 'BUILDER_FAILURE']
    if lost:
        fails.append('builder failure: %s' % ', '.join(lost))
    if bad:
        fails.append('invalid solid: %s' % ', '.join(bad))
    for k, v in checks.items():
        if v['state'] == 'FAIL':
            fails.append('check %s: %s' % (k, v.get('why') or 'failed'))
        elif v.get('error'):
            fails.append('check %s raised or could not run: %s' % (k, v['why']))
    unchecked = ['%s %s' % (k, v.get('why')) for k, v in checks.items()
                 if v['state'] in ('NOT_PERFORMED', 'PARTLY_PERFORMED') and not v.get('error') and not v.get('on_request')]
    skipped = ['%s (%s)' % (k, v.get('why')) for k, v in checks.items() if v.get('on_request')]
    refused = [r['part'] for r in inv if r['state'] == 'REFUSED_BY_PLANNER']
    rep['checks'] = checks
    rep['failures'] = fails
    rep['checks_not_performed'] = unchecked
    rep['checks_skipped_on_request'] = skipped
    rep['partial'] = bool(fails or refused)
    tail = ''.join('; %s: %s' % (w, '; '.join(x)) for w, x in (('checks not performed', unchecked),
                                                               ('skipped on request', skipped)) if x)
    if fails:
        rep['result'] = 'FAIL (partial build: %s)' % '; '.join(fails)
        rep['exit_code'] = EXIT_FAIL
    elif refused:
        rep['result'] = 'PARTIAL: refused by the planner: %s%s' % (', '.join(refused), tail)
        rep['exit_code'] = EXIT_OK
    elif unchecked:
        rep['result'] = 'BUILT, NOT ALL CHECKS PERFORMED: %s' % tail[len('; checks not performed: '):]
        rep['exit_code'] = EXIT_OK
    elif skipped:
        rep['result'] = 'BUILT, CHECKS SKIPPED ON REQUEST: %s' % '; '.join(skipped)
        rep['exit_code'] = EXIT_OK
    else:
        rep['result'] = ('COMPLETE: every part the plan names is built and every check measured everything it covers '
                         '(what does not exist on a part is NOT APPLICABLE, named in the checks)')
        rep['exit_code'] = EXIT_OK
    status_txt = '%s%s' % ('FAIL, PARTIAL' if fails else 'PARTIAL' if refused else
                           'built, not all checked' if unchecked else 'built, checks skipped on request' if skipped
                           else 'complete', ': ' + ', '.join(lost + refused) if (lost or refused) else '')
    # ---- outputs ----
    step_path = os.path.join(out_dir, '%s.step' % prefix)
    try:
        export_step(parts, M, step_path, '%s %s (%s)' % (d.get('arm'), tag, status_txt),
                    'screw heads (%s)' % ('planner model' if tag not in ('gen-v0', 'gen-v1') else 'ISO 4762, BuildArm'))
        rep['step'] = os.path.basename(step_path)
        rep['step_bytes'] = os.path.getsize(step_path)
    except Exception as e:
        rep['step'] = None
        rep['failures'].append('STEP not written: %s: %s' % (type(e).__name__, e))
    from . import render as RD
    try:
        rep['caption'] = RD.caption_lines(rep, d, source, pose_text)
    except Exception as e:
        rep['caption'] = None
        rep['failures'].append('caption not written: %s: %s' % (type(e).__name__, e))
    if render:
        try:
            posed = [G.motion(p.shape, M[p.body]) for p in parts]
            scene = RD.Scene(parts, posed, M, P.COLORS)
            rep['views'] = [os.path.basename(v) for v in RD.standard_views(scene, parts, M, d, out_dir, prefix,
                                                                          rep['caption'])]
            log('  views (%.0f s)' % (time.time() - t0))
        except Exception as e:
            rep['views'] = None
            rep['failures'].append('views not written: %s: %s' % (type(e).__name__, e))
            rep['views_error'] = traceback.format_exc()[-1500:]
    if rep['failures'] and rep['exit_code'] != EXIT_FAIL:
        rep['result'] = 'FAIL (partial build: %s)' % '; '.join(rep['failures'])
        rep['exit_code'] = EXIT_FAIL
        rep['partial'] = True
        try:
            rep['caption'] = RD.caption_lines(rep, d, source, pose_text)
        except Exception:
            pass
    rep['time_s'] = time.time() - t0
    rep['summary'] = summarize(rep)
    _write(rep, out_dir, prefix)
    rep['_parts'], rep['_M'], rep['_device'], rep['_ms'] = parts, M, device, ms
    return rep
