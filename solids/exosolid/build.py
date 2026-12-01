"""One arm from one plan dump: parts, pose, checks, STEP, PNG views, JSON report."""
import json
import math
import os
import platform
import time
import traceback

from . import check as CK
from . import constants as C
from . import dump as D
from . import geom as G
from . import parts as P
from . import pose as K
from . import urdf as U


def _round(x, nd=6):
    """Floats to 9 significant digits (small residuals stay visible), nan and inf to None."""
    if isinstance(x, float):
        return float('%.9g' % x) if math.isfinite(x) else None
    if isinstance(x, dict):
        return dict((k, _round(v, nd)) for k, v in x.items())
    if isinstance(x, (list, tuple)):
        return [_round(v, nd) for v in x]
    return x


def summarize(rep):
    """The few numbers to read first, all taken from the rest of the report."""
    out = {'parts': len(rep.get('parts') or []),
           'all_parts_one_valid_closed_solid': rep.get('all_parts_one_valid_closed_solid'),
           'missing': [m['part'] for m in rep.get('missing') or []]}
    meas = rep.get('measured') or {}
    ax = list(meas.get('module_axes_at_drawn_pose') or []) + list(
        (meas.get('module_axes_at_probe_pose') or {}).get('rows') or [])
    if ax:
        out['axis_vs_urdf_max_deg'] = max(a.get('axis_vs_urdf_deg', 0.0) for a in ax)
        out['origin_off_urdf_axis_max_mm'] = max(a.get('origin_off_urdf_axis_mm', 0.0) for a in ax)
        sl = [abs(a['slide_measured_mm'] - a['slide_plan_mm']) for a in ax if 'slide_plan_mm' in a]
        out['slide_vs_plan_max_mm'] = max(sl) if sl else None
    holes, missing, secs = 0.0, 0, []
    for _n, m in (meas.get('links') or {}).items():
        for k in ('rotor_holes', 'counterbores', 'insert_holes'):
            if k in m:
                holes = max(holes, m[k]['max_pos_err_mm'])
                missing += m[k]['missing']
        sec = m.get('section') or {}
        if 'width_mm' in sec:
            secs.append((sec['width_mm'], sec['thickness_mm']))
    out['link_holes_max_pos_err_mm'] = holes
    out['link_holes_missing'] = missing
    out['ribbon_sections_measured'] = secs
    poses = {}
    for k, v in (rep.get('interference') or {}).items():
        rows = v['rows']
        poses[k] = {'clashes': ['%s x %s %.1f mm3' % (r['a'], r['b'], r['volume_mm3'])
                                for r in rows if r['class'].startswith('CLASH')],
                    'slivers': len([r for r in rows if r['class'].startswith('sliver')]),
                    'stop_contacts': ['%s x %s %.2f mm3' % (r['a'], r['b'], r['volume_mm3'])
                                      for r in rows if r['class'] == 'stop contact'],
                    'brep_disagreements': v.get('brep_disagreements')}
    out['interference'] = poses
    st = rep.get('stops') or []
    out['stops_pass'] = '%d of %d' % (sum(1 for x in st if x['pass']), len(st))
    return out


def windows_deg(d, kin):
    """Each joint's travel window (deg): the planner's stop window where the dump has one, else
    the capped URDF range the planner sized the stop for, else the URDF limits, else a turn."""
    w = d.get('planner_stop_windows_deg') or {}
    out = {}
    for m in d['modules']:
        lab = m['label']
        if lab in w:
            out[lab] = (float(w[lab][0]), float(w[lab][1]))
        elif m.get('planner_limits_rad'):
            out[lab] = tuple(math.degrees(v) for v in m['planner_limits_rad'])
        else:
            lim = kin.limits_deg(lab)
            out[lab] = lim if lim else (-180.0, 180.0)
    return out


def build_parts(d, module_step=None):
    """All parts of the arm at q = 0, and what the plan lacks."""
    mods = D.module_by_label(d)
    parts, missing = [], []
    links = d.get('links') or []
    for L in links:
        if L['status'] != 'planned':
            missing.append({'part': L['name'], 'why': 'refused by the planner: %s' % L.get('reason')})
            continue
        try:
            parts.append(P.build_link(d, L, mods))
        except Exception as e:
            missing.append({'part': L['name'], 'why': 'the builder failed: %s: %s' % (type(e).__name__, e),
                            'trace': traceback.format_exc()[-1500:]})
    E = D.end_link(d)
    if E is None:
        missing.append({'part': 'end link', 'why': d.get('end_mount_why') or 'the plan has no end link'})
    elif E.get('status') != 'planned':
        missing.append({'part': E['name'], 'why': 'refused by the planner: %s' % E.get('reason')})
    else:
        try:
            parts.append(P.build_end_link(d, E))
        except Exception as e:
            missing.append({'part': E['name'], 'why': 'the builder failed: %s: %s' % (type(e).__name__, e),
                            'trace': traceback.format_exc()[-1500:]})
        t = P.build_tool(d, E)
        if t is not None:
            parts.append(t)
        else:
            missing.append({'part': '%s tool box' % E['name'], 'why': 'no tool box in this dump (gen-v3 adds it)'})
    source = P.StepModule(module_step) if module_step else P.StandInModule(P.module_numbers(d))
    parts += P.build_modules(d, source)
    # a real module STEP carries its own rotor bolts; the insert screws are in no module model
    parts += P.build_heads(d, links, E if E is not None and E.get('status') == 'planned' else None,
                           rotor_heads=not module_step)
    return parts, missing, source


def export_step(parts, M, path, title):
    from build123d import Color, Compound, export_step as _export
    groups = {}
    order = []
    for p in parts:
        g = {'link': 'links', 'end_link': 'end link', 'tool_box': 'reference',
             'rotor_head': 'screw heads (planner model)', 'insert_head': 'screw heads (planner model)'}.get(p.kind)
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


def build(dump_path, out_dir, pose_text=None, check_poses=(), module_step=None, render=True,
          interference=True, prefix=None, log=print, brep_check=True, auto_poses=True):
    t0 = time.time()
    d = D.load(dump_path)
    os.makedirs(out_dir, exist_ok=True)
    tag = D.tag(d)
    prefix = prefix or '%s__%s' % (tag, d.get('arm'))
    rep = {'format': 'exo-solids-report/1', 'dump': os.path.relpath(d['_path'], D.REPO),
           'arm': d.get('arm'), 'planner_tag': tag, 'dump_status': d.get('status'),
           'dump_failures': d.get('failures'), 'builder': 'solids/exosolid (EXO-633)',
           'kernel': None, 'constants_from_modules': C.PROVENANCE}
    try:
        import build123d
        import OCP
        rep['kernel'] = 'build123d %s on OCP %s (OpenCascade), Python %s' % (
            build123d.__version__, getattr(OCP, '__version__', '?'), platform.python_version())
    except Exception:
        pass
    if d.get('status') in ('running', 'crash', 'no_plan') or not d.get('modules'):
        rep['result'] = 'nothing to build: dump status %r' % d.get('status')
        with open(os.path.join(out_dir, '%s.report.json' % prefix), 'w') as fh:
            json.dump(_round(rep), fh, indent=1)
        log(rep['result'])
        return rep
    urdf_path, sha_ok = D.urdf_path(d)
    rep['urdf'] = {'path': os.path.relpath(urdf_path, D.REPO) if urdf_path else None, 'sha256_matches_dump': sha_ok}
    urdf = U.Urdf(urdf_path)
    log('%s %s: building parts' % (tag, d.get('arm')))
    parts, missing, source = build_parts(d, module_step)
    rep['module_model'] = source.name
    rep['missing'] = missing
    kin = K.Kinematics(urdf, d['modules'])
    ref, ref_src = D.reference_pose_deg(d)
    q = dict(ref)
    q.update(K.parse_pose(pose_text, kin.labels, kin.names))
    rep['pose'] = {'reference_deg': ref, 'reference_from': ref_src, 'drawn_deg': q,
                   'rule': 'product of exponentials about the URDF joint axes at q = 0 '
                           '(rangegate.motions); body k turns with joints 1..k'}
    M = kin.motions(q)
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
                     'note': p.meta.get('reference')})
    rep['parts'] = rows
    bad = [r['name'] for r in rows if not r['one_closed_solid']]
    rep['all_parts_one_valid_closed_solid'] = not bad
    rep['parts_not_one_valid_closed_solid'] = bad
    log('  %d parts, %d not one valid closed solid %s; missing: %s'
        % (len(parts), len(bad), bad, [m['part'] for m in missing]))
    # ---- measured on the solids ----
    meas = {'module_axes_at_drawn_pose': CK.module_axes(d, parts, kin, urdf, q, M)}
    zero = dict((lab, 0.0) for lab in kin.labels)
    meas['module_axes_at_q0'] = CK.module_axes(d, parts, kin, urdf, zero, kin.motions(zero))
    probe = dict((lab, 20.0 + 7.0 * i) for i, lab in enumerate(kin.labels))
    meas['module_axes_at_probe_pose'] = {'pose_deg': probe,
                                         'rows': CK.module_axes(d, parts, kin, urdf, probe, kin.motions(probe))}
    links = dict((L['name'], L) for L in d.get('links') or [])
    meas['links'] = {}
    for p in parts:
        if p.kind == 'link':
            try:
                meas['links'][p.name] = CK.link_measures(d, p, links[p.name])
            except Exception as e:
                meas['links'][p.name] = {'error': '%s: %s' % (type(e).__name__, e)}
        if p.kind == 'end_link':
            try:
                meas['end_link'] = CK.end_link_measures(d, p, D.end_link(d))
            except Exception as e:
                meas['end_link'] = {'error': '%s: %s' % (type(e).__name__, e)}
    rep['measured'] = meas
    log('  measured axes, links (%.0f s)' % (time.time() - t0))
    if interference:
        from . import meshes as MS
        ms = MS.MeshSet(parts)
        rep['meshes'] = {'chord_mm': MS.TOL, 'angle_rad': MS.ANG, 'merge_mm': MS.MERGE, 'parts': ms.report()}
        rep['interference'] = {'drawn_pose': CK.interference(d, parts, M, ms, brep_check=brep_check)}
        log('  interference at the drawn pose: %d rows (%.0f s)'
            % (len(rep['interference']['drawn_pose']['rows']), time.time() - t0))
        for txt in check_poses:
            qq = dict(ref)
            qq.update(K.parse_pose(txt, kin.labels, kin.names))
            res = CK.interference(d, parts, kin.motions(qq), ms, brep_check=brep_check)
            res['pose_deg'] = qq
            rep['interference'][txt] = res
            log('  interference at %s: %d rows' % (txt, len(res['rows'])))
        if auto_poses:
            win = windows_deg(d, kin)
            rep['windows_deg'] = win
            for frac in (0.25, 0.5, 0.75):
                qq = dict((lab, lo + frac * (hi - lo)) for lab, (lo, hi) in win.items())
                res = CK.interference(d, parts, kin.motions(qq), ms, brep_check=brep_check)
                res['pose_deg'] = qq
                key = 'auto: every joint at %d%% of its window' % int(100 * frac)
                rep['interference'][key] = res
                log('  interference at %s: %d rows' % (key, len(res['rows'])))
        rep['stops'] = CK.stop_brackets(d, parts, kin, ref, ms)
        log('  stop brackets (%.0f s)' % (time.time() - t0))
    # ---- outputs ----
    step_path = os.path.join(out_dir, '%s.step' % prefix)
    export_step(parts, M, step_path, '%s %s' % (d.get('arm'), tag))
    rep['step'] = os.path.basename(step_path)
    rep['step_bytes'] = os.path.getsize(step_path)
    if render:
        from . import render as RD
        posed = [G.motion(p.shape, M[p.body]) for p in parts]
        scene = RD.Scene(parts, posed, M, P.COLORS)
        pose_txt = 'reference pose' if not pose_text else 'pose %s' % pose_text
        title = '%s %s (%s, dump %s), %s' % (d.get('arm'), tag, 'built headless, build123d', d.get('status'), pose_txt)
        rep['views'] = [os.path.basename(v) for v in RD.standard_views(scene, parts, M, d, out_dir, prefix, title)]
        log('  views (%.0f s)' % (time.time() - t0))
    rep['time_s'] = time.time() - t0
    rep['summary'] = summarize(rep)
    with open(os.path.join(out_dir, '%s.report.json' % prefix), 'w') as fh:
        json.dump(_round(rep), fh, indent=1)
    return rep, parts, M
