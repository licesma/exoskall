"""Headless PNG views of the posed parts: the kernel's own tessellation drawn by VTK
(pyvista, off screen), orthographic cameras, parts coloured by kind, feature edges in black.

The camera rule is the one tools/bridge_scripts/shot_exo472.py used for the Fusion
screenshots of EXO-472 (view along -d, framing a set of points with a margin), so the same
views can be put side by side.
"""
import math

import numpy as np

from . import geom as G

LEGEND = [('link', 'links'), ('end_link', 'end link'), ('stator', 'module stator (stand-in)'),
          ('rotor', 'module rotor face (stand-in)'), ('actuator', 'actuator box (stand-in)'),
          ('module_step', 'module (from its STEP)'),
          ('joint_stop', 'joint stop and link stop'), ('rotor_head', 'M3 screw heads'),
          ('tool_box', 'tool box (reference)')]


def _wrap(text, width):
    words, lines, cur = text.split(' '), [], ''
    for w in words:
        if cur and len(cur) + 1 + len(w) > width:
            lines.append(cur)
            cur = '   ' + w
        else:
            cur = (cur + ' ' + w) if cur else w
    if cur:
        lines.append(cur)
    return lines


def caption_lines(rep, d, source, pose_text):
    """What every picture states (EXO-713): generator and arm; the pose drawn and what it is;
    joints outside their URDF range there; parts refused, failed, invalid or not drawn, by name,
    and what floats because of them; the module model; no fillets, no labels; the dump's status
    as it gives it; the result of the build; stored section normals off the carried frame.
    [(text, colour key)], colour 'red' for what is wrong or missing."""
    out = []
    tag, arm = rep.get('planner_tag'), rep.get('arm')
    out.append(('%s %s, built headless (build123d) from %s' % (tag, arm, rep.get('dump')), None))
    pose = rep.get('pose') or {}
    q = pose.get('drawn_deg') or {}
    out.append(('pose: %s = (%s) deg' % (pose.get('drawn_is'), ', '.join('%s %.4g' % (k, v) for k, v in q.items())), None))
    oor = pose.get('outside_urdf_limits') or []
    if oor:
        out.append(('joints outside their URDF range at this pose: %s' % ', '.join(
            '%s %.4g (range %.4g .. %.4g)' % (r['joint'], r['deg'], r['lower'], r['upper']) for r in oor), 'red'))
    else:
        out.append(('every joint inside its URDF range at this pose', None))
    st = '; '.join(x for x in ('dump status %r' % rep.get('dump_status'),
                               'planner_plan_status %r' % rep['planner_plan_status'] if rep.get('planner_plan_status') else '')
                   if x)
    out.append((st, None))
    inv = rep.get('inventory') or []
    by = {}
    for r in inv:
        by.setdefault(r['state'], []).append(r)
    labels = [m['label'] for m in d.get('modules') or []]
    for state, txt in (('REFUSED_BY_PLANNER', 'refused by the planner'), ('BUILDER_FAILURE', 'NOT BUILT (builder failure)'),
                       ('INVALID_SOLID', 'invalid solid'), ('NOT_DRAWN', 'not drawn')):
        if by.get(state):
            out.append(('%s: %s' % (txt, ', '.join(r['part'] for r in by[state] if r.get('kind') != 'tool_box'
                                                   or state != 'REFUSED_BY_PLANNER') or
                                    ', '.join(r['part'] for r in by[state])), 'red'))
    if by.get('NOT_IN_PLAN'):
        out.append(('not in the plan: %s' % '; '.join('%s (%s)' % (r['part'], (r.get('why') or '')[:100])
                                                      for r in by['NOT_IN_PLAN']), None))
    E = d.get('end_link')
    lost = dict((L['name'], L) for L in d.get('links') or [] if L['name'] in
                [r['part'] for r in by.get('REFUSED_BY_PLANNER', []) + by.get('BUILDER_FAILURE', [])])
    for nm, L in lost.items():
        if L.get('b') in labels:
            k = labels.index(L['b'])
            after = labels[k:] + ([E['name']] if isinstance(E, dict) and E.get('status') == 'planned' else [])
            out.append(('no %s between %s and %s: %s drawn at the planned frames with no link holding them '
                        '(they float in the picture)' % (nm, L['a'], L['b'], ', '.join(after)), 'red'))
    if isinstance(E, dict) and E.get('name') in [r['part'] for r in by.get('REFUSED_BY_PLANNER', []) + by.get('BUILDER_FAILURE', [])]:
        out.append(('no end link on %s (%s)' % (E.get('a'), E.get('reason') or 'not built'), 'red'))
    out.append(('module: %s; %s; no fillets, no labels' % (
        'stand-in from the dump\'s module block (stator, joint stop, rotor face, actuator box)'
        if rep.get('module_is_stand_in') else rep.get('module_model'), rep.get('screw_heads') or 'screw heads'), None))
    inter = (rep.get('interference') or {}).get('drawn_pose')
    if inter and 'rows' in inter:
        cl = [r for r in inter['rows'] if r['class'].startswith('CLASH')]
        un = [r for r in inter['rows'] if r['class'].startswith('UNRESOLVED')]
        nc = len(inter.get('not_checked') or [])
        how = 'manifold3d on meshes, chord %g mm on every part; %d of %d pairs checked, %d not checked' % (
            inter.get('chord_mm', rep.get('meshes', {}).get('chord_mm', 0.0)), inter['pairs_checked'],
            inter['pairs_total'], nc)
        if cl:
            out.append(('clashes at this pose (%s): %s%s' % (how, ', '.join(
                '%s x %s %.1f mm3' % (r['a'], r['b'], r['outside_zone_mm3']) for r in cl[:6]),
                '; %d more' % (len(cl) - 6) if len(cl) > 6 else ''), 'red'))
        elif not inter['pairs_checked']:
            out.append(('clashes at this pose: NO pair checked (%s)' % how, 'red'))
        else:
            out.append(('no clash of 1 mm3 or more at this pose among the pairs checked (%s)' % how,
                        'red' if nc else None))
        if un:
            out.append(('UNRESOLVED NEAR THE LINE at this pose (no thicker than the chord): %s' % ', '.join(
                '%s x %s reads %.3g mm3' % (r['a'], r['b'], r['outside_zone_mm3']) for r in un[:4]), 'red'))
        out.append(('mesh method, both directions: an overlap thinner than the chord can read 0 (a true 1.25 mm3 '
                    'reads 0); an exact fit of curved faces can read up to about area x chord (4.13 mm3 on a r 26 pin '
                    'in its bore)', None))
    else:
        out.append(('clashes at this pose: not checked', 'red'))
    cov = rep.get('interference_coverage')
    if cov:
        hit = [k for k, v in (rep.get('interference') or {}).items()
               if k != 'drawn_pose' and any(r['class'].startswith('CLASH') for r in v.get('rows') or [])]
        out.append(('clash check: %d poses (%d sampled inside the windows, seed %d; %d witnesses; %d given), %d pairs '
                    'each, %d not checked; sampled, not a proof of clearance; clashes at %d other poses (report)' % (
                        cov['poses'], cov['sampled'], cov['sample']['seed'], cov['witnesses'], cov['check_poses'],
                        cov['pairs_per_pose'], cov['pose_pairs_not_checked'], len(hit)), 'red' if hit else None))
    nc = rep.get('checks_not_performed') or []
    if nc:
        out.append(('checks not performed: %s' % '; '.join(nc), 'red'))
    sk = rep.get('checks_skipped_on_request') or []
    if sk:
        out.append(('checks skipped on request: %s' % '; '.join(sk), 'red'))
    off = rep.get('dump_normals_off_carried') or {}
    if off:
        out.append(('the dump\'s stored section normals differ from the carried frame (the ribbon is drawn with the '
                    'carried one, as the scorer judges it): %s' % ', '.join('%s %.2f deg' % kv for kv in sorted(off.items())),
                    'red'))
    hf = rep.get('plan_findings_on_holes') or []
    if hf:
        out.append(('plan finding, screw access blocked (material over the hole): %s' % ', '.join(
            ' '.join(f.split(' ')[:3]) for f in hf), 'red'))
    res = rep.get('result') or ''
    out.append(('build: %s' % res, 'red' if res.startswith(('FAIL', 'PARTIAL')) else None))
    return out


def _pv():
    import pyvista as pv
    pv.OFF_SCREEN = True
    return pv


def face_mesh(face, tol=0.05, ang=0.2):
    v, t = face.tessellate(tol, ang)
    if not t:
        return None, None
    return np.array([[p.X, p.Y, p.Z] for p in v]), np.array(t, dtype=np.int64)


def in_stop(F, stop, c):
    """Is the point c (world) in the link stop block of frame F (deg, mm)?"""
    q = G.world_to_frame(F, c)
    r = math.hypot(q[0], q[1])
    if not (stop['r_in'] - 0.02 <= r <= stop['r_out'] + 0.02):
        return False
    if not (stop['z'][0] - 0.02 <= q[2] <= stop['z'][1] + 0.02):
        return False
    a = math.degrees(math.atan2(q[1], q[0]))
    dd = (a - stop['centre_deg'] + 180.0) % 360.0 - 180.0
    return abs(dd) <= stop['half_deg'] + 0.05


def part_meshes(part, shape, M, colors, tol=0.05):
    """[(points, triangles, rgb, opacity)] for one posed part. A link's stop block faces get the
    stop colour (the link stays one solid; only the picture splits it)."""
    out = []
    stop = part.meta.get('stop')
    FA = part.meta.get('frame_a')
    base = colors.get(part.kind, part.color)
    opacity = 0.35 if part.kind == 'tool_box' else 1.0
    if stop and FA is not None:
        groups = {'base': ([], []), 'stop': ([], [])}
        Mi = M
        for f in part.shape.faces():
            c = f.center()
            key = 'stop' if in_stop(FA, stop, [c.X, c.Y, c.Z]) else 'base'
            pts, tri = face_mesh(G.motion(f, Mi), tol)
            if pts is None:
                continue
            P, T = groups[key]
            off = sum(len(p) for p in P)
            P.append(pts)
            T.append(tri + off)
        for key, (P, T) in groups.items():
            if P:
                out.append((np.vstack(P), np.vstack(T), colors['link_stop'] if key == 'stop' else base, opacity))
        return out
    v, t = shape.tessellate(tol, 0.2)
    if t:
        out.append((np.array([[p.X, p.Y, p.Z] for p in v]), np.array(t, dtype=np.int64), base, opacity))
    return out


class Scene(object):
    def __init__(self, parts, posed, M, colors, tol=0.05):
        pv = _pv()
        self.items = []
        for p, s in zip(parts, posed):
            for pts, tri, rgb, op in part_meshes(p, s, M[p.body], colors, tol):
                faces = np.hstack([np.full((len(tri), 1), 3, dtype=np.int64), tri]).ravel()
                mesh = pv.PolyData(pts, faces)
                self.items.append((p, mesh, rgb, op))
        self.points = np.vstack([m.points for _p, m, _c, _o in self.items]) if self.items else np.zeros((1, 3))

    def shot(self, path, d, frame_pts, pad, up=(0.0, 0.0, 1.0), size=(1600, 1000), margin=1.12,
             title=None, legend=True, hide=()):
        """Orthographic view along -d framing the spheres (frame_pts, pad) with `margin`
        (shot_exo472.fit)."""
        n = G.v_unit(list(d))
        f = [-v for v in n]
        u = G.v_unit(G.v_sub(list(up), G.v_scale(f, G.v_dot(up, f))))
        r = G.v_cross(f, u)
        P = np.array(frame_pts, dtype=float)
        pr, pu, pf = P @ np.array(r), P @ np.array(u), P @ np.array(f)
        cr, cu, cf = 0.5 * (pr.min() + pr.max()), 0.5 * (pu.min() + pu.max()), pf.mean()
        c = [cr * r[i] + cu * u[i] + cf * f[i] for i in range(3)]
        w, h = pr.max() - pr.min() + 2 * pad, pu.max() - pu.min() + 2 * pad
        ext = max(h, w / (float(size[0]) / float(size[1]))) * margin
        return self.shot_at(path, d, c, ext, up=up, size=size, title=title, legend=legend, hide=hide)

    def shot_at(self, path, d, target, ext, up=(0.0, 0.0, 1.0), size=(1600, 1000), title=None,
                legend=True, hide=(), highlight=None):
        """Orthographic view along -d at `target`, `ext` mm of view height. `highlight` is an
        optional extra mesh (points, triangles) drawn in red, for an overlap volume."""
        pv = _pv()
        pl = pv.Plotter(off_screen=True, window_size=size)
        pl.set_background('white')
        for p, mesh, rgb, op in self.items:
            if p.kind in hide:
                continue
            pl.add_mesh(mesh, color=rgb, opacity=op, smooth_shading=False, specular=0.15,
                        ambient=0.25, diffuse=0.75)
            if op >= 1.0:
                edges = mesh.extract_feature_edges(feature_angle=35.0, boundary_edges=True,
                                                   non_manifold_edges=False, manifold_edges=False)
                if edges.n_points:
                    pl.add_mesh(edges, color=(0.08, 0.08, 0.08), line_width=1.0)
        if highlight is not None:
            pts, tri = highlight
            faces = np.hstack([np.full((len(tri), 1), 3, dtype=np.int64), tri]).ravel()
            pl.add_mesh(pv.PolyData(pts, faces), color=(0.95, 0.05, 0.05), opacity=1.0)
        n = G.v_unit(list(d))
        f = [-v for v in n]
        u = G.v_unit(G.v_sub(list(up), G.v_scale(f, G.v_dot(up, f))))
        pl.enable_parallel_projection()
        dist = 2000.0
        pl.camera.focal_point = list(target)
        pl.camera.position = [target[i] + dist * n[i] for i in range(3)]
        pl.camera.up = u
        pl.camera.parallel_scale = ext / 2.0
        pl.camera.clipping_range = (1.0, 2 * dist + 5000.0)
        img = pl.screenshot(None, return_img=True)
        pl.close()
        from PIL import Image, ImageDraw, ImageFont
        from .parts import COLORS
        # the render takes 224 palette entries; the text and legend get exact ones of their own
        q = Image.fromarray(img).convert('RGB').quantize(colors=224, method=Image.Quantize.MEDIANCUT)
        pal = q.getpalette()[:224 * 3]
        pal += [0] * (224 * 3 - len(pal))
        extra = [(0, 0, 0), (255, 255, 255), (180, 180, 180), (242, 13, 13)]
        extra += [tuple(int(255 * c) for c in col) for col in COLORS.values()]
        extra = list(dict.fromkeys(extra))[:32]
        for c in extra:
            pal += list(c)
        pal += [0] * (256 * 3 - len(pal))
        q.putpalette(pal)
        idx = dict((c, 224 + i) for i, c in enumerate(extra))
        dr = ImageDraw.Draw(q)
        font = ImageFont.load_default(size=16)
        if title:
            items = title if isinstance(title, list) else [(title, None)]
            y = 6
            width = max(40, int(size[0] / 8.6))
            for text, col in items:
                for ln in _wrap(text, width):
                    tw = dr.textlength(ln, font=font)
                    dr.rectangle([6, y, 12 + tw, y + 18], fill=idx[(255, 255, 255)])
                    dr.text((9, y), ln, fill=idx[(242, 13, 13)] if col == 'red' else idx[(0, 0, 0)], font=font)
                    y += 19
        if legend:
            kinds = set(p.kind for p, _m, _c, _o in self.items if p.kind not in hide)
            rows = [(lab, k) for k, lab in LEGEND if k in kinds or (k == 'joint_stop' and 'link' in kinds)]
            if highlight is not None:
                rows.append(('overlap volume', None))
            x0, y0 = size[0] - 270, size[1] - 20 * len(rows) - 10
            dr.rectangle([x0 - 8, y0 - 6, size[0] - 4, size[1] - 4], fill=idx[(255, 255, 255)],
                         outline=idx[(180, 180, 180)])
            for i, (lab, k) in enumerate(rows):
                col = (242, 13, 13) if k is None else tuple(int(255 * c) for c in COLORS[k])
                dr.rectangle([x0, y0 + 20 * i + 3, x0 + 13, y0 + 20 * i + 16], fill=idx[col], outline=idx[(0, 0, 0)])
                dr.text((x0 + 20, y0 + 20 * i), lab, fill=idx[(0, 0, 0)], font=font)
        q.save(path, optimize=True)
        return path


VIEW_NAMES = ('iso', 'iso_back', 'side', 'side_other', 'top', 'front', 'base', 'wrist')


def standard_views(scene, parts, M, d, out_dir, prefix, title):
    """iso, iso_back, side, side_other, top, front, base and wrist close-ups (shot_exo472's
    directions), framing the posed module origins and plate centres."""
    import os
    mods = d['modules']
    origin = {}
    for k, m in enumerate(mods):                       # module k's frame rides body k (its stator side)
        origin[m['label']] = (k, (m['R'], m['t']))
    pts, mod_pts = [], {}
    for lab, (b, F) in origin.items():
        R, t = F
        z = [R[0][2], R[1][2], R[2][2]]
        o = _apply(M[b], t)
        pl_c = _apply(M[b], G.v_add(t, z, -28.5))
        pts += [o, pl_c]
        mod_pts[lab] = (o, pl_c)
    labels = [m['label'] for m in mods]
    for p in parts:
        if p.kind in ('end_link', 'tool_box'):
            bb = G.motion(p.shape, M[p.body]).bounding_box()
            pts += [[bb.min.X, bb.min.Y, bb.min.Z], [bb.max.X, bb.max.Y, bb.max.Z]]
    out = []
    views = [('iso', (1.0, 1.0, 0.7)), ('iso_back', (-1.0, -1.0, 0.7)), ('side', (0.0, 1.0, 0.0)),
             ('side_other', (0.0, -1.0, 0.0)), ('top', (0.0, 0.0, 1.0)), ('front', (1.0, 0.0, 0.0))]
    def cap(view):
        return list(title) + [('view: %s' % view, None)] if isinstance(title, list) else '%s: %s' % (title, view)
    for nm, dv in views:
        up = (0.0, 1.0, 0.0) if nm == 'top' else (0.0, 0.0, 1.0)
        out.append(scene.shot(os.path.join(out_dir, '%s_%s.png' % (prefix, nm)), dv, pts, 45.0, up=up,
                              title=cap(nm)))
    base = [mod_pts[labels[0]][0]] + list(mod_pts[labels[1]]) if len(labels) > 1 else list(mod_pts[labels[0]])
    out.append(scene.shot(os.path.join(out_dir, '%s_base.png' % prefix), (1.0, 0.8, 0.5), base, 42.0,
                          title=cap('base (%s, %s)' % (labels[0], labels[1] if len(labels) > 1 else ''))))
    wl = labels[-3:]
    wrist = []
    for lab in wl:
        wrist += list(mod_pts[lab])
    for p in parts:
        if p.kind == 'end_link':
            bb = G.motion(p.shape, M[p.body]).bounding_box()
            wrist += [[bb.min.X, bb.min.Y, bb.min.Z], [bb.max.X, bb.max.Y, bb.max.Z]]
    out.append(scene.shot(os.path.join(out_dir, '%s_wrist.png' % prefix), (1.0, 0.9, 0.6), wrist, 42.0,
                          title=cap('wrist end (%s), tool box hidden' % ', '.join(wl)), hide=('tool_box',)))
    return out


def _apply(M, p):
    R, t = M
    return [t[i] + sum(R[i][k] * p[k] for k in range(3)) for i in range(3)]
