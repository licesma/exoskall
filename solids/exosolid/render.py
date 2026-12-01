"""Headless PNG views of the posed parts: the kernel's own tessellation drawn by VTK
(pyvista, off screen), orthographic cameras, parts coloured by kind, feature edges in black.

The camera rule is the one tools/bridge_scripts/shot_exo472.py used for the Fusion
screenshots of EXO-472 (view along -d, framing a set of points with a margin), so the same
views can be put side by side.
"""
import math

import numpy as np

from . import geom as G

LEGEND = [('link', 'links'), ('end_link', 'end link'), ('stator', 'module stator'),
          ('rotor', 'module rotor face'), ('actuator', 'actuator (XL330 box)'),
          ('joint_stop', 'joint stop and link stop'), ('rotor_head', 'screw heads'),
          ('tool_box', 'tool box (reference)')]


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
            dr.text((10, 8), title, fill=idx[(0, 0, 0)], font=font)
        if legend:
            kinds = set(p.kind for p, _m, _c, _o in self.items if p.kind not in hide)
            rows = [(lab, k) for k, lab in LEGEND if k in kinds or (k == 'joint_stop' and 'link' in kinds)]
            if highlight is not None:
                rows.append(('overlap volume', None))
            x0, y0 = size[0] - 230, size[1] - 20 * len(rows) - 10
            dr.rectangle([x0 - 8, y0 - 6, size[0] - 4, size[1] - 4], fill=idx[(255, 255, 255)],
                         outline=idx[(180, 180, 180)])
            for i, (lab, k) in enumerate(rows):
                col = (242, 13, 13) if k is None else tuple(int(255 * c) for c in COLORS[k])
                dr.rectangle([x0, y0 + 20 * i + 3, x0 + 13, y0 + 20 * i + 16], fill=idx[col], outline=idx[(0, 0, 0)])
                dr.text((x0 + 20, y0 + 20 * i), lab, fill=idx[(0, 0, 0)], font=font)
        q.save(path, optimize=True)
        return path


def standard_views(scene, parts, M, d, out_dir, prefix, title):
    """iso, iso_back, side, side_other, top, front, base and wrist close-ups (shot_exo472's
    directions), framing the posed module origins and plate centres."""
    import os
    mods = d['modules']
    origin = {}
    for p in parts:
        if p.kind == 'stator':
            F = p.meta['frame']
            origin[p.meta['joint']] = (p.body, F)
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
    for nm, dv in views:
        up = (0.0, 1.0, 0.0) if nm == 'top' else (0.0, 0.0, 1.0)
        out.append(scene.shot(os.path.join(out_dir, '%s_%s.png' % (prefix, nm)), dv, pts, 45.0, up=up,
                              title='%s: %s' % (title, nm)))
    base = [mod_pts[labels[0]][0]] + list(mod_pts[labels[1]]) if len(labels) > 1 else list(mod_pts[labels[0]])
    out.append(scene.shot(os.path.join(out_dir, '%s_base.png' % prefix), (1.0, 0.8, 0.5), base, 42.0,
                          title='%s: base (%s, %s)' % (title, labels[0], labels[1] if len(labels) > 1 else '')))
    wl = labels[-3:]
    wrist = []
    for lab in wl:
        wrist += list(mod_pts[lab])
    for p in parts:
        if p.kind == 'end_link':
            bb = G.motion(p.shape, M[p.body]).bounding_box()
            wrist += [[bb.min.X, bb.min.Y, bb.min.Z], [bb.max.X, bb.max.Y, bb.max.Z]]
    out.append(scene.shot(os.path.join(out_dir, '%s_wrist.png' % prefix), (1.0, 0.9, 0.6), wrist, 42.0,
                          title='%s: wrist end (%s)' % (title, ', '.join(wl)), hide=('tool_box',)))
    return out


def _apply(M, p):
    R, t = M
    return [t[i] + sum(R[i][k] * p[k] for k in range(3)) for i in range(3)]
