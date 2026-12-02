"""Compare a headless build with the Fusion build of the same plan (EXO-472, YAM gen-v0).

    python -m exosolid.fusionref <dump> --fusion-step <yam arm exo472.step> \
        --screenshots gento_luna/exo/screenshots --out <dir>

* Solid to solid (needs the Fusion STEP, exported read-only through the bridge): module
  placements (Fusion wrappers G<label>_<joint> against the dump's frames, one common
  translation for the document's display offset), and per link (g_link_<ab> against the
  built link_<ab>): volume, bounding box, the two one-sided differences (mesh booleans),
  and the holes and plate faces measured on the FUSION solid with the same code as ours.
* Pictures: every EXO-472 screenshot view re-rendered with the camera rule of
  tools/bridge_scripts/shot_exo472.py (and pose_yam_exo472.py for the joint4 -70 shots), and
  put above / below the Fusion screenshot of the same name.
"""
import argparse
import json
import math
import os
import re

from . import build as B
from . import check as CK
from . import dump as D
from . import geom as G
from . import meshes as MS
from . import parts as P
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut


def _loc_matrix(loc):
    T = loc.wrapped.Transformation()
    R = [[T.Value(i + 1, j + 1) for j in range(3)] for i in range(3)]
    t = [T.Value(i + 1, 4) for i in range(3)]
    return R, t


def _op(cls, a, b):
    op = cls(a.wrapped, b.wrapped)
    op.Build()
    return op.Shape()


def _volume(shape_wrapped):
    from build123d import Shape
    return Shape.cast(shape_wrapped).volume


def load_fusion(step, arm_label=None):
    from build123d import import_step
    root = import_step(step)
    arms = [c for c in root.children if any((k.label or '').startswith('g_link') for k in c.children)]
    if arm_label:
        arms = [c for c in arms if c.label == arm_label]
    arm = arms[0]
    links, wrappers = {}, {}
    for c in arm.children:
        lab = c.label or ''
        if lab.startswith('g_link'):
            links[lab] = c
        m = re.match(r'^G([A-Z]+\d+)_', lab)
        if m:
            wrappers[m.group(1)] = _loc_matrix(c.location)
    module = None
    for c in root.children:
        if c.label and c.label.startswith('sensor_module_2_rotor'):
            module = c
    return root, arm, links, wrappers, module


def compare_solids(d, parts, links, wrappers):
    mods = d['modules']
    fl = sorted(wrappers, key=lambda s: int(re.sub(r'\D', '', s)))
    if len(fl) != len(mods):
        raise ValueError('%d Fusion wrappers, %d plan modules' % (len(fl), len(mods)))
    lab_of = dict(zip(fl, [m['label'] for m in mods]))
    off = G.v_sub(wrappers[fl[0]][1], mods[0]['t'])
    rows = []
    for fw, m in zip(fl, mods):
        Rf, tf = wrappers[fw]
        rows.append({'fusion': fw, 'plan': m['label'],
                     'R_max_diff': max(abs(Rf[i][j] - m['R'][i][j]) for i in range(3) for j in range(3)),
                     't_diff_mm': G.v_norm(G.v_sub(G.v_sub(tf, off), m['t']))})
    out = {'display_offset_mm': off, 'modules': rows, 'links': {}}
    from build123d import Location
    mine = dict((p.name, p) for p in parts if p.kind == 'link')
    plan_links = dict((L['name'], L) for L in d['links'])
    for fname, fsol in sorted(links.items()):
        dig = re.findall(r'[A-Z]+(\d+)', fname[len('g_link_'):])
        pair = re.match(r'g_link_([A-Z]+)(\d)(\d)$', fname)
        a_lab, b_lab = lab_of['%s%s' % (pair.group(1), pair.group(2))], lab_of['%s%s' % (pair.group(1), pair.group(3))]
        cand = [n for n, L in plan_links.items() if L['a'] == a_lab and L['b'] == b_lab]
        if not cand or cand[0] not in mine:
            out['links'][fname] = {'error': 'no built link %s -> %s' % (a_lab, b_lab)}
            continue
        p = mine[cand[0]]
        fs = fsol.moved(Location(tuple(-v for v in off)))
        sols = list(fs.solids())
        f1 = sols[0] if len(sols) == 1 else fs
        mf_f, st_f, v_f = MS.manifold_of(f1)
        mf_m, st_m, v_m = MS.manifold_of(p.shape)
        mesh_ok = st_f == 'NoError' and st_m == 'NoError'
        bv_mf = _volume(_op(BRepAlgoAPI_Cut, p.shape, f1))
        bv_fm = _volume(_op(BRepAlgoAPI_Cut, f1, p.shape))
        bv_c = _volume(_op(BRepAlgoAPI_Common, p.shape, f1))
        consistent = (abs(bv_mf + bv_c - p.shape.volume) < 1e-3 * p.shape.volume
                      and abs(bv_fm + bv_c - f1.volume) < 1e-3 * f1.volume)
        bf, bm = f1.bounding_box(), p.shape.bounding_box()
        row = {'plan_link': p.name, 'fusion_volume_mm3': f1.volume, 'built_volume_mm3': p.shape.volume,
               'volume_diff_mm3': p.shape.volume - f1.volume,
               'brep_only_in_built_mm3': bv_mf, 'brep_only_in_fusion_mm3': bv_fm, 'brep_common_mm3': bv_c,
               'brep_booleans_consistent': consistent,
               'mesh_only_in_built_mm3': (mf_m - mf_f).volume() if mesh_ok else None,
               'mesh_only_in_fusion_mm3': (mf_f - mf_m).volume() if mesh_ok else None,
               'bbox_max_corner_diff_mm': max(abs(a - b) for a, b in zip(
                   [bf.min.X, bf.min.Y, bf.min.Z, bf.max.X, bf.max.Y, bf.max.Z],
                   [bm.min.X, bm.min.Y, bm.min.Z, bm.max.X, bm.max.Y, bm.max.Z])),
               'fusion_solids': len(sols), 'mesh_status': {'fusion': st_f, 'built': st_m}}
        L = plan_links[p.name]
        fake = P.Part(p.name + ' (fusion)', 'link', f1, p.body, a=p.meta['a'], b=p.meta['b'])
        fake.meta.update(p.meta)
        try:
            row['measured_on_fusion_solid'] = CK.link_measures(d, fake, L)
        except Exception as e:
            row['measured_on_fusion_solid'] = {'error': str(e)}
        out['links'][fname] = row
    return out


# the cameras of tools/bridge_scripts/shot_exo472.py: (name, d, points key, pad, up)
SHOTS = [('arm_iso', (1.0, 1.0, 0.7), 'all', 45, (0, 0, 1)),
         ('arm_iso_back', (-1.0, -1.0, 0.7), 'all', 45, (0, 0, 1)),
         ('arm_side', (0.0, 1.0, 0.0), 'all', 45, (0, 0, 1)),
         ('arm_side_other', (0.0, -1.0, 0.0), 'all', 45, (0, 0, 1)),
         ('arm_top', (0.0, 0.0, 1.0), 'all', 45, (0, 1, 0)),
         ('arm_front', (1.0, 0.0, 0.0), 'all', 45, (0, 0, 1)),
         ('base_joint', (1.0, 0.8, 0.5), 'base', 42, (0, 0, 1)),
         ('base_pad_top', (0.35, -0.25, 1.0), 'pad_top', 34, (0, 1, 0)),
         ('base_joint_under', (0.9, -1.0, -0.35), 'base', 42, (0, 0, 1)),
         ('link_Y23', (0.25, 1.0, 0.45), 'y23', 34, (0, 0, 1)),
         ('link_Y23_Y3_end', (0.6, 1.0, 0.8), 'y3plate', 40, (0, 0, 1)),
         ('link_Y23_Y3_end_under', (-0.5, -0.35, -0.8), 'y3plate_y3', 40, (0, 0, 1)),
         ('link_Y23_Y2_end', (0.5, 1.0, 0.7), 'y2', 40, (0, 0, 1)),
         ('elbow', (-1.0, 0.5, 0.45), 'elbow', 42, (0, 0, 1)),
         ('wrist', (1.0, 0.9, 0.6), 'wrist', 42, (0, 0, 1)),
         ('wrist_back', (-0.6, -1.0, 0.5), 'wrist', 42, (0, 0, 1))]


def point_sets(d):
    Pt, Zt = {}, {}
    for k, m in enumerate(d['modules']):
        Pt[k + 1] = m['t']
        Zt[k + 1] = [m['R'][0][2], m['R'][1][2], m['R'][2][2]]

    def plate(k):
        return G.v_add(Pt[k], Zt[k], -28.5)
    n = len(d['modules'])
    allp = [Pt[k] for k in Pt] + [plate(k) for k in range(2, n + 1)]
    return {'all': allp, 'base': [Pt[1], Pt[2], plate(2)],
            'pad_top': [Pt[1], [Pt[1][0], Pt[1][1] + 9.4, Pt[1][2] + 40]],
            'y23': [Pt[2], plate(3)], 'y3plate': [plate(3)], 'y3plate_y3': [plate(3), Pt[3]],
            'y2': [Pt[2]], 'elbow': [Pt[3], plate(3)],
            'wrist': [Pt[4], Pt[5], Pt[6], plate(5), plate(6)]}


def side_by_side(fusion_png, ours_png, out_png, label_top, label_bottom):
    from PIL import Image, ImageDraw, ImageFont
    a = Image.open(fusion_png).convert('RGB')
    b = Image.open(ours_png).convert('RGB').resize(a.size)
    im = Image.new('RGB', (a.size[0], a.size[1] * 2 + 4), (255, 255, 255))
    im.paste(a, (0, 0))
    im.paste(b, (0, a.size[1] + 4))
    dr = ImageDraw.Draw(im)
    font = ImageFont.load_default(size=18)
    dr.rectangle([0, a.size[1], a.size[0], a.size[1] + 3], fill=(0, 0, 0))
    for y, txt in ((a.size[1] - 28, label_top), (2 * a.size[1] - 24, label_bottom)):
        w = dr.textlength(txt, font=font)
        dr.rectangle([4, y - 2, 12 + w, y + 22], fill=(255, 255, 230))
        dr.text((8, y), txt, fill=(0, 0, 0), font=font)
    im = im.resize((im.size[0] * 3 // 4, im.size[1] * 3 // 4), Image.LANCZOS)
    im.convert('P', palette=Image.ADAPTIVE, colors=256).save(out_png, optimize=True)
    return out_png


def main(argv=None):
    ap = argparse.ArgumentParser(prog='python -m exosolid.fusionref', description=__doc__.split('\n')[0])
    ap.add_argument('dump')
    ap.add_argument('--fusion-step', default=None)
    ap.add_argument('--screenshots', default=None, help='folder with exo472_*.png')
    ap.add_argument('--out', required=True)
    ap.add_argument('--module-step-out', default=None,
                    help='write the Fusion document\'s module (sensor module 2 rotor) here')
    a = ap.parse_args(argv)
    os.makedirs(a.out, exist_ok=True)
    d = D.load(a.dump)
    parts, _missing, _src, inv = B.build_parts(d)
    device, ms, _pkg, _robot = B.device_of(d, parts, inv, a.out, prefix='fusionref')
    rep = {'dump': os.path.relpath(d['_path'], D.REPO)}
    if a.fusion_step:
        root, arm, links, wrappers, module = load_fusion(a.fusion_step)
        rep['fusion_step'] = os.path.basename(a.fusion_step)
        rep['solid_to_solid'] = compare_solids(d, parts, links, wrappers)
        if module is not None and a.module_step_out:
            from build123d import Compound, Location, export_step
            kids = []
            for c in module.children:
                k = c.moved(Location())
                k.label = c.label
                kids.append(k)
            export_step(Compound(children=kids, label=module.label), a.module_step_out)
            rep['module_step_written'] = a.module_step_out
    if a.screenshots:
        from . import render as RD
        M = device.motions({})
        posed = [G.motion(p.shape, M[p.body]) for p in parts]
        scene = RD.Scene(parts, posed, M, P.COLORS)
        pts = point_sets(d)
        made = []
        for nm, dv, key, pad, up in SHOTS:
            fus = os.path.join(a.screenshots, 'exo472_%s.png' % nm)
            ours = os.path.join(a.out, 'ours_%s.png' % nm)
            scene.shot(ours, dv, pts[key], pad, up=up, size=(1600, 620), legend=False,
                       title='headless build123d, %s, %s' % (D.tag(d), nm))
            if os.path.isfile(fus):
                made.append(side_by_side(fus, ours, os.path.join(a.out, 'compare_%s.png' % nm),
                                         'Fusion (EXO-472, 2026-11-30): %s' % nm,
                                         'headless build123d from the gen-v0 dump: %s' % nm))
        # the joint4 -70 shots: whole arm at the arm's box centre (450 mm), and the worst hit (120 mm)
        q = {'A4': -70.0}
        M = device.motions(q)
        Pq = device.placements(q)
        posed = [G.motion(p.shape, M[p.body]) for p in parts]
        scene = RD.Scene(parts, posed, M, P.COLORS)
        bbs = [s.bounding_box() for s in posed]
        lo = [min(b.min.X for b in bbs), min(b.min.Y for b in bbs), min(b.min.Z for b in bbs)]
        hi = [max(b.max.X for b in bbs), max(b.max.Y for b in bbs), max(b.max.Z for b in bbs)]
        i23 = [i for i, p in enumerate(parts) if p.name == 'link_23'][0]
        i45 = [i for i, p in enumerate(parts) if p.name == 'link_45'][0]
        hit = ms.posed(i23, Pq[parts[i23].body]) ^ ms.posed(i45, Pq[parts[i45].body])
        hb = hit.bounding_box()
        hc = [0.5 * (hb[i] + hb[i + 3]) for i in range(3)]
        mesh = hit.to_mesh()
        import numpy as np
        hl = (np.array(mesh.vert_properties)[:, :3], np.array(mesh.tri_verts, dtype=np.int64))
        rep['j4_m70_link_23_x_link_45_mm3'] = hit.volume()
        for nm, dv, tgt, ext in (('collision_j4_m70_arm', (1.0, 1.0, 0.7), [0.5 * (lo[i] + hi[i]) for i in range(3)], 450.0),
                                 ('collision_j4_m70_hit', (1.0, 0.6, 0.5), hc, 120.0)):
            ours = os.path.join(a.out, 'ours_%s.png' % nm)
            scene.shot_at(ours, dv, tgt, ext, size=(1600, 620), legend=True, highlight=hl,
                          title='headless build123d, gen-v0, joint4 -70 deg, link_23 x link_45 %.1f mm3 in red' % hit.volume())
            fus = os.path.join(a.screenshots, 'exo472_%s.png' % nm)
            if os.path.isfile(fus):
                made.append(side_by_side(fus, ours, os.path.join(a.out, 'compare_%s.png' % nm),
                                         'Fusion (EXO-519): %s' % nm, 'headless build123d: %s' % nm))
        rep['pictures'] = [os.path.basename(m) for m in made]
    with open(os.path.join(a.out, 'fusion_compare.json'), 'w') as fh:
        json.dump(B._round(rep), fh, indent=1)
    print(json.dumps(B._round(rep.get('solid_to_solid', {}).get('links', {})), indent=0)[:6000])
    return 0


if __name__ == '__main__':
    import sys
    sys.exit(main())
