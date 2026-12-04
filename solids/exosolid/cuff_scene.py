"""python -m exosolid.cuff_scene --scene <shared scene dir> --out <dir> [--side 195] [--behind 0]

EXO-1036: the cuff 07 of the hand-made G1 arm hung on the YAM exoskeleton's end link, written as
render-ready posed parts for the shared figure scene of EXO-1029 (one PLY and one STL per part,
millimetres, the robot URDF world, the scene's pose), with an inventory in the scene's schema, a
clash check at that pose against every scene part whose box comes within 2 mm, and preview
renders from the scene's cameras. The scene folder is only read.

The cuff and its interface come from exosolid.cuff (measured on the meshes). The body transform
is the scene's own: its gripper record holds the tool frame at the pose and the tool frame in
the exo_A6 body; the cuff rides exo_A6 (the end link's body, turned by A1 to A6).
"""
import argparse
import json
import math
import os
import time

import numpy as np

from . import clash as CL
from . import cuff as CF
from . import dump as D
from . import geom as G
from . import meshes as MS
from . import parts as P

DUMP = os.path.join(CF.REPO, 'scores', 'gen-v5-cand-c114b62__criteria-v1__checker-1', 'dumps', 'yam.plan.json')
M4 = {'d': 4.0, 'head_d': 7.0, 'head_k': 4.0, 'socket_af': 3.0, 'socket_t': 2.0, 'nut_af': 7.0, 'nut_m': 3.2,
      'length': 35.0, 'standard': 'ISO 4762 M4x35, ISO 4032 M4 nut (nominal sizes)'}


def _hexagon(af):
    return [(af / math.sqrt(3.0) * math.cos(math.radians(30 + 60 * k)),
             af / math.sqrt(3.0) * math.sin(math.radians(30 + 60 * k))) for k in range(6)]


def screw_solid():
    """M4x35 socket head cap screw, local z: head from 0 to k (bearing face at 0), shank to -L."""
    head = G.cut_all(G.cylinder(0.5 * M4['head_d'], 0.0, M4['head_k']),
                     [G.polygon_prism(_hexagon(M4['socket_af']), M4['head_k'] - M4['socket_t'], M4['head_k'] + 1.0)])
    return G.single_solid(G.fuse_all([head, G.cylinder(0.5 * M4['d'], -M4['length'], 0.01)]))


def nut_solid():
    return G.single_solid(G.cut_all(G.polygon_prism(_hexagon(M4['nut_af']), 0.0, M4['nut_m']),
                                    [G.cylinder(0.5 * M4['d'], -1.0, M4['nut_m'] + 1.0)]))


ALONG_PLUS_X = np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])     # local z -> C +x
ALONG_MINUS_X = np.array([[0.0, 0.0, -1.0], [1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])  # local z -> C -x


def fasteners_C(cuff):
    """[(name, solid in C)]: five M4x35 with nuts. The two hanging screws: head in the drawn ear's
    counterbore on the elbow-side prong (C -x), nut in the hand-side pocket; the cuff's own three:
    head on the side its shell shows the O8 counterbore, nut in the other face's hex pocket (both
    pockets 4 deep)."""
    xa, xb = cuff.ear['x_faces'][0], cuff.ear['x_faces'][3]
    holes, head_plus_x = cuff.screw_holes()
    rows = [('hanging', (y, z), False) for y, z in cuff.ear['holes_yz']] + [('shell', (y, z), head_plus_x) for y, z in holes]
    out, scr, nut = [], screw_solid(), nut_solid()
    for k, (what, (y, z), plus) in enumerate(rows, start=1):
        if plus:      # head at +x: bearing face 4 below the +x face, shank toward -x
            Rs, xs, Rn, xn = ALONG_PLUS_X, xb - 4.0, ALONG_MINUS_X, xa + 4.0
        else:
            Rs, xs, Rn, xn = ALONG_MINUS_X, xa + 4.0, ALONG_PLUS_X, xb - 4.0
        out.append(('M4x35 screw %d (%s)' % (k, what), G.place(scr, (Rs, np.array([xs, y, z])))))
        out.append(('M4 nut %d (%s)' % (k, what), G.place(nut, (Rn, np.array([xn, y, z])))))
    return out


def forearm_proxy_C(cuff, l_mm=230.0):
    """Optional: a forearm shape through the cuff (a revolved taper, d 46 at the hand side, the
    opening's inscribed d less 0.4 mm inside the cuff, d 72 at the elbow end), for the reader."""
    from build123d import Axis
    din = cuff.opening['inscribed_d_mm'] - 0.4
    xa, xb = cuff.ear['x_faces'][0], cuff.ear['x_faces'][3]
    rz = [(0.0, xb + 25.0), (23.0, xb + 25.0), (0.5 * din, xb), (0.5 * din, xa), (36.0, xa - l_mm), (0.0, xa - l_mm)]
    s = G.revolved_profile(rz)               # revolved about local z: local z is the forearm axis
    return G.place(s, (ALONG_PLUS_X, np.zeros(3)))


def mesh_of(shape, tol=0.01):
    V, T = MS.tessellate(shape, tol, MS.ANG)
    return V, T


def apply(M, V):
    return V.dot(M[:3, :3].T) + M[:3, 3]


def h4(R, t):
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = R, t
    return M


def manifold(V, T):
    import manifold3d as mf
    m = mf.Mesh64(vert_properties=np.ascontiguousarray(V, float), tri_verts=np.asarray(T, np.uint64), tolerance=MS.MERGE)
    m.merge()
    return mf.Manifold(m)


class _Shim(object):
    """What exosolid.clash.pair reads: parts with name and body, meshes already posed."""

    class Part(object):
        def __init__(self, name):
            self.name, self.body = name, 0

    def __init__(self):
        self.parts, self.m = [], []

    def add(self, name, m):
        self.parts.append(self.Part(name))
        self.m.append(m)
        return len(self.m) - 1

    def posed(self, i, _P):
        return self.m[i]


def hex_rgb(h):
    h = h.lstrip('#')
    return tuple(int(h[i:i + 2], 16) / 255.0 for i in (0, 2, 4))


def load_scene(scene_dir, inv):
    """[(name, pyvista mesh, material class)] of the scene's parts (its posed PLYs, read only)."""
    import pyvista as pv
    out = []
    for p in inv['parts']:
        out.append((p['name'], pv.read(os.path.join(scene_dir, p['ply'])), p.get('material_class', 'link')))
    return out


def render(scene, new, palette, cam, path, close_on=None, close_dist=330.0, scale=0.5, title=None):
    """A preview from the scene's camera (eye, target, up, vertical field of view, image size);
    `close_on`: the same view direction, the eye `close_dist` mm from that point."""
    import pyvista as pv
    w, h = [int(round(v * scale)) for v in cam['image_size_px']]
    pl = pv.Plotter(off_screen=True, window_size=(w, h))
    pl.set_background('white')
    cols = dict((k, hex_rgb(v['hex'])) for k, v in palette['materials'].items())
    for _name, m, mat in scene:
        pl.add_mesh(m, color=cols.get(mat, (0.7, 0.7, 0.7)), smooth_shading=False, specular=0.2)
    for name, m, mat in new:
        c = (0.86, 0.45, 0.15) if mat == 'highlight' else cols.get(mat, (0.7, 0.7, 0.7))
        pl.add_mesh(m, color=c, smooth_shading=False, specular=0.2)
    eye, tgt = np.array(cam['eye'], float), np.array(cam['target'], float)
    if close_on is not None:
        v = (tgt - eye) / np.linalg.norm(tgt - eye)
        tgt = np.asarray(close_on, float)
        eye = tgt - close_dist * v
    pl.camera.position, pl.camera.focal_point, pl.camera.up = eye.tolist(), tgt.tolist(), cam['up']
    pl.camera.view_angle = cam['vertical_fov_deg']
    if title:
        pl.add_text(title, font_size=9, color='black')
    pl.enable_anti_aliasing('ssaa')
    pl.screenshot(path)
    pl.close()
    return path


def main(argv=None):
    ap = argparse.ArgumentParser(prog='python -m exosolid.cuff_scene', description=__doc__.split('\n\n')[0])
    ap.add_argument('--scene', default=os.path.expanduser('~/rss_paper/figwork/shared/yam_c114b62'))
    ap.add_argument('--out', default=os.path.expanduser('~/rss_paper/figwork/cuff'))
    ap.add_argument('--dump', default=DUMP)
    ap.add_argument('--side', type=float, default=195.0, help='deg about the tool axis, in the tool frame')
    ap.add_argument('--behind', type=float, default=0.0, help='cuff mid-plane behind the tool face, mm')
    ap.add_argument('--open-deg', type=float, default=0.0,
                    help='turn the hook this far about its hinge pin (positive opens; the ratchet steps 3 deg)')
    ap.add_argument('--no-render', action='store_true')
    ap.add_argument('--no-forearm', action='store_true', help='leave out the optional forearm shape')
    a = ap.parse_args(argv)
    t0 = time.time()
    d = D.load(a.dump)
    inv_path = os.path.join(a.scene, 'parts_screwheads.json')
    inv = json.load(open(inv_path if os.path.isfile(inv_path) else os.path.join(a.scene, 'parts.json')))
    gm = inv['gripper_mount']
    W_T = np.array(gm['world_from_exo_gripper_mm'], float)            # tool frame at the scene's pose
    A6_T = np.array(gm['exo_parent_from_gripper_mm'], float)         # tool frame in the exo_A6 body
    W_A6 = W_T.dot(np.linalg.inv(A6_T))
    RT0, tT0 = CF.frame_T(d)
    M = W_T.dot(np.linalg.inv(h4(RT0, tT0)))                          # world at q = 0 -> world at the pose
    cuff = CF.Cuff('07')
    pl = CF.Placement(side_deg=a.side, behind_face_mm=a.behind)
    W_C = M.dot(h4(*CF.world_from_C(d, cuff, pl)))
    parts = []                                                        # name, kind, material class, V, T (posed)
    ear = CF.ear_solid(d, cuff, [pl])
    V, T = mesh_of(ear)
    parts.append(('cuff lug on end_A6', 'cuff_mount', 'link', apply(M, V), T,
                  'drawn: 01\'s ear (2 prongs 6 mm round a 28 mm slot, 2x O4.5 20.2 apart) on a base on the end '
                  'link\'s cylinder; printed with the end link'))
    for n, lab, Vq, Tq in CF.cuff_pieces_world(d, cuff, pl, a.open_deg):
        parts.append(('cuff 07 %s' % lab, 'cuff', 'link', apply(M, Vq), Tq, 'mesh of 07_wrist_clamp_v12 body %r' % n))
    for name, s in fasteners_C(cuff):
        V, T = mesh_of(s)
        parts.append(('cuff %s' % name, 'cuff_fastener', 'fastener', apply(W_C, V), T, M4['standard']))
    parts = [x + ('',) for x in parts]
    if not a.no_forearm:
        V, T = mesh_of(forearm_proxy_C(cuff), 0.05)
        parts.append(('operator forearm (optional)', 'operator_proxy', 'skin', apply(W_C, V), T,
                      'a forearm shape through the cuff for the reader: d %.1f in the cuff, 46 at the hand side, 72 '
                      'at the elbow end, 230 mm toward the elbow; not a measured arm' % (cuff.opening['inscribed_d_mm'] - 0.4),
                      'optional_forearm'))
    # cross-check: the end link built here, moved to the pose, against the scene's own end_A6
    E = P.build_end_link(d, d['end_link'])
    Ve, _Te = mesh_of(E.shape, 0.05)
    Ve = apply(M, Ve)
    scene_end = [p for p in inv['parts'] if p['name'] == 'end_A6'][0]
    end_off = float(np.abs(np.array([Ve.min(0), Ve.max(0)]) - np.array(scene_end['bbox_mm'])).max())
    # the clash check at the pose: every new part against every scene part whose box comes near
    lo = np.min([p[3].min(0) for p in parts], axis=0) - 2.0
    hi = np.max([p[3].max(0) for p in parts], axis=0) + 2.0
    sh = _Shim()
    new_idx = [sh.add(p[0], manifold(p[3], p[4])) for p in parts]
    import trimesh
    near = []
    for p in inv['parts']:
        b = np.array(p['bbox_mm'])
        if np.all(b[1] >= lo) and np.all(b[0] <= hi):
            m = trimesh.load(os.path.join(os.path.dirname(inv_path), p['stl']))
            near.append(sh.add(p['name'], manifold(np.asarray(m.vertices), np.asarray(m.faces))))
    fused = sh.m[new_idx[0]] ^ [sh.m[j] for j in near if sh.parts[j].name == 'end_A6'][0]
    entries = {frozenset(('cuff lug on end_A6', 'end_A6')): {
        'a': 'cuff lug on end_A6', 'b': 'end_A6', 'zones': [], 'allowance_mm3': fused.volume(), 'tolerance_mm3': 0.01,
        'class': 'intended', 'rule': 'printed as one with the end link: the lug root reaches %.1f mm into it' % CF.FUSE_MM}}
    rows, n_pairs = [], 0
    pairs = [(i, j) for k, i in enumerate(new_idx) for j in new_idx[k + 1:]] + [(i, j) for i in new_idx for j in near]
    for i, j in pairs:
        bi, bj = sh.m[i].bounding_box(), sh.m[j].bounding_box()
        n_pairs += 1
        if any(bi[k] > bj[k + 3] or bj[k] > bi[k + 3] for k in range(3)):
            continue
        r = CL.pair(sh.parts, sh, [None], i, j, entries.get(frozenset((sh.parts[i].name, sh.parts[j].name))), None)
        if r is not None and r['volume_mm3'] >= CL.REPORT_MM3:
            rows.append(r)
    own = [r for r in rows if r['a'].startswith('cuff 07 ') and r['b'].startswith('cuff 07 ')]
    for r in own:
        r['note'] = 'the cuff model\'s own bodies overlap so in the exported Fusion assembly (inside the cuff)'
    clashes = [r for r in rows if r['class'].startswith('CLASH') and r not in own]
    gaps = {}
    for j in near:
        nm = sh.parts[j].name
        if nm in ('end_A6', 'gripper', 'A6 stator', 'link_A56', 'A5 stator'):
            gaps[nm] = min(float(sh.m[i].min_gap(sh.m[j], 20.0)) for i in new_idx)
    # ---- write ----
    os.makedirs(os.path.join(a.out, 'parts'), exist_ok=True)
    os.makedirs(os.path.join(a.out, 'parts_stl'), exist_ok=True)
    for sub in ('parts', 'parts_stl', 'optional_forearm/parts', 'optional_forearm/parts_stl'):
        q = os.path.join(a.out, sub)
        for f in (os.listdir(q) if os.path.isdir(q) else []):
            if f.endswith(('.ply', '.stl')):
                os.remove(os.path.join(q, f))
    rows_inv = []
    for k, (name, kind, mat, V, T, src, sub) in enumerate(parts):
        safe = ''.join(ch if ch.isalnum() else '_' for ch in name).strip('_')
        while '__' in safe:
            safe = safe.replace('__', '_')
        tm = trimesh.Trimesh(V, T, process=False)
        pre = sub + '/' if sub else ''
        os.makedirs(os.path.join(a.out, pre + 'parts'), exist_ok=True)
        os.makedirs(os.path.join(a.out, pre + 'parts_stl'), exist_ok=True)
        ply, stl = pre + 'parts/%03d_%s.ply' % (k, safe), pre + 'parts_stl/%03d_%s.stl' % (k, safe)
        tm.export(os.path.join(a.out, ply))
        tm.export(os.path.join(a.out, stl))
        rows_inv.append({'name': name, 'kind': kind, 'joint': 'A6', 'material_class': mat, 'rides': 'exo_A6',
                         'ply': ply, 'stl': stl, 'triangles': int(len(T)), 'bbox_mm': [V.min(0).tolist(), V.max(0).tolist()],
                         'mesh_closed': str(sh.m[new_idx[k]].status()).endswith('NoError'), 'source': src,
                         'optional': bool(sub)})
    dist = CF.cuff_centre_distances(cuff, pl)
    pitch, engaged = cuff.ratchet_pitch()
    opening = {'open_deg': a.open_deg, 'hinge_yz_in_C_mm': list(cuff.hinge_yz()), 'ratchet_pitch_deg': pitch,
               'hook_lock_overlap_as_drawn_mm3': engaged,
               'is_ratchet_position': bool(pitch and abs(a.open_deg / pitch - round(a.open_deg / pitch)) < 1e-6),
               'moves': 'the hook turns about its hinge pin; the shells carry the hanging holes and stay; the lock, '
                        'button and spring sit in the shells and stay (the pawl meets the hook as drawn at every '
                        'ratchet position); the hinge screw is the pin',
               'opening': cuff.opening_at(a.open_deg) if a.open_deg else cuff.opening}
    rec = {'units': 'mm', 'frame': inv.get('frame', 'robot URDF world'), 'pose_deg': inv.get('pose_deg'),
           'scene_inventory': inv_path, 'dump': D.dump_ref(d['_path']), 'dump_sha256': CF.sha256(a.dump),
           'placement': dict(pl.as_dict(), hole_r_used_mm=CF.least_hole_r(cuff) if pl.hole_r_mm is None else pl.hole_r_mm,
                             side_frame='tool frame T (the gripper frame: +x across the jaws, +y down at q = 0, +z out '
                                        'of the face); side 180 is world +y at the scene pose'),
           'distance_tool_face_to_cuff_centre': dist, 'cuff_opening': opening,
           'alternative_01_on_adapter': CF.adapter_01_distance(cuff),
           'world_from_exo_A6_mm': W_A6.tolist(), 'world_from_tool_mm': W_T.tolist(),
           'world_from_cuff_C_mm': W_C.tolist(),
           'repose': 'new world_from_part = new world_from_exo_A6 x inverse(world_from_exo_A6 here) x this mesh',
           'cuff': cuff.summary(), 'fasteners': M4,
           'check_end_link_bbox_vs_scene_mm': end_off,
           'clash_at_pose': {'tool': 'exosolid.clash.pair (manifold3d), 1 mm3 rule; every pair among the new parts and '
                                     'every new part against each scene part whose box comes within 2 mm (%d scene parts)'
                                     % len(near), 'pairs': n_pairs, 'rows': rows, 'clashes': len(clashes),
                             'cuff_own_overlaps': len(own),
                             'least_gap_mm': gaps},
           'parts': rows_inv, 'seconds': time.time() - t0}
    with open(os.path.join(a.out, 'cuff_parts.json'), 'w') as fh:
        json.dump(rec, fh, indent=1, default=float)
    print('wrote %d parts to %s; tool face to cuff centre %.1f mm (radial %.1f, behind the face %.1f); clashes %d; '
          'end link box vs scene %.2g mm; least gaps %s' % (len(parts), a.out, dist['from_tool_face_centre_mm'],
                                                             dist['radial_from_tool_axis_mm'], dist['behind_tool_face_mm'],
                                                             len(clashes), end_off,
                                                             dict((k, round(v, 2)) for k, v in gaps.items())))
    for r in rows:
        print('  %s x %s: %.3g mm3 %s%s' % (r['a'], r['b'], r['volume_mm3'], r['class'],
                                         ' (%s)' % r['note'] if r.get('note') else ''))
    if not a.no_render:
        import pyvista as pv
        shared = os.path.dirname(os.path.abspath(a.scene))
        pal = json.load(open(os.path.join(shared, 'palette.json')))
        pal['materials'].setdefault('skin', {'hex': '#E0B49A'})
        cams = [('fig1', os.path.join(os.path.dirname(shared), 'fig1', 'camera_fig1.json'), 1.0),
                ('shared', os.path.join(shared, 'camera.json'), 0.5)]
        scene = load_scene(os.path.dirname(inv_path), inv)
        os.makedirs(os.path.join(a.out, 'preview'), exist_ok=True)
        mine = [(r['name'], pv.read(os.path.join(a.out, r['ply'])), r['material_class'], r['optional']) for r in rows_inv]
        base = [(n, m, c) for n, m, c, o in mine if not o]
        arm = [(n, m, c) for n, m, c, o in mine if o]
        hi = [(n, m, 'highlight' if c == 'link' else c) for n, m, c in base]
        centre = W_C[:3, 3]
        for key, cp, sc in cams:
            if not os.path.isfile(cp):
                continue
            cam = json.load(open(cp))
            for tag, new, close in (('palette', base, None), ('palette_close', base, centre), ('orange', hi, None),
                                    ('orange_close', hi, centre), ('forearm', base + arm, None)):
                if tag == 'forearm' and not arm:
                    continue
                render(scene, new, pal, cam, os.path.join(a.out, 'preview', '%s_%s.png' % (key, tag)), close_on=close,
                       scale=sc * (0.6 if close is not None else 1.0))
        print('previews in %s' % os.path.join(a.out, 'preview'))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
