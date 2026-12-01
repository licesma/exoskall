"""EXO-614 verification (not part of the package): run scorer-3's shared machinery
(tools/score_arm.py, imported read-only) and checker.common on the same inputs from every stored
dump and compare the outputs for exact equality (floats bit for bit)."""
import copy
import glob
import json
import math
import os
import random
import sys
import time

REPO = '/Users/esteban/repos/exo'
sys.path.insert(0, os.path.join(REPO, 'tools'))
sys.path.insert(0, REPO)
import score_arm as S  # noqa: E402
from checker.common import (collision, flange, geometry2d as g2, joint_ranges, model as cm,  # noqa
                            module as cmod, proxies, ribbon, robot_collision as rc, sampling, stops,
                            transforms as tf, urdf as cu)

FAIL = []
COUNT = {}


TRUE = {}


def same(tag, a, b):
    COUNT[tag] = COUNT.get(tag, 0) + 1
    if a is True or (isinstance(a, list) and a and tag in ('model.pair_hits', 'model.envelope_hits')):
        TRUE[tag] = TRUE.get(tag, 0) + 1
    if a != b:
        FAIL.append(tag)
        if len([f for f in FAIL if f == tag]) <= 3:
            print('DIFF', tag, repr(a)[:300], '|', repr(b)[:300])


def prim_sig(p):
    if p is None:
        return None
    return (p.kind, repr(p.dims), p.R, p.t, p.c, p.r, None if p.ero is None else
            (p.ero.kind, repr(p.ero.dims), p.ero.c, p.ero.r))


def part_sig(pt):
    return (pt.name, pt.body, pt.joint, pt.role, pt.sym_axis, pt.c, pt.r,
            [prim_sig(p) for p in pt.prims])


def dumps():
    out = []
    for p in sorted(glob.glob(REPO + '/scores/gen-v0__criteria-v0/dumps/*.plan.json')):
        out.append(p)
    for p in sorted(glob.glob(REPO + '/scores/gen-v2__criteria-v0__scorer-3/dumps/*.plan.json')):
        out.append(p)
    for p in ['/tmp/exo535/yam_v1_at_v0answer.plan.json',
              '/tmp/exo535/old/gen-v1__criteria-v0__budget3600_provisional/dumps/franka_panda.plan.json',
              '/tmp/exo535/scratch/yam_v2.plan.json']:
        if os.path.isfile(p):
            out.append(p)
    return out


corpus = json.load(open(REPO + '/arms/corpus.json'))
by = dict((e['key'], e) for e in corpus['arms'])
rnd = random.Random(614)
t0 = time.time()
for path in dumps():
    d = json.load(open(path))
    if not (d.get('modules') and d.get('links') is not None):
        print('skip (no geometry)', path)
        continue
    e = by[d['arm']]
    up = os.path.join(REPO, e['urdf'])
    us, uc = S.Urdf(up), cu.Urdf(up)
    tag = '%s:%s' % (d['planner']['adapter'], d['arm'])
    # URDF
    same('urdf.joints', us.joints, uc.joints)
    same('urdf.parent_joint', us.parent_joint, uc.parent_joint)
    same('urdf.links', sorted(us.links), sorted(uc.links))
    for ln in us.links:
        same('urdf.chain', us.chain(ln), uc.chain(ln))
    for _ in range(10):
        q = dict((jn, rnd.uniform(-3, 3)) for jn in us.joints)
        for ln in list(us.links)[:12]:
            same('urdf.link_frame', us.link_frame(ln, q), uc.link_frame(ln, q))
        for jn in e['arm_joints']:
            same('urdf.joint_frame', us.joint_frame(jn, q), uc.joint_frame(jn, q))
    # flange
    same('flange.link', S.flange_link(us, e), flange.flange_link(uc, e))
    same('flange.source', S.flange_source(us, e), flange.flange_source(uc, e))
    e2 = dict(e)
    e2.pop('flange_link', None)
    same('flange.link.rule', S.flange_link(us, e2), flange.flange_link(uc, e2))
    # model
    ds, dc = copy.deepcopy(d), copy.deepcopy(d)
    ms, mc = S.Model(ds, us, e), cm.Model(dc, uc, e)
    same('model.parts', [part_sig(p) for p in ms.parts], [part_sig(p) for p in mc.parts])
    same('model.exempt', ms.exempt, mc.exempt)
    same('model.exempt_list', ms.exempt_list, mc.exempt_list)
    same('model.notes', ms.notes, mc.notes)
    same('model.axis', ms.axis, mc.axis)
    same('model.frames', ms.frames, mc.frames)
    same('model.body_sphere', ms.body_sphere, mc.body_sphere)
    same('model.p_names', ms.p_names, mc.p_names)
    same('model.attach', [ms.link_module(L) for L in ds['links']],
         [mc.link_module(L) for L in dc['links']])
    same('model.end', (ms.end_attach, None if ms.end_link is None else ms.end_link.get('name')),
         (mc.end_attach, None if mc.end_link is None else mc.end_link.get('name')))
    same('model.link_parts', sorted((L['name'], [p.name for p in ms.link_parts.get(id(L), [])])
                                    for L in ds['links']),
         sorted((L['name'], [p.name for p in mc.link_parts.get(id(L), [])])
                for L in dc['links']))
    # tool direction
    same('flange.tool_direction', S.tool_direction(us, e, ms), flange.tool_direction(uc, e, mc))
    # stops: rule3 rows vs joint_stops
    r3 = S.rule3(ds, ms, us)
    rows = stops.joint_stops(mc, uc)
    for a, b in zip(r3['joints'], rows):
        same('stops.device_free', a['device_free'], b['device_free'])
        same('stops.device_interval', a['device_interval_deg'], b['device_interval_deg'])
        same('stops.engagement', a.get('engagement_mm'), b['engagement_mm'])
        eng = a.get('engagement_mm')
        same('stops.engaged', bool(eng) and eng['radial'] >= S.STOP_ENGAGE_MIN_MM and
             eng['axial'] >= S.STOP_ENGAGE_MIN_MM, b['engaged'])
        same('stops.contacts', a.get('stop_contacts_deg'), b['contacts_deg'])
        same('stops.from', a.get('contacts_measured_from_deg'), b['contacts_measured_from_deg'])
        same('stops.carrier', a['carrier'], b['carrier'])
        same('stops.limits', (a.get('urdf_lower_deg'), a.get('urdf_upper_deg')),
             (b['urdf_lower_deg'], b['urdf_upper_deg']))
    # df7949b: a planner stop window (gen-v3) picks the branch the contacts are measured from
    dw = copy.deepcopy(d)
    labs = [m_['label'] for m_ in dw['modules']]
    win = {}
    for k_, (lab_, jn_) in enumerate(zip(labs, e['arm_joints'])):
        jj = us.joints[jn_]
        if jj['lower'] is None:
            continue
        lo_, hi_ = math.degrees(jj['lower']), math.degrees(jj['upper'])
        win[lab_] = [[lo_ + 20.0, hi_], [lo_ - 5.0, hi_], [hi_ - 30.0, hi_], [lo_, lo_ + 1.0]][k_ % 4]
    dw['planner_stop_windows_deg'] = win
    dsw, dcw = copy.deepcopy(dw), copy.deepcopy(dw)
    msw, mcw = S.Model(dsw, us, e), cm.Model(dcw, uc, e)
    for a, b in zip(S.rule3(dsw, msw, us)['joints'], stops.joint_stops(mcw, uc)):
        same('stops.window.interval', a['device_interval_deg'], b['device_interval_deg'])
        same('stops.window.from', a.get('contacts_measured_from_deg'), b['contacts_measured_from_deg'])
        same('stops.window.deg', a.get('planner_window_deg'), b.get('planner_window_deg'))
        same('stops.window.matches', a.get('planner_window_matches'), b.get('planner_window_matches'))
    for i in range(ms.n):
        La, sa = S.stop_of(ms, i)
        Lb, sb = stops.stop_of(mc, i)
        same('stops.stop_of', (None if La is None else La['name'], sa),
             (None if Lb is None else Lb['name'], sb))
        if sa:
            for ref in (-170.0, -30.0, 0.0, 45.0, 120.0):
                for s in (1, -1):
                    same('stops.stop_contacts',
                         S.stop_contacts(sa['centre_deg'], sa['half_deg'], s, S.DOC_MODULE[
                             'joint_stop'], ref),
                         stops.stop_contacts(sb['centre_deg'], sb['half_deg'], s,
                                             cmod.DOC_MODULE['joint_stop'], ref))
    # joint ranges
    for jn in e['arm_joints']:
        j = us.joints[jn]
        same('ranges.class', S.urdf_class(j), joint_ranges.urdf_class(uc.joints[jn]))
        same('ranges.sweep', S.sweep_interval(j), joint_ranges.sweep_interval(uc.joints[jn]))
    for a, jn in zip(r3['joints'], e['arm_joints']):
        dev = None if a['device_free'] else a.get('device_interval_deg')
        if dev:
            same('ranges.sweep_dev', S.sweep_interval(us.joints[jn], dev),
                 joint_ranges.sweep_interval(uc.joints[jn], dev))
    # kinematics and collisions at random shapes
    ws = S.Workspace(ms, us, e, r3)
    hint = []
    for k in range(8):
        qd = [rnd.uniform(-170, 170) for _ in range(ms.n)]
        q = [math.radians(v) for v in qd]
        Ts, Tc = ms.body_T(q), mc.body_T(q)
        same('model.body_T', Ts, Tc)
        for bi in range(ms.n + 1):
            for bj in range(bi + 1, ms.n + 1):
                hs = [(a.name, b.name, a.prims.index(h[0]), b.prims.index(h[1]))
                      for a, b, h in ms.pair_hits(bi, bj, Ts)]
                hc = [(a.name, b.name, a.prims.index(h[0]), b.prims.index(h[1]))
                      for a, b, h in mc.pair_hits(bi, bj, Tc)]
                same('model.pair_hits', hs, hc)
        same('model.collides', ws.collides(qd), cm.collides(mc, qd, hint=hint))
        same('model.collides.adj', ws.collides(qd, skip_adjacent=True),
             cm.collides(mc, qd, skip_adjacent=True))
        # a probe cylinder near a random part
        pt = ms.parts[rnd.randrange(len(ms.parts))]
        c = tf.add(pt.c, (rnd.uniform(-20, 20), rnd.uniform(-20, 20), rnd.uniform(-20, 20)))
        R = tf.rod(tf.unit((rnd.uniform(-1, 1), rnd.uniform(-1, 1), 1.0)), rnd.uniform(0, 3))
        es = S.Prim('cyl', (rnd.uniform(1, 15), 0.0, rnd.uniform(1, 40)), R, c, erode=False)
        ec = collision.Prim('cyl', es.dims, R, c, erode=False)
        same('model.envelope_hits', S.envelope_hits(ms, es, Ts[0], set(), Ts),
             cm.envelope_hits(mc, ec, Tc[0], set(), Tc))
    # ribbons, outlines, polygons
    for Ls, Lc in zip(ds['links'], dc['links']):
        if Ls['status'] != 'planned':
            continue
        ia = ms.link_module(Ls)[0]
        FA = ms.frames[ia] if ia is not None else ms.frames[0]
        same('ribbon.transported', S.transported(Ls), ribbon.transported(Lc))
        same('ribbon.bore_skip', S.bore_skip(Ls, FA), ribbon.bore_skip(Lc, FA))
        same('ribbon.pieces', S.ribbon_pieces(Ls), ribbon.ribbon_pieces(Lc))
        same('ribbon.walk', S.section_walk(Ls, 5.0), ribbon.section_walk(Lc, 5.0))
        same('ribbon.centre', S.centre_samples(Ls, 1.0), ribbon.centre_samples(Lc, 1.0))
        for sg in Ls['centre_line']:
            same('ribbon.tangent', (S.seg_tangent(sg, 0), S.seg_tangent(sg, 1)),
                 (ribbon.seg_tangent(sg, 0), ribbon.seg_tangent(sg, 1)))
            if sg['type'] == 'arc':
                same('ribbon.arc_info', S.arc_info(sg), ribbon.arc_info(sg))
        # a synthetic roll on every straight (no stored dump has one)
        Lr = copy.deepcopy(Ls)
        for sg in Lr['centre_line']:
            if sg['type'] == 'line':
                sg['roll_rad'] = [0.1, 0.1 + rnd.uniform(-1.0, 1.0)]
        same('ribbon.roll.transported', S.transported(Lr), ribbon.transported(Lr))
        same('ribbon.roll.pieces', S.ribbon_pieces(Lr, 3.0), ribbon.ribbon_pieces(Lr, 3.0))
        same('ribbon.roll.walk', S.section_walk(Lr, 2.0), ribbon.section_walk(Lr, 2.0))
        polys = [Ls['plate']['outline_xy']]
        if Ls['pad'].get('outline_xy'):
            polys.append(Ls['pad']['outline_xy'])
        for poly, segs in zip(polys, [Ls['plate'].get('outline'), Ls['pad'].get('outline')]):
            pp = [tuple(p) for p in poly]
            same('g2.area', S.poly_area(pp), g2.poly_area(pp))
            simp_s, simp_c = S.simplify_ring(pp, 0.05), g2.simplify_ring(pp, 0.05)
            same('g2.simplify', simp_s, simp_c)
            same('g2.ccw', S.ensure_ccw(simp_s), g2.ensure_ccw(simp_c))
            same('g2.convex_pieces', S.convex_pieces(S.ensure_ccw(simp_s)),
                 g2.convex_pieces(g2.ensure_ccw(simp_c)))
            xs = [p[0] for p in pp]
            ys = [p[1] for p in pp]
            for _ in range(40):
                p = (rnd.uniform(min(xs) - 5, max(xs) + 5), rnd.uniform(min(ys) - 5, max(ys) + 5))
                same('g2.pip', S.point_in_poly(p, pp), g2.point_in_poly(p, pp))
                same('g2.bdist', S.poly_boundary_dist(p, pp), g2.poly_boundary_dist(p, pp))
                same('g2.odist', S.outline_dist(p, segs, pp), g2.outline_dist(p, segs, pp))
                same('g2.rect', S.rect_dist(p, -10, 10, -9.5, 24.5),
                     g2.rect_dist(p, -10, 10, -9.5, 24.5))
                a = rnd.uniform(0, 2 * math.pi)
                cc = rnd.uniform(-30, 30)
                same('g2.clip', S.clip_halfplane(simp_s, math.cos(a), math.sin(a), cc),
                     g2.clip_halfplane(simp_c, math.cos(a), math.sin(a), cc))
        # shared material (rule 1's connection, rule 2's legacy end mount)
        ia2, ib2 = ms.link_module(Ls)
        if ia2 is not None and ib2 is not None:
            pad, rib, plate = S.link_material(Ls, ms, ia2, ib2)
            for A, B in ((pad, rib), (rib, plate), (pad, plate)):
                same('collision.share_material', S._share_material(A, B),
                     collision.share_material(A, B, S.CONNECT_OVERLAP_MM))
        # proxies
        if ia is not None:
            ib = ms.link_module(Ls)[1]
            if ib is not None:
                P = Ls['plate']
                PR = tuple(tuple(float(v) for v in r) for r in P['R'])
                PO = tuple(float(v) for v in P['origin'])
                for fz in (P['z'][0], P['z'][1]):
                    same('proxies.face_point', S.face_point(ms.frames[ib], PR, PO, (3.0, -4.0), fz),
                         proxies.face_point(mc.frames[ib], PR, PO, (3.0, -4.0), fz))
                    same('model.opening_quad', ms.opening_quad(ms.frames[ib], PR, PO, fz),
                         mc.opening_quad(mc.frames[ib], PR, PO, fz))
    # module record
    same('module.dims', S.check_module_dims(d['module']), cmod.module_differences(d['module']))
    m2 = copy.deepcopy(d['module'])
    m2['joint_stop']['lo_deg'] -= 5
    m2['inserts']['angles_deg'] = [0.0, 180.0]
    del m2['fused_top']['disk_r']
    same('module.dims.mutated', S.check_module_dims(m2), cmod.module_differences(m2))
    # robot collision (URDF primitives)
    rs, rcm = S.RobotModel(us, e), rc.RobotModel(uc, e)
    same('robot.usable', (rs.usable, rs.why), (rcm.usable, rcm.why))
    if rs.usable:
        for _ in range(30):
            qd = [rnd.uniform(-170, 170) for _ in e['arm_joints']]
            same('robot.collides', rs.collides(qd), rcm.collides(qd))
    print('%-30s ok so far: %d differing checks, %.0f s' % (tag, len(FAIL), time.time() - t0),
          flush=True)

# primitives on random pairs
for _ in range(3000):
    def rprim(mod):
        k = rnd.choice(['box', 'cyl', 'prism', 'sphere', 'hull'])
        R = tf.rod(tf.unit((rnd.uniform(-1, 1), rnd.uniform(-1, 1), rnd.uniform(-1, 1) + 1e-3)),
                   rnd.uniform(0, 3))
        t = (rnd.uniform(-8, 8), rnd.uniform(-8, 8), rnd.uniform(-8, 8))
        if k == 'box':
            d_ = (rnd.uniform(0.02, 6), rnd.uniform(0.02, 6), rnd.uniform(0.02, 6))
        elif k == 'cyl':
            z0 = rnd.uniform(-5, 0)
            d_ = (rnd.uniform(0.02, 5), z0, z0 + rnd.uniform(0.02, 8))
        elif k == 'prism':
            n = rnd.randint(3, 8)
            ang = sorted(rnd.uniform(0, 2 * math.pi) for _ in range(n))
            rr = rnd.uniform(0.5, 5)
            poly = [(rr * math.cos(a), rr * math.sin(a)) for a in ang]
            z0 = rnd.uniform(-5, 0)
            d_ = (poly, z0, z0 + rnd.uniform(0.02, 8))
        elif k == 'sphere':
            d_ = (rnd.uniform(0.02, 5),)
        else:
            pts = tuple((rnd.uniform(-4, 4), rnd.uniform(-4, 4), rnd.uniform(-4, 4))
                        for _ in range(rnd.randint(4, 12)))
            d_ = (pts,)
        return mod.Prim(k, d_, R, t)
    st = rnd.getstate()
    a, b = rprim(S), rprim(S)
    rnd.setstate(st)
    a2, b2 = rprim(collision), rprim(collision)
    same('prim.sig', (prim_sig(a), prim_sig(b)), (prim_sig(a2), prim_sig(b2)))
    T1 = (tf.rod((0.0, 0.0, 1.0), rnd.uniform(0, 3)), (rnd.uniform(-2, 2), 0.0, 0.0))
    T2 = (tf.I3, (0.0, rnd.uniform(-2, 2), 0.0))
    same('gjk.overlap', S.prims_overlap(a, T1, b, T2), collision.prims_overlap(a2, T1, b2, T2))
    same('gjk.overlap.raw', S.prims_overlap(a, T1, b, T2, eroded=False),
         collision.prims_overlap(a2, T1, b2, T2, eroded=False))
    if a.kind != 'hull' and b.kind != 'hull':
        same('gjk.depth', S.overlap_depth(a, T1, b, T2), collision.overlap_depth(a2, T1, b2, T2))
    if a.kind == 'prism':
        same('g2.inradius', S.inradius(a.dims[0]), g2.inradius(a2.dims[0]))
        same('offset_convex', S.offset_convex(a.dims[0], 0.3), collision.offset_convex(
            a2.dims[0], 0.3))

# transforms
for _ in range(2000):
    ax = tf.unit((rnd.uniform(-1, 1), rnd.uniform(-1, 1), rnd.uniform(-1, 1) + 1e-3))
    ang = rnd.choice([rnd.uniform(-math.pi, math.pi), math.pi - rnd.uniform(0, 1e-6),
                      rnd.uniform(0, 1e-9)])
    R = S.rod(ax, ang)
    same('tf.rod', R, tf.rod(ax, ang))
    same('tf.rot_log', S.rot_log(R), tf.rot_log(R))
    same('tf.rpy', S.rpy(ang, ang / 2, -ang), tf.rpy(ang, ang / 2, -ang))
    same('tf.frame_along', S.frame_along(ax), tf.frame_along(ax))
    same('tf.wrap180', S.wrap180(ang * 400), tf.wrap180(ang * 400))
    same('tf.mt', S.mt(R), tf.mt(R))
for k in range(0, 60):
    for n in (0, 1, 7, 60, 500, 4000):
        if k <= n:
            same('sampling.wilson', S.wilson(k, n), sampling.wilson(k, n))
for a, b, s in ((-150, 180, 2.0), (-0.5, 0.5, 10.0), (-179.5, 179.5, 10.0), (0, 1e-10, 2.0)):
    same('sampling.grid', S.grid(a, b, s), sampling.grid(a, b, s))
same('ico', S.ico_dirs(), rc.ico_dirs())
# robot meshes (YAM), as rule 3b and rule 4 use them
mdir = '/tmp/exo535_yam_meshes_dl'
if os.path.isdir(mdir):
    e = by['yam']
    up = os.path.join(REPO, e['urdf'])
    t1 = time.time()
    a, b = S.RobotMeshModel(S.Urdf(up), e, mdir), rc.RobotMeshModel(cu.Urdf(up), e, mdir)
    same('mesh.links', (a.links, a.missing, a.usable), (b.links, b.missing, b.usable))
    same('mesh.pieces', dict((k, [prim_sig(p) for p in v]) for k, v in a.pieces.items()),
         dict((k, [prim_sig(p) for p in v]) for k, v in b.pieces.items()))
    same('mesh.baseline', a.baseline, b.baseline)
    for _ in range(40):
        qd = [rnd.uniform(-150, 150) for _ in e['arm_joints']]
        same('mesh.collides', a.collides(qd), b.collides(qd))
    print('meshes %.0f s' % (time.time() - t1))
print('checks:', sum(COUNT.values()), 'kinds:', len(COUNT), 'differing:', len(FAIL))
print(sorted(COUNT.items()))
print('non-trivial (True / non-empty) outcomes:', sorted(TRUE.items()))
print('total %.0f s' % (time.time() - t0))
