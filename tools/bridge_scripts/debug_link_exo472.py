"""EXO-472 debug: build ONE YAM link's body up to its rounds in a scratch component of
`yam arm exo472`, log every edge the EXO-151 predicates pick (and its neighbours), try each
round alone at a few radii, then delete the scratch component. Touches nothing else.

Run: wrapper sets LINK = 'link_Y12'; /usr/bin/python3 tools/fusion_run.py <wrapper> --timeout 600
"""
import importlib
import math
import sys

sys.path.insert(0, '/Users/esteban/repos/exo/fusion_scripts/BuildArm')
import armgen, sweepgen, pairgen, BuildArm, BuildArmGen  # noqa: E401
importlib.reload(armgen); importlib.reload(sweepgen); importlib.reload(pairgen)
importlib.reload(BuildArm); importlib.reload(BuildArmGen)

DOC = 'yam arm exo472'
LINK = globals().get('LINK', 'link_Y12')
KEEP = globals().get('KEEP', False)
SLIDES = {'Y3': -44.30000000015595, 'Y5': 20.0, 'Y6': 28.4013671875}
_log = log


def log(m):   # noqa: F811
    _log(str(m).encode('ascii', 'backslashreplace').decode())


if app.activeDocument is None or app.activeDocument.name != DOC:
    raise RuntimeError('active document %r is not %r' % (app.activeDocument.name, DOC))
design = adsk.fusion.Design.cast(app.activeProduct)
spec = dict(BuildArmGen.YAM_SPEC, solved={'signs': {'Y1': 1}, 'slides': SLIDES, 'why': ''})
joints, by_child = armgen.parse_urdf(spec['urdf'])
origin, _ = armgen.joint_world_pose(spec['origin_at'], joints, by_child)
shift = [origin[i] - spec['offset'][i] for i in range(3)]
links = sweepgen.spec_links(spec)
order = [j['label'] for j in sweepgen.spec_joints(spec)]
_s, _l, table = sweepgen.seed_frames(spec, joints, by_child, shift)
seed, _c, slides, _r = sweepgen.solve_axis_signs(spec, joints, by_child, shift, links, table,
                                                 lambda s: None, order)
JA = [dict(j, y_hint=table[j['label']]['y_hint'], axis_sign=1) for j in spec['derived']]
for j in JA:
    _t, ax = armgen.joint_world_pose(j['name'], joints, by_child)
    z = [seed[j['label']][0][i][2] for i in range(3)]
    j['axis_sign'] = 1 if armgen.dot(z, ax) > 0 else -1
stops = sweepgen.joint_stops(spec, joints, links, dict((j['label'], j['axis_sign']) for j in JA))
frames, spins = sweepgen.solve_spins(seed, links, stops=stops)
L = [x for x in links if x[0] == LINK][0]
name, a, b, pad_r, width = L
RA, tA = frames[a]
RB, tB = frames[b]
R_ab, t_ab = armgen.relative_frame(RA, tA, RB, tB)
route = sweepgen.sweep_route(R_ab, t_ab, pad_r, width, **dict(stops.get(a, {})))
arm = BuildArmGen.Arm(RA, [v * 1000.0 for v in tA], route['u'], route['w'])
log('%s: general %s, s_near %s s_far %s y_end %.3f, tongue_end %s, path %s'
    % (name, route.get('general'), route.get('s_near'), route.get('s_far'), route['y_end'],
       route['tongue_end'], [(sg[0],) + tuple(tuple(round(v, 3) for v in p) for p in sg[1:3])
                             for sg in route['path']]))
log('radii: %s' % sweepgen.elbow_radii(route))

root = design.rootComponent
occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
occ.component.name = 'exo472 debug ' + name
comp = occ.component
try:
    g = armgen
    NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
    JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
    FA = arm.F
    FS = FA.child(route.get('R_t') or route['R_b'], t_ab)
    body = BuildArmGen.build_ribbon(comp, arm, route, name)
    body = BuildArmGen._rotor_adds(comp, body, FA, pad_r, route.get('pad_outline'),
                                   route['stop_angle'], route['stop_half'],
                                   route.get('stop_h', g.STOP_H), name)
    sk = BuildArm.PlaneSketch(comp, name + ' landing plate',
                              FS.point([0, 0, g.STATOR_UNDERSIDE_Z - g.PAD_T / 2.0]),
                              FS.vector([1, 0, 0]), FS.vector([0, 1, 0]))
    sk.loop(route['flange'])
    body = BuildArmGen._merge(comp, body, sk.extrude(1, g.PAD_T, NEW), JOIN, 'landing plate', name)
    log('body before rounds: %d faces, %d edges, volume %.1f' % (body.faces.count, body.edges.count,
                                                                  body.volume * 1000))
    sets, rows = BuildArmGen.elbow_edges(body, arm, route)
    for where, c, Ln, s, w, z in rows:
        log('  %-7s %-7s %.3f mm at (s %.3f, w %.3f, z %.3f)' % (where, c, Ln, s, w, z))
    for where, idx in sets.items():
        for i in idx:
            e = body.edges.item(i)
            p0 = arm.swz(e.startVertex.geometry) if e.startVertex else None
            p1 = arm.swz(e.endVertex.geometry) if e.endVertex else None
            log('  %s edge %d: %s, length %.3f, from %s to %s; faces %s'
                % (where, i, e.geometry.objectType.split('::')[-1], e.length * 10,
                   p0 and tuple(round(v, 3) for v in p0), p1 and tuple(round(v, 3) for v in p1),
                   [e.faces.item(k).geometry.objectType.split('::')[-1] for k in range(e.faces.count)]))
        for r in (10.0, 5.0, 3.0, 1.0, 0.5, 0.1):
            if not idx:
                break
            f = BuildArmGen._fillet(comp, idx, r)
            log('  %s set alone at r %.2f: %s' % (where, r, 'OK' if f is not None else 'refused'))
            if f is not None:
                try:
                    f.deleteMe()
                except RuntimeError as e:   # direct design: a fillet cannot always be undone
                    log('  (could not delete the probe fillet: %s; stopping the probes)' % e)
                    idx = []
                break
        # each edge alone
        for i in idx:
            for r in (10.0, 3.0, 1.0):
                f = BuildArmGen._fillet(comp, [i], r)
                if f is not None:
                    try:
                        f.deleteMe()
                    except RuntimeError:
                        pass
                    log('    edge %d alone: OK at r %.1f' % (i, r))
                    break
            else:
                log('    edge %d alone: refused down to r 1.0' % i)
finally:
    if not KEEP:
        occ.deleteMe()
        log('scratch component deleted')
