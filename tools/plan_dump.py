"""EXO-535: run ONE planner version on ONE arm and write its plan as neutral JSON.

This file is the ADAPTER between a planner version and the scorer (`tools/score_arm.py`).
Everything that knows how a given planner is called, and how it stores a route, lives here;
the scorer reads only the JSON this writes, the URDF and the corpus entry. A later planner
version needs a new `Adapter` subclass (or a few changed lines), not a new scorer.

    python3 -I tools/plan_dump.py --planner-root /tmp/exo535/gen-v0 --planner-tag gen-v0 \
        --corpus arms/corpus.json --arm yam --out /tmp/yam.plan.json [--budget 2700]

The planner root must be an EXPORT of a tag (`git archive <tag> | tar -x -C <dir>`), never a
working tree another agent may be editing. The URDF is read from the repository the corpus
names (data only; nothing in it is executed).

THE SPEC RULE (one rule for every arm, no per-arm tuning). From the corpus entry:
  * modules: one per arm joint, in the corpus order, labels A1..An, all `derived` (the planner
    solves axis signs and slides; nothing is seeded from a measured pose), origin at the first
    arm joint, no display offset;
  * links: one per consecutive pair, width `sweepgen.RIBBON_W_DERIVED` (52), rotor pad
    `armgen.ROTOR_PAD_R` (26): the same defaults gen-v0's own YAM_SPEC uses;
  * limited: every joint whose URDF <limit> has lower and upper (continuous joints are not);
  * no wrist side rule, no end link (gen-v0 has an end link only for G1's right arm), no
    precomputed solve: the planner enumerates its free axis signs itself.

THE SEED RULE (EXO-524). gen-v0's `sweepgen.first_hint` seeds the first module's +Y on world
+Z when the arm leaves the first joint along its own axis, and `armgen.module_frame` then
raises when that axis IS world Z. Where (and only where) that would raise, the adapter seeds
world +X instead (world +Y if +X is also within the same 0.1 threshold of the axis). The dump
records that the UNMODIFIED planner would have crashed there, and the scorer fails rule 1 for
it by name; the plan made with the seed is still scored so the other rules have numbers.

THE TIME BUDGET. The planner tries 2^n axis-sign combinations (n = the signs its rule leaves
free). They are run one at a time through the planner's own `only` / `scores` hooks
(`tools/luna_solve.py` does the same), in the planner's order k = 0, 1, ...; a new combination
is started only while the CPU time used so far plus the slowest combination's CPU time stays
inside `--budget` seconds. CPU time of this process, not wall clock, so the verdict does not
depend on what else the machine is running; both are recorded. The best key over the combinations tried is the planner's own rule
(`axis_sign_key`), so with every combination tried the plan is exactly what
`solve_axis_signs` returns. A dump with fewer than 2^n tried is status `partial` and the
scorer fails rule 1 for it ("budget"). After every combination that improves the best key the
dump is rewritten, so a run killed from outside still leaves the best plan found so far.

Units: mm and degrees unless a key says _rad or _m. Frames: `world` is the URDF root frame
at q = 0 (the planner's own shift is added back). Module frame: origin = rotor face centre,
z = rotation axis out of the rotor face, +Y = the actuator connector side
(.knuth/docs/exo-joint.md).
"""
import argparse
import hashlib
import json
import math
import os
import sys
import time
import traceback

FORMAT = 'exo-plan-dump/1'
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..'))


# ---------------- small helpers (no planner code) ----------------

def _mv(R, v):
    return [R[i][0] * v[0] + R[i][1] * v[1] + R[i][2] * v[2] for i in range(3)]


def _mm(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _f(x):
    """JSON-safe float list / nested structure."""
    if isinstance(x, (list, tuple)):
        return [_f(v) for v in x]
    if isinstance(x, float):
        return float(repr(x)) if math.isfinite(x) else None
    return x


def _sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as fh:
        h.update(fh.read())
    return h.hexdigest()


def write_atomic(path, obj):
    tmp = path + '.tmp'
    with open(tmp, 'w') as fh:
        json.dump(obj, fh, indent=1, sort_keys=True)
    os.replace(tmp, path)


def load_entry(corpus_path, key):
    with open(corpus_path) as fh:
        corpus = json.load(fh)
    for a in corpus['arms']:
        if a['key'] == key:
            return a
    raise SystemExit('arm %r is not in %s' % (key, corpus_path))


# ---------------- the gen-v0 adapter ----------------

class GenV0Adapter(object):
    """Planner at tag gen-v0 (commit 210c84b): `fusion_scripts/BuildArm/{armgen,sweepgen,
    pairgen}.py`, called the way `BuildArmGen.build_arm` calls them up to the Fusion document."""

    name = 'gen-v0'

    def __init__(self, root):
        self.root = os.path.abspath(root)
        sys.path.insert(0, os.path.join(self.root, 'tools', '_adsk_stub'))
        sys.path.insert(0, os.path.join(self.root, 'fusion_scripts', 'BuildArm'))
        import armgen
        import sweepgen
        self.g, self.s = armgen, sweepgen
        for mod in (armgen, sweepgen):
            if not os.path.abspath(mod.__file__).startswith(self.root):
                raise SystemExit('planner module %s did not load from %s' % (mod.__file__, root))
        self.seed_events = []
        self._install_seed_rule()

    # -- the seed rule (see the module docstring) --
    def _install_seed_rule(self):
        s, g = self.s, self.g
        orig = s.first_hint
        self._orig_hint = orig
        events = self.seed_events

        def hint(spec, label, name, joints, by_child):
            h, why = orig(spec, label, name, joints, by_child)
            _t, ax = g.joint_world_pose(name, joints, by_child)
            if self._would_raise(h, ax):
                for alt in ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]):
                    if not self._would_raise(alt, ax):
                        events.append({'joint': label, 'planner_hint': _f(list(h)),
                                       'used': alt, 'planner_why': why})
                        return alt, why + ' [EXO-535 adapter seed rule: %r]' % (alt,)
            return h, why
        s.first_hint = hint

    @staticmethod
    def _would_raise(hint, axis):
        """armgen.module_frame's own test: the hint's part off the axis under 0.1 of it."""
        n = math.sqrt(sum(v * v for v in hint))
        d = sum(hint[i] * axis[i] for i in range(3))
        yp = [hint[i] - d * axis[i] for i in range(3)]
        return math.sqrt(sum(v * v for v in yp)) < 0.1 * n

    # -- the spec rule --
    def make_spec(self, entry, urdf_path, joints):
        names = list(entry['arm_joints'])
        width = 3 if len(names) >= 10 else 1
        labels = ['A%0*d' % (width, k + 1) for k in range(len(names))]
        derived = [{'label': lab, 'name': n} for lab, n in zip(labels, names)]
        links = [{'a': labels[k], 'b': labels[k + 1],
                  'name': 'link_%s%s' % (labels[k][1:], labels[k + 1][1:]),
                  'width': self.s.RIBBON_W_DERIVED, 'pad_r': self.g.ROTOR_PAD_R}
                 for k in range(len(labels) - 1)]
        limited = tuple(lab for lab, n in zip(labels, names)
                        if joints[n]['lower'] is not None and joints[n]['upper'] is not None)
        return {'key': entry['key'], 'name': 'exo535_%s' % entry['key'], 'urdf': urdf_path,
                'origin_at': names[0], 'offset': (0.0, 0.0, 0.0), 'fixed': [],
                'derived': derived, 'links': links, 'limited': limited, 'report': None,
                'solved': None}

    def module_dims(self):
        g, s = self.g, self.s
        return {
            'stator_r': g.MODULE_R, 'stator_z': [g.STATOR_UNDERSIDE_Z, g.MODULE_Z_TOP],
            'module_profile': _f([list(b) for b in g.MODULE_PROFILE]),
            'actuator_box': {'x': list(g.CUTOUT_X), 'y': list(g.CUTOUT_Y), 'z': list(g.ACT_Z)},
            'opening_margin': g.ACT_OPEN_MARGIN,
            'joint_stop': {'lo_deg': g.JOINT_STOP_LO_DEG, 'hi_deg': g.JOINT_STOP_HI_DEG,
                           'r_in': g.JOINT_STOP_R_IN, 'r_out': g.MODULE_R,
                           'z': list(g.JOINT_STOP_Z)},
            'link_stop': {'r_in': g.STOP_R_IN, 'z': [-g.STOP_H, 0.0]},
            'inserts': {'radius': g.INSERT_RADIUS, 'angles_deg': list(g.INSERT_ANGLES),
                        'hole_r': g.HOLE_R},
            'rotor_holes': {'radius': g.ROTOR_HOLE_RADIUS,
                            'angles_deg': list(g.ROTOR_HOLE_ANGLES), 'hole_r': g.HOLE_R,
                            'cbore_r': g.ROTOR_CBORE_R, 'seat_z': g.rotor_head_seat_z(),
                            'bolt_l': g.ROTOR_BOLT_L_DEFAULT},
            'rotor_pad_t': g.ROTOR_PAD_T, 'pad_t': g.PAD_T,
            'plate_z': [g.STATOR_UNDERSIDE_Z - g.PAD_T, g.STATOR_UNDERSIDE_Z],
            'fused_top': {'disk_r': g.TOP_DISK_R, 'disk_z': [g.TOP_SHOULDER_Z, 0.0],
                          'journal_r': g.TOP_JOURNAL_R,
                          'journal_z': [g.TOP_JOINT_Z, g.TOP_SHOULDER_Z]},
            'planner_rules': {'bend_r': s.BEND_R, 'wall_r_min': s.WALL_R_MIN,
                              'land_web': s.LAND_WEB, 'hole_flat_ring': g.HOLE_FLAT_RING,
                              'joint_stop_deg': g.JOINT_STOP_DEG,
                              'max_limited_range_deg': math.degrees(g.MAX_LIMITED_RANGE),
                              'collar_r': s.ELBOW_R_IN},
        }

    # -- the run --
    def run(self, entry, urdf_path, budget, out_path, base_dump):
        g, s = self.g, self.s
        t0 = time.time()
        joints, by_child = g.parse_urdf(urdf_path)
        spec = self.make_spec(entry, urdf_path, joints)
        base_dump['spec'] = {'labels': [j['label'] for j in spec['derived']],
                             'links': [L['name'] for L in spec['links']],
                             'limited': list(spec['limited']),
                             'width': s.RIBBON_W_DERIVED, 'pad_r': g.ROTOR_PAD_R}
        origin, _a = g.joint_world_pose(spec['origin_at'], joints, by_child)
        shift = list(origin)
        links = s.spec_links(spec)
        order = [j['label'] for j in s.spec_joints(spec)]
        # what the UNMODIFIED planner would do with the first seed
        h0, _w = self._orig_hint(spec, order[0], spec['derived'][0]['name'], joints, by_child)
        _t1, ax1 = g.joint_world_pose(spec['derived'][0]['name'], joints, by_child)
        crash_without_seed = None
        if self._would_raise(h0, ax1):
            crash_without_seed = ('sweepgen.first_hint seeds %r for %s, parallel to its axis '
                                  '(%.3f, %.3f, %.3f): armgen.module_frame raises ValueError '
                                  '(EXO-524)' % (list(h0), spec['derived'][0]['name'],
                                                 ax1[0], ax1[1], ax1[2]))
        base_dump['seed'] = {'crash_without_seed': crash_without_seed, 'events': self.seed_events}
        _seed, _labels, table = s.seed_frames(spec, joints, by_child, shift)
        free = sorted(lab for lab, f in table.items() if f['solved'])
        n_combo = 2 ** len(free)
        scores, crashes, slowest, best = [], [], 0.0, None
        c0 = time.process_time()
        solve = {'free_signs': free, 'combos_total': n_combo, 'combos_tried': 0,
                 'budget_s': budget, 'budget_clock': 'process CPU time',
                 'per_combo_s': [], 'per_combo_cpu_s': [], 'crashes': crashes}
        base_dump['solve'] = solve
        stopped_by_budget = False
        for k in range(n_combo):
            el = time.process_time() - c0
            if k > 0 and el + slowest > budget:
                stopped_by_budget = True
                break
            tk = time.time()
            ck = time.process_time()
            sc = []
            try:
                s.solve_axis_signs(spec, joints, by_child, shift, links, table,
                                   lambda line: None, order, only=[k], scores=sc)
            except Exception as e:          # a crash of the planner is a named failure
                crashes.append({'k': k, 'error': '%s: %s' % (type(e).__name__, e),
                                'trace': traceback.format_exc()[-1500:]})
            dt = time.time() - tk
            dc = time.process_time() - ck
            slowest = max(slowest, dc)
            solve['per_combo_s'].append(round(dt, 3))
            solve['per_combo_cpu_s'].append(round(dc, 3))
            solve['combos_tried'] = k + 1
            for r in sc:
                scores.append(r)
                if best is None or tuple(r['key']) < tuple(best['key']):
                    best = r
                    self._write_plan(base_dump, spec, joints, by_child, shift, links, order,
                                     best, scores, 'partial', t0, out_path)
        solve['stopped_by_budget'] = stopped_by_budget
        if best is None:
            base_dump['status'] = 'crash' if crashes else 'no_plan'
            base_dump['failures'] = [{'kind': 'crash', 'message': c['error']} for c in crashes]
            base_dump['time_s'] = time.time() - t0
            write_atomic(out_path, base_dump)
            return base_dump
        status = 'complete' if solve['combos_tried'] == n_combo else 'partial'
        return self._write_plan(base_dump, spec, joints, by_child, shift, links, order, best,
                                scores, status, t0, out_path)

    def _write_plan(self, dump, spec, joints, by_child, shift, links, order, best, scores,
                    status, t0, out_path):
        g, s = self.g, self.s
        failures = []
        try:
            plan = self.build_plan(spec, joints, by_child, shift, links, order, best)
        except Exception as e:
            failures.append({'kind': 'crash', 'where': 'final plan',
                             'message': '%s: %s' % (type(e).__name__, e)})
            plan = None
        solve = dump['solve']
        solve['taken'] = {'k': best['k'], 'key': _f(list(best['key'])), 'combo': best['combo'],
                          'slides': _f(best['slides']), 'ok': best['ok'],
                          'total_centre_line': best['total']}
        solve['scores'] = [{'k': r['k'], 'key': _f(list(r['key'])), 'ok': r['ok'],
                            'why': r['why']} for r in scores]
        for c in solve['crashes']:
            failures.append({'kind': 'crash', 'where': 'axis-sign combination %d' % c['k'],
                             'message': c['error']})
        if dump['seed']['crash_without_seed']:
            failures.append({'kind': 'crash', 'where': 'first module seed',
                             'message': dump['seed']['crash_without_seed']})
        if status == 'partial':
            failures.append({'kind': 'budget', 'message': '%d of %d axis-sign combinations '
                             'tried in %.0f s of CPU (budget %.0f s of CPU; %.0f s wall)'
                             % (solve['combos_tried'], solve['combos_total'],
                                sum(solve.get('per_combo_cpu_s') or solve['per_combo_s']),
                                solve['budget_s'], time.time() - t0)})
        dump['status'] = status if plan is not None else 'crash'
        dump['failures'] = failures
        dump['time_s'] = time.time() - t0
        dump['cpu_s'] = time.process_time()
        if plan is not None:
            dump.update(plan)
            for L in plan['links']:
                if L['status'] == 'refused':
                    failures.append({'kind': 'refusal', 'where': L['name'],
                                     'message': L['reason']})
        write_atomic(out_path, dump)
        return dump

    def build_plan(self, spec, joints, by_child, shift, links, order, best):
        """Exactly `BuildArmGen.build_arm` up to the Fusion document, at the taken signs and
        slides: seed frames, axis signs off the seed, link stops, the spin solve, one
        `sweep_route` per link with its joint's link stop."""
        g, s = self.g, self.s
        seed, _l, table = s.seed_frames(spec, joints, by_child, shift, signs=best['combo'],
                                        slides=best['slides'])
        signs = {}
        for j in s.spec_joints(spec):
            _t, ax = g.joint_world_pose(j['name'], joints, by_child)
            z = [seed[j['label']][0][i][2] for i in range(3)]
            signs[j['label']] = 1 if g.dot(z, ax) > 0 else -1
        stops = s.joint_stops(spec, joints, links, signs)
        frames, spins = s.solve_spins(seed, links, stops=stops)

        def world_R(lab):
            return frames[lab][0]

        def world_t(lab):
            return [(frames[lab][1][i] + shift[i]) * 1000.0 for i in range(3)]

        mods = []
        for j in s.spec_joints(spec):
            lab = j['label']
            jd = joints[j['name']]
            lj = None
            if lab in spec['limited']:
                lj = g.limited_joint(dict(jd, name=j['name']), signs[lab], g.ROTOR_PAD_R)
            mods.append({
                'label': lab, 'joint': j['name'], 'axis_sign': signs[lab],
                'slide': _f(float(best['slides'].get(lab, 0.0))),
                'spin': _f(float(spins.get(lab, {}).get('spin') or 0.0)),
                'R': _f(world_R(lab)), 't': _f(world_t(lab)),
                'planner_limits_rad': None if lj is None else _f([lj['lower'], lj['upper']]),
                'planner_capped': None if lj is None else bool(lj['capped']),
                'planner_stop': None if lj is None else {
                    'centre_deg': _f(lj['stop_angle']), 'half_deg': _f(lj['stop_half'])},
            })
        out_links = []
        for name, a, b, pad_r, width in links:
            RA, tA = frames[a]
            RB, tB = frames[b]
            R_ab, t_ab = g.relative_frame(RA, tA, RB, tB)
            row = {'name': name, 'a': a, 'b': b, 'pad_r': pad_r, 'width': width}
            try:
                route = s.sweep_route(R_ab, t_ab, pad_r, width, **dict(stops.get(a, {})))
            except ValueError as e:
                row.update(status='refused', reason=str(e))
                out_links.append(row)
                continue
            except Exception as e:
                row.update(status='refused', reason='CRASH %s: %s' % (type(e).__name__, e))
                out_links.append(row)
                continue
            row.update(status='planned')
            row.update(self.route_geometry(route, RA, world_t(a), a in stops))
            out_links.append(row)
        return {'modules': mods, 'links': out_links,
                'end_mount': None,
                'end_mount_why': ('gen-v0 has an end link only for G1\'s right arm '
                                  '(BuildArmGen.G1_SPEC end_link); the generic spec has none')}

    def section_normal(self, sg, p, roll):
        _d, n = self.s._seg_frame(sg, p)
        return n

    def route_geometry(self, route, RA, tA_mm, has_stop):
        """One planned route as neutral geometry, every point and direction in WORLD."""
        g, s = self.g, self.s
        u, w = route['u'], route['w']

        def a_of(p):           # (s, w, z) -> frame A
            return [u[i] * p[0] + w[i] * p[1] + (p[2] if i == 2 else 0.0) for i in range(3)]

        def w_pt(pa):          # frame A point -> world
            v = _mv(RA, pa)
            return _f([v[i] + tA_mm[i] for i in range(3)])

        def w_dir(da):
            return _f(_mv(RA, da))

        rolls = route.get('roll') or [(0.0, 0.0)] * len(route['path'])

        def n_at(sg, p, roll):
            n = self.section_normal(sg, p, roll)
            return w_dir(a_of(n))

        segs = []
        for sg, roll in zip(route['path'], rolls):
            if sg[0] == 'line':
                segs.append({'type': 'line', 'p0': w_pt(a_of(sg[1])), 'p1': w_pt(a_of(sg[2])),
                             'n0': n_at(sg, sg[1], roll), 'n1': n_at(sg, sg[2], roll)})
            else:
                _k, p0, pm, p1, c, r = sg
                segs.append({'type': 'arc', 'p0': w_pt(a_of(p0)), 'pm': w_pt(a_of(pm)),
                             'p1': w_pt(a_of(p1)), 'c': w_pt(a_of(c)), 'r': _f(r),
                             'n0': n_at(sg, p0, roll), 'n1': n_at(sg, p1, roll)})
            if roll[0] != 0.0 or roll[1] != 0.0:
                segs[-1]['roll_rad'] = _f([float(roll[0]), float(roll[1])])
        num = route['numbers']
        Rt = route.get('R_t') or route['R_b']
        t_ab = num['t_ab']
        plate_R = _mm(RA, Rt)
        poly = []
        for sg in route['flange']:
            pts = g._seg_points(sg, 0.25)
            if poly and pts and math.hypot(pts[0][0] - poly[-1][0],
                                           pts[0][1] - poly[-1][1]) < 1e-9:
                pts = pts[1:]
            poly.extend(pts)
        if len(poly) > 1 and math.hypot(poly[0][0] - poly[-1][0],
                                        poly[0][1] - poly[-1][1]) < 1e-9:
            poly = poly[:-1]
        def segs2d(segments):
            out = []
            for sg in segments:
                if sg[0] == 'line':
                    out.append({'type': 'line', 'p0': _f(list(sg[1])), 'p1': _f(list(sg[2]))})
                else:
                    _k, p0, pm, p1, c, r = sg
                    out.append({'type': 'arc', 'p0': _f(list(p0)), 'pm': _f(list(pm)),
                                'p1': _f(list(p1)), 'c': _f(list(c)), 'r': _f(r)})
            return out
        pad_outline = None
        if route.get('pad_outline'):
            pad_outline = []
            for sg in route['pad_outline']:
                pts = g._seg_points(sg, 0.25)
                if pad_outline and math.hypot(pts[0][0] - pad_outline[-1][0],
                                              pts[0][1] - pad_outline[-1][1]) < 1e-9:
                    pts = pts[1:]
                pad_outline.extend(pts)
        collar = None
        general = bool(route.get('general'))
        attach = route.get('attach', 'face')
        if attach == 'face':
            if general:
                collar = collar_record(route, s.ELBOW_R_IN, w_pt(route['near_pt']),
                                       w_dir(route['t1']))
            else:
                collar = collar_record(route, s.ELBOW_R_IN,
                                       w_pt(a_of((route['s_near'], 0.0, 0.0))),
                                       w_dir(a_of((1.0, 0.0, 0.0))))
        rings = route.get('rings') or []
        return {
            'solver': 'general' if general else 'square',
            'attach': attach, 'landing': route.get('landing'),
            'family': route.get('family'),
            'frame_a': {'R': _f(RA), 't': _f(tA_mm)},
            'centre_line': segs,
            'section': {'width': route['width'], 'thickness': route['thickness'],
                        'convention': 'n = the thickness direction at each end of a segment '
                                      '(the planner\'s own section model); the width direction '
                                      'is tangent x n; on an arc n turns with the tangent about '
                                      'the arc axis; roll_rad (r0, r1) on a straight turns the '
                                      'section about the tangent, linearly from r0 to r1'},
            'pad': {'r': route['pad_r'], 'z': [0.0, max(g.PAD_T, g.ROTOR_PAD_T)],
                    'outline_xy': None if pad_outline is None else _f(pad_outline),
                    'outline': None if not route.get('pad_outline') else
                    segs2d(route['pad_outline']),
                    'frame': 'module a'},
            'stop_block': None if not has_stop else {
                'centre_deg': _f(route['stop_angle']), 'half_deg': _f(route['stop_half']),
                'r_in': g.STOP_R_IN, 'r_out': route['pad_r'],
                'z': [-route['stop_h'], 0.0], 'frame': 'module a at q = 0'},
            'plate': {'R': _f(plate_R), 'origin': w_pt(t_ab),
                      'z': [g.STATOR_UNDERSIDE_Z - g.PAD_T, g.STATOR_UNDERSIDE_Z],
                      'outline_xy': _f(poly),
                      'outline': segs2d(route['flange']),
                      'free_face_z': g.STATOR_UNDERSIDE_Z - g.PAD_T,
                      'mating_face_z': g.STATOR_UNDERSIDE_Z},
            'end_in_plate': attach == 'edge',
            'collar': collar,
            'planner_reported': {
                'centre_line_mm': _f(s.path_length(route)),
                'act_web_min': _f(route.get('act_web_min')),
                'cut_web': _f(route.get('cut_web')),
                'act_opening_in_plate': route.get('act_opening_in_plate'),
                'ring_rotor_min': _f(min([h['ring'] for h in rings if h['pad'] == 'rotor'],
                                         default=None)),
                'ring_stator_min': _f(min([h['ring'] for h in rings if h['pad'] == 'stator'],
                                          default=None)),
                'pad_trim': _f(route.get('pad_trim')),
                'land_r': _f(route.get('land_r')),
            },
        }


def collar_record(route, default_r, point, normal):
    """A face-attached link's collar (the EXO-151 inside fillet) as the planner drew it: its
    radius the route's own `collar_r` (0 where the planner left it off because it would stand
    on a screw head, EXO-966, with `collar_why`), else the planner's default (`ELBOW_R_IN`).
    EXO-1001: the adapter wrote the default for every link, so eight collars the planner set to
    0 mm on six arms came back at 3 mm."""
    rec = {'r': float(route.get('collar_r', default_r)), 'point': point, 'normal': normal}
    if route.get('collar_why'):
        rec['why'] = route['collar_why']
    return rec


def selftest():
    """The adapter's own checks that need no planner (python3 tools/plan_dump.py --selftest)."""
    p, n = [1.0, 2.0, 3.0], [0.0, 0.0, 1.0]
    assert collar_record({}, 3.0, p, n) == {'r': 3.0, 'point': p, 'normal': n}
    got = collar_record({'collar_r': 0.0, 'collar_why': 'EXO-966: no collar'}, 3.0, p, n)
    assert got == {'r': 0.0, 'point': p, 'normal': n, 'why': 'EXO-966: no collar'}, got
    assert collar_record({'collar_r': 2.0}, 3.0, p, n)['r'] == 2.0
    print('plan_dump selftest: collar_record ok')
    return 0


class GenV1Adapter(GenV0Adapter):
    """Planner at tag gen-v1 (commit 47ec39b, EXO-526): the same enumeration hooks, then
    `sweepgen.plan_at` for the taken answer (its own plan as data). Routes may carry a roll
    per segment (one twist zone on a straight). The planner's own range gate (`plan['range']`)
    is recorded as `planner_range_gate` for comparison only; the scorer does not read it."""

    name = 'gen-v1'

    def section_normal(self, sg, p, roll):
        import pairgen
        _d, n, _w = pairgen.rolled_frame(sg, p, roll)
        return n

    def build_plan(self, spec, joints, by_child, shift, links, order, best):
        plan = self.s.plan_at(spec, best['combo'], best['slides'], gate=True)
        return self.export(spec, joints, shift, plan, best['slides'])

    def export(self, spec, joints, shift, plan, slides):
        """A planner plan dict (`plan_at` / `plan_arm`) as neutral geometry."""
        g, s = self.g, self.s
        frames, signs, stops = plan['frames'], plan['signs'], plan['stops']
        spins = plan.get('spins') or {}

        def world_t(lab):
            return [(frames[lab][1][i] + shift[i]) * 1000.0 for i in range(3)]
        mods = []
        for j in s.spec_joints(spec):
            lab = j['label']
            jd = joints[j['name']]
            lj = None
            if lab in spec['limited']:
                lj = g.limited_joint(dict(jd, name=j['name']), signs[lab], g.ROTOR_PAD_R)
            mods.append({
                'label': lab, 'joint': j['name'], 'axis_sign': signs[lab],
                'slide': _f(float(slides.get(lab, 0.0))),
                'spin': _f(float(spins.get(lab) or 0.0)),
                'R': _f(frames[lab][0]), 't': _f(world_t(lab)),
                'planner_limits_rad': None if lj is None else _f([lj['lower'], lj['upper']]),
                'planner_capped': None if lj is None else bool(lj['capped']),
                'planner_stop': None if lj is None else {
                    'centre_deg': _f(lj['stop_angle']), 'half_deg': _f(lj['stop_half'])},
            })
        out_links = []
        for row in plan['links']:
            a = row['a']
            o = {'name': row['name'], 'a': a, 'b': row['b'], 'pad_r': row['pad_r'],
                 'width': row['width']}
            if row.get('route') is None:
                o.update(status='refused', reason=row.get('refused') or 'no route')
            else:
                o.update(status='planned')
                o.update(self.route_geometry(row['route'], frames[a][0], world_t(a),
                                             a in stops))
                rt = row['route']
                o['planner_reported'].update(dict(
                    (k, _f(rt.get(k)) if isinstance(rt.get(k), (int, float, list, tuple))
                     else rt.get(k)) for k in ('roll_deg', 'twist_len', 'twist_rate',
                                               'absorbed_tilt_mm', 'absorbed_step_mm',
                                               'max_bend_deg', 'n_bends', 'u_mode',
                                               'snap_bound') if k in rt))
            out_links.append(o)
        try:
            gate = json.loads(json.dumps(plan.get('range'), default=str))
        except Exception as e:
            gate = {'unserialisable': str(e)}
        return {'modules': mods, 'links': out_links, 'end_mount': None,
                'end_mount_why': ('gen-v1 has an end link only for G1\'s right arm; the '
                                  'generic spec has none'),
                'planner_range_gate': gate,
                'planner_range_gate_note': 'recorded for comparison; the scorer never reads it'}


class GenV2Adapter(GenV1Adapter):
    """Planner at tag gen-v2 (EXO-578): the planner's own spec builder and its own any-time
    search, called as shipped.

      * spec: `sweepgen.spec_from_entry(entry, corpus)` (modules on the corpus arm joints,
        derived 52 mm links on the r 26 pad, limited joints, an end link on the last rotor
        whose mount face holds the link the planner chooses: the corpus `flange_link` from
        50532db on, the `tip_link` before); no adapter spec, NO adapter seed (the
        first-joint crash is fixed in the planner: a crash is now a crash);
      * plan: `sweepgen.plan_arm(spec, budget_s=BUDGET, gate=True)`: quick answers for every
        sign combination, full solves in rank order, one coverage improvement, within BUDGET
        s of process CPU time (the same clock and the same number as every other version);
        it returns its best complete plan. The dump is `partial` (rule 1: budget) unless
        every combination got its full solve and the budget did not stop it, the same test
        as for gen-v0 and gen-v1;
      * export: modules and links as for gen-v1; the END LINK (pad, the last joint's stop,
        the mount block in the last module's frame) as `end_link`, which the scorer models
        as a body; the planner's own claims are recorded and never scored: `end_mount` (the
        frame it says the face holds), and as `planner_*` the modules' `stop_carrier` and
        `zero_reference`, its coverage estimate, its range gate, its search record."""

    name = 'gen-v2'
    corpus_path = None

    def _install_seed_rule(self):
        self._orig_hint = self.s.first_hint          # the planner seeds itself (EXO-578 item 2)

    def run(self, entry, urdf_path, budget, out_path, base_dump):
        g, s = self.g, self.s
        t0 = time.time()
        spec = s.spec_from_entry(entry, self.corpus_path)
        if os.path.normpath(spec['urdf']) != os.path.normpath(urdf_path):
            raise SystemExit('spec_from_entry read %s, the dump names %s'
                             % (spec['urdf'], urdf_path))
        base_dump['spec'] = {'builder': 'sweepgen.spec_from_entry (as shipped)',
                             'labels': [j['label'] for j in spec['derived']],
                             'links': [L['name'] for L in spec['links']],
                             'limited': list(spec['limited']), 'tip_link': spec.get('tip_link'),
                             'mount_link': spec.get('mount_link', spec.get('tip_link')),
                             'mount_link_why': spec.get('mount_link_why'),
                             'base_link': spec.get('base_link'),
                             'width': s.RIBBON_W_DERIVED, 'pad_r': g.ROTOR_PAD_R}
        base_dump['seed'] = {'crash_without_seed': None, 'events': [],
                             'note': 'gen-v2 seeds the first module itself (sweepgen.first_hint, '
                                     'EXO-578 item 2); the adapter seeds nothing'}
        base_dump['solve'] = {'budget_s': budget, 'budget_clock': 'process CPU time',
                              'entry_point': 'sweepgen.plan_arm(spec, budget_s, gate=True)'}
        write_atomic(out_path, base_dump)
        failures = []
        try:
            plan = self.plan(spec, budget)
        except Exception as e:
            base_dump['status'] = 'crash'
            base_dump['failures'] = [{'kind': 'crash', 'where': 'sweepgen.plan_arm',
                                      'message': '%s: %s' % (type(e).__name__, e),
                                      'trace': traceback.format_exc()[-2000:]}]
            base_dump['time_s'] = time.time() - t0
            base_dump['cpu_s'] = time.process_time()
            write_atomic(out_path, base_dump)
            return base_dump
        se = plan.get('search') or {}
        rec, finished = self.search_record(se, budget)
        full = se.get('full') or []
        total = se.get('combos_total')
        solve = base_dump['solve']
        solve.update(rec)
        solve.update({
            'taken': {'k': se.get('taken_k'), 'from': se.get('taken_from'),
                      'key': _f(se.get('taken_key')), 'combo': plan.get('combo'),
                      'slides': _f(dict((k, float(v)) for k, v in
                                        (plan.get('slides') or {}).items()))},
            'planner_cpu_s': _f(se.get('cpu_s')),
            'phase_cpu_s': _f(dict(se.get('phase_cpu_s') or {})),
            'combos_tried_means': 'sign combinations that got the full solve (plan_arm '
                                  'phase 2); every combination got the quick answer'})
        status = 'complete' if finished else 'partial'
        if status == 'partial':
            failures.append({'kind': 'budget', 'message': '%d of %s sign combinations solved in '
                             'full in %.0f s of CPU (budget %.0f s of CPU)'
                             % (len(full), total, se.get('cpu_s') or 0.0, budget)})
        try:
            out = self.export(spec, None, plan['shift'], plan, plan.get('slides') or {})
            out.update(self.export_v2(plan))
        except Exception as e:
            base_dump['status'] = 'crash'
            base_dump['failures'] = failures + [{'kind': 'crash', 'where': 'adapter export',
                                                 'message': '%s: %s' % (type(e).__name__, e),
                                                 'trace': traceback.format_exc()[-2000:]}]
            base_dump['time_s'] = time.time() - t0
            write_atomic(out_path, base_dump)
            return base_dump
        try:
            self.carry_stops(out, plan)
        except Exception as e:
            base_dump['status'] = 'crash'
            base_dump['failures'] = failures + [{'kind': 'crash', 'where': 'adapter stops',
                                                 'message': '%s: %s' % (type(e).__name__, e),
                                                 'trace': traceback.format_exc()[-2000:]}]
            base_dump['time_s'] = time.time() - t0
            write_atomic(out_path, base_dump)
            return base_dump
        base_dump.update(out)
        for L in out['links']:
            if L['status'] == 'refused':
                failures.append({'kind': 'refusal', 'where': L['name'], 'message': L['reason']})
        E = out.get('end_link')
        if E is not None and E['status'] == 'refused':
            failures.append({'kind': 'refusal', 'where': E['name'], 'message': E['reason']})
        base_dump['status'] = status
        base_dump['failures'] = failures
        base_dump['time_s'] = time.time() - t0
        base_dump['cpu_s'] = time.process_time()
        write_atomic(out_path, base_dump)
        return base_dump

    def plan(self, spec, budget):
        return self.s.plan_arm(spec, budget_s=budget, gate=True)

    def search_record(self, se, budget):
        full = se.get('full') or []
        total = se.get('combos_total')
        finished = (total is not None and len(full) >= total and
                    not se.get('stopped_by_budget'))
        return {'combos_total': total, 'combos_tried': len(full),
                'combos_quick': len(se.get('quick') or []),
                'stopped_by_budget': bool(se.get('stopped_by_budget'))}, finished

    def export(self, spec, joints, shift, plan, slides):
        if joints is None:
            joints, _bc = self.g.parse_urdf(spec['urdf'])
        return GenV1Adapter.export(self, spec, joints, shift, plan, slides)

    def carry_stops(self, out, plan):
        """EXO-736: each joint's own stop blocks, from the planner's `sweepgen.plan_data`, so
        the dump draws what the plan draws once the module is a per-joint output (EXO-672):
          * modules[i].joint_stop: the stator's block of that module, copied as the planner
            states it ({centre_deg, arc_deg, lo_deg, hi_deg, r_in, r_out, z, shape, frame});
            a planner whose plan_data has no per-module record (gen-v2, gen-v3 at their tags)
            writes none, and a dump without it means the documented 15 deg block
            (.knuth/docs/exo-joint.md, checker.common.module.DOC_MODULE);
          * links[i].stop_block: r_in, r_out and shape as plan_data gives them (route_geometry
            writes r 20 to the pad radius, which a chord root or a strong r 33 stop changes);
            the end link's stop_block is copied whole in export_v2 already.
        Nothing here sizes a stop: the planner's numbers are copied, no rule is applied."""
        pdat = self.s.plan_data(plan)
        by_label = dict((m.get('label'), m) for m in pdat.get('modules') or [])
        for m in out.get('modules') or []:
            js = (by_label.get(m['label']) or {}).get('joint_stop')
            if isinstance(js, dict):
                m['joint_stop'] = dict((k, v if isinstance(v, str) else _f(v))
                                       for k, v in js.items())
        by_name = dict((L.get('name'), L) for L in pdat.get('links') or [])
        for L in out.get('links') or []:
            sb, src = L.get('stop_block'), (by_name.get(L['name']) or {}).get('stop_block')
            if L.get('status') != 'planned' or not isinstance(sb, dict) or \
                    not isinstance(src, dict):
                continue
            for k in ('r_in', 'r_out', 'shape'):
                if k in src:
                    sb[k] = src[k] if isinstance(src[k], str) else _f(src[k])

    def export_v2(self, plan):
        """The end link and the planner's own records, from `sweepgen.plan_data`."""
        s = self.s
        pdat = s.plan_data(plan)
        out = {'end_mount_why': None}
        E = pdat.get('end_link')
        if E is None:
            out['end_link'] = None
            out['end_mount_why'] = 'the spec has no tip_link: no end link planned'
        else:
            raw = plan.get('end_link') or {}
            out['end_link'] = {
                'name': E['name'], 'a': E['a'], 'joint': E['joint'], 'status': E['status'],
                'reason': E['reason'], 'tip_link': raw.get('tip_link'),
                'mount_link': raw.get('mount_link', raw.get('tip_link')),
                'frame_a': {'R': _f(E['frame_a']['R']), 't': _f(E['frame_a']['t'])},
                'pad': {'r': _f(E['pad']['r']), 'z': _f(E['pad']['z']), 'frame': 'module a'},
                'stop_block': _f(E['stop_block']) if E['stop_block'] is None else dict(
                    (k, _f(v)) for k, v in E['stop_block'].items()),
                'mount': {'outline_xy': _f(E['mount']['outline_xy']),
                          'pieces_xy': _f(E['mount']['pieces_xy']),
                          'z': _f(E['mount']['z']), 'frame': 'module a'},
                'face_h': _f(raw.get('face_h')), 'tip_local': _f(raw.get('tip_local'))}
        out['end_mount'] = pdat.get('end_mount')
        out['planner_modules'] = [{'label': m['label'], 'stop_carrier': m.get('stop_carrier'),
                                   'zero_reference': m.get('zero_reference')}
                                  for m in pdat.get('modules') or []]
        out['planner_coverage'] = pdat.get('coverage')
        out['planner_coverage_note'] = 'the planner\'s own estimate: recorded, never scored'
        out['planner_search'] = pdat.get('search')
        out['planner_interference'] = pdat.get('interference')
        out['planner_reference_pose_deg'] = pdat.get('reference_pose_deg')
        out['planner_range_gate'] = pdat.get('range')
        out['planner_range_gate_note'] = 'recorded for comparison; the scorer never reads it'
        return out


class GenV3Adapter(GenV2Adapter):
    """Planner at tag gen-v3 (EXO-608, 9d0b5b1): called exactly as gen-v2 (`spec_from_entry`,
    `plan_arm`, `plan_data`), with three differences.

      * BUDGET: gen-v3's `plan_arm` counts its budget in WORK units, which overcount process
        CPU about WORK_PER_CPU_S = 1.5 times (EXO-611). To give it the same real CPU allowance
        as every other version, the adapter passes budget x WORK_PER_CPU_S units (1800 s ->
        2700 units) and records the real CPU used; the planner's first full sign combination
        ignores the budget (EXO-611), so the real CPU can exceed it.
      * STATUS: the dump keeps the adapter's meaning (complete = the search finished, every
        combination solved in full; partial = the budget stopped it); the planner's own plan
        status (complete / partial = refused links or joints without a stop) is recorded as
        `planner_plan_status` with `planner_refused` and `planner_joints_without_stop`.
      * NEW FIELDS: the end link's flange holes, dowel pin, channels, index notch, outward
        direction and tool box; the planner's stop windows (`planner_stop_windows_deg`, used by
        the scorer only as the reference branch for measuring the stop contacts)."""

    name = 'gen-v3'
    WORK_PER_CPU_S = 1.5

    def plan(self, spec, budget):
        return self.s.plan_arm(spec, budget_s=budget * self.WORK_PER_CPU_S, gate=True)

    def search_record(self, se, budget):
        full = se.get('full') or []
        total = se.get('combos_total')
        finished = bool(se.get('finished')) or (total is not None and len(full) >= total
                                                and not se.get('stopped_by_budget'))
        return {'combos_total': total, 'combos_tried': len(full),
                'combos_quick': len(se.get('quick') or []),
                'stopped_by_budget': not finished,
                'planner_finished': se.get('finished'),
                'planner_stopped_by_budget': se.get('stopped_by_budget'),
                'budget_units': budget * self.WORK_PER_CPU_S,
                'work_per_cpu_s': self.WORK_PER_CPU_S,
                'planner_work': _f(se.get('work')),
                'phase_work': _f(dict(se.get('phase_work') or {})),
                'improved': _f(se.get('improved')), 'setback': _f(se.get('setback')),
                'wedges': _f(se.get('wedges'))}, finished

    def export_v2(self, plan):
        out = GenV2Adapter.export_v2(self, plan)
        pdat = self.s.plan_data(plan)
        E, E2 = pdat.get('end_link'), out.get('end_link')
        if E is not None and E2 is not None:
            mo = E.get('mount') or {}
            for k in ('holes', 'pin', 'pattern', 'clocking_deg', 'channels'):
                E2['mount'][k] = _f(mo.get(k)) if not isinstance(mo.get(k), dict) else mo.get(k)
            for k in ('rings', 'index', 'outward', 'outward_why', 'tool'):
                E2['planner_' + k if k in ('rings', 'tool') else k] = E.get(k)
        out['planner_plan_status'] = pdat.get('status')
        out['planner_refused'] = pdat.get('refused')
        out['planner_joints_without_stop'] = pdat.get('joints_without_stop')
        out['planner_stop_windows_deg'] = pdat.get('stop_windows_deg')
        return out


class GenV4Adapter(GenV3Adapter):
    """Planner generator v4 (EXO-672; the candidate at 2dd0880, plan fields EXO-821): called as
    gen-v3 (`spec_from_entry`, `plan_arm`, `plan_data`, the planner's defaults), with:

      * BUDGET: one work unit is one CPU second at v4 (EXO-821), so the budget is passed
        unchanged (WORK_PER_CPU_S = 1.0); the real CPU is recorded as for every version;
      * SEARCH: v4 stops early at the first plan that passes its own test (`search.early_stop`:
        every part, nothing touching at home, its screening coverage); the dump's status is
        `complete` when the search finished OR stopped early, `partial` when the budget stopped
        it; `solve.stopped_by_budget` is the planner's own flag, `solve.early_stop` its sentence;
      * STOPS: each module's own stator block (`modules[i].joint_stop`) and the link blocks' r_in,
        r_out and shape are copied by `carry_stops` (EXO-736), the end link's block whole;
      * CLAIMS recorded, never scored: stop windows, stop strength, the tool's and the mount
        face's contacts, the coverage ledger, the work counts."""

    name = 'gen-v4'
    WORK_PER_CPU_S = 1.0

    def search_record(self, se, budget):
        rec, _finished = GenV3Adapter.search_record(self, se, budget)
        early = se.get('early_stop')
        stopped = bool(se.get('stopped_by_budget'))
        rec.update({'stopped_by_budget': stopped, 'early_stop': early,
                    'work_counts': _f(dict(se.get('work_counts') or {}))})
        return rec, (bool(se.get('finished')) or bool(early)) and not stopped

    def export_v2(self, plan):
        out = GenV3Adapter.export_v2(self, plan)
        pdat = self.s.plan_data(plan)
        for k in ('stop_strength', 'tool_contacts', 'face_blocked', 'ledger'):
            out['planner_' + k] = pdat.get(k)
        # the flange (0ba3bd8, EXO-867): the pin and bolt holes are copied in `mount` by
        # GenV3Adapter (pin {x, y, r, ...}, holes [{x, y, r, kind}]); the pin's direction in
        # module a, where the pattern came from and why a pattern was refused, as written
        E, E2 = pdat.get('end_link'), out.get('end_link')
        if E is not None and E2 is not None:
            for k in ('pin_direction_a', 'flange_source', 'flange_refused'):
                if k in E:
                    E2[k] = _f(E[k]) if isinstance(E[k], (list, tuple, float)) else E[k]
        return out


def _j(x):
    """A JSON-safe deep copy of plain planner data: dicts and lists copied, tuples as lists,
    floats through `_f` (a value that is not finite as None); everything else as it is."""
    if isinstance(x, dict):
        return dict((k, _j(v)) for k, v in x.items())
    if isinstance(x, (list, tuple)):
        return [_j(v) for v in x]
    return _f(x)


class GenV5Adapter(GenV4Adapter):
    """Planner generator v5 (EXO-916; the candidate at c069f60, its fields EXO-963): called as
    gen-v4 (`spec_from_entry`, `plan_arm`, `plan_data`, the planner's defaults, one work unit a
    CPU second), and every field `plan_data` gained since gen-v4 copied as the planner writes
    it (None where it writes None), nothing sized or judged here:

      * STOPS (EXO-916 2): modules[i].joint_stop gains r_in per joint, lane_r_out (the lane both
        blocks stand in, None for the plain lane) and buttress {r_in, r_out, arc_deg, z, why}
        (the stator material under a block's overhang past r 27), copied whole by
        `carry_stops` as for gen-v4; links[i].stop_block gains pad_ear {r_in, r_out, arc_deg,
        z, why} (the pad grown over the block's arc), copied here as the end link's is;
      * NOTCHES (EXO-916 3): links[i].index {angle_deg, kind, r_in, r_out, width, z,
        stator_mark, frame}, the zero reference of a joint with no stop, as the end link's;
      * THE MOUNT (EXO-916 4): end_link.mount gains kind ('bore', 'channels' or 'cup'),
        register, bore {x, y, r, z, inner_xy, why}, second_body (the printed cup: R, z, screws,
        pad_inserts, head_pockets, dowel, assembly, other_styles_refused), pin_depth,
        tool_kind, pin_holes, tool_notes and face_frame {R, t} (the corpus tool interface's
        face, world); its holes carry depth and wall (copied by gen-v3's `holes`);
      * CLAIM: the planner's robot self-collision model status as `planner_robot_model`.
    Older tags write none of these: their planners' `plan_data` has none."""

    name = 'gen-v5'
    MOUNT_FIELDS = ('kind', 'register', 'bore', 'second_body', 'pin_depth', 'tool_kind',
                    'pin_holes', 'tool_notes', 'face_frame')

    def carry_stops(self, out, plan):
        """gen-v4's copies, then each planned link's stop block pad ear and index notch as
        `plan_data` writes them (EXO-916 2, 3)."""
        GenV4Adapter.carry_stops(self, out, plan)
        by_name = dict((L.get('name'), L) for L in self.s.plan_data(plan).get('links') or [])
        for L in out.get('links') or []:
            src = by_name.get(L['name']) or {}
            if L.get('status') != 'planned' or src.get('status') != 'planned':
                continue
            L['index'] = _j(src.get('index'))
            sb, ssb = L.get('stop_block'), src.get('stop_block')
            if isinstance(sb, dict) and isinstance(ssb, dict) and 'pad_ear' in ssb:
                sb['pad_ear'] = _j(ssb['pad_ear'])

    def export_v2(self, plan):
        out = GenV4Adapter.export_v2(self, plan)
        pdat = self.s.plan_data(plan)
        out['planner_robot_model'] = _j(pdat.get('robot_model'))
        E, E2 = pdat.get('end_link'), out.get('end_link')
        if E is not None and E2 is not None:
            mo = E.get('mount') or {}
            for k in self.MOUNT_FIELDS:
                if k in mo:
                    E2['mount'][k] = _j(mo[k])
            E2['mount']['holes'] = _j(mo.get('holes'))
        return out


ADAPTERS = {'gen-v0': GenV0Adapter, 'gen-v1': GenV1Adapter, 'gen-v2': GenV2Adapter,
            'gen-v3': GenV3Adapter, 'gen-v4': GenV4Adapter, 'gen-v5': GenV5Adapter}


def main(argv=None):
    if argv is None and sys.argv[1:] == ['--selftest'] or argv == ['--selftest']:
        return selftest()
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--planner-root', required=True)
    ap.add_argument('--planner-tag', required=True, choices=sorted(ADAPTERS))
    ap.add_argument('--corpus', default=os.path.join(REPO, 'arms', 'corpus.json'))
    ap.add_argument('--arm', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--budget', type=float, default=2700.0,
                    help='seconds of axis-sign enumeration (see the module docstring)')
    a = ap.parse_args(argv)
    entry = load_entry(a.corpus, a.arm)
    urdf = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(a.corpus)), '..',
                                         entry['urdf']))
    dump = {'format': FORMAT, 'generated_by': 'tools/plan_dump.py (EXO-535)',
            'planner': {'tag': a.planner_tag, 'root': os.path.abspath(a.planner_root),
                        'adapter': ADAPTERS[a.planner_tag].name},
            'arm': entry['key'], 'urdf': os.path.relpath(urdf, REPO),
            'urdf_sha256': _sha256(urdf), 'arm_joints': list(entry['arm_joints']),
            'units': 'mm and deg unless a key says _rad, _m or _s',
            'world': 'the URDF root frame at q = 0',
            'status': 'running', 'failures': []}
    adapter = ADAPTERS[a.planner_tag](a.planner_root)
    adapter.corpus_path = os.path.abspath(a.corpus)
    dump['module'] = adapter.module_dims()
    write_atomic(a.out, dump)
    try:
        dump = adapter.run(entry, urdf, a.budget, a.out, dump)
    except Exception as e:
        dump['status'] = 'crash'
        dump['failures'] = dump.get('failures', []) + [
            {'kind': 'crash', 'where': 'adapter or planner setup',
             'message': '%s: %s' % (type(e).__name__, e),
             'trace': traceback.format_exc()[-2000:]}]
        write_atomic(a.out, dump)
    print('%s: %s, %s links planned, %.0f s%s' % (
        entry['key'], dump['status'],
        '%d of %d' % (sum(1 for L in dump.get('links', []) if L['status'] == 'planned'),
                      len(dump.get('links', []))) if dump.get('links') is not None else 'no',
        dump.get('time_s', 0.0),
        '' if not dump['failures'] else '; ' + '; '.join(
            '%s %s' % (f['kind'], f.get('where', '')) for f in dump['failures'])))
    return 0


if __name__ == '__main__':
    sys.exit(main())
