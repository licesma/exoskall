"""The parts of one arm, built from a plan dump as B-rep solids in WORLD at q = 0.

One part per link (ribbon, rotor pad, link stop, fused top, landing plate, then the cuts:
the same operations in the same order as BuildArmGen.build_link, fillets and labels left
out), one per end link, one tool box (reference body), and per module the stand-in bodies
the dump's module block defines (stator, joint stop, rotor face, actuator), plus the screw
heads the planner models. Every number comes from the dump first; constants.py lists the
ones taken from the pure-Python modules.
"""
import math
import os

from . import constants as C
from . import dump as D
from . import geom as G

COLORS = {
    'link': (0.62, 0.64, 0.68),
    'end_link': (0.42, 0.55, 0.78),
    'stator': (0.33, 0.66, 0.36),
    'joint_stop': (0.92, 0.36, 0.08),
    'link_stop': (0.92, 0.36, 0.08),
    'rotor': (0.62, 0.86, 0.62),
    'actuator': (0.16, 0.16, 0.18),
    'module_step': (0.33, 0.66, 0.36),
    'rotor_head': (0.86, 0.70, 0.18),
    'insert_head': (0.86, 0.70, 0.18),
    'tool_box': (0.62, 0.30, 0.82),
}


class Part(object):
    """One named solid. `body` is the kinematic body it rides on (0 = base, k = moved by
    joints 1..k, the planner's rangegate numbering); `joint` the module label it belongs to
    (module parts, heads) and `a` / `b` the rotor / stator modules of a link."""

    def __init__(self, name, kind, shape, body, color=None, **meta):
        self.name, self.kind, self.shape, self.body = name, kind, shape, body
        self.color = color or COLORS.get(kind, (0.7, 0.7, 0.7))
        self.meta = meta
        self.skipped = []
        self.checks = {}

    def __repr__(self):
        return 'Part(%s, %s, body %d)' % (self.name, self.kind, self.body)


# ---------------- the rotor end (shared by links and the end link) ----------------

def rotor_adds(mod, FA, pad_r, pad_segs, stop, pz=None):
    """Pad disk (or the plan's chord outline) over the part's own pad interval `pz`, link stop
    block, fused top (shoulder and 45 deg chamfer, revolved) and journal, in frame A.
    BuildArmGen._rotor_adds."""
    pz = pz or [0.0, max(mod['pad_t'], mod['rotor_pad_t'])]
    pad = (G.outline_prism(pad_segs, pz[0], pz[1]) if pad_segs
           else G.cylinder(pad_r, pz[0], pz[1]))
    out = [pad]
    if stop:
        out.append(G.sector(stop['centre_deg'] - stop['half_deg'], stop['centre_deg'] + stop['half_deg'],
                            stop['r_in'], stop['r_out'], stop['z'][0], stop['z'][1] + C.JOIN_OVERLAP))
    ft = mod['fused_top']
    disk_r, sh_z = ft['disk_r'], ft['disk_z'][0]
    chamfer_z = sh_z + (disk_r - C.TOP_SHOULDER_R)
    out.append(G.revolved_profile([(C.TOP_PROFILE_R0, C.JOIN_OVERLAP), (disk_r, C.JOIN_OVERLAP),
                                   (disk_r, chamfer_z), (C.TOP_SHOULDER_R, sh_z),
                                   (C.TOP_PROFILE_R0, sh_z)]))
    out.append(G.cylinder(ft['journal_r'], ft['journal_z'][0], sh_z + C.CUT_EPS))
    return [G.place(s, FA) for s in out]


def rotor_cuts(mod, FA, pz=None):
    """Four M3 holes, the centre hole, the boss recess, four head counterbores, eight register
    sockets, in frame A, run past the part's own pad top. BuildArmGen._rotor_cuts (the head
    flat is drawn only when the rotor pad is thinner than the ribbon; never in these dumps)."""
    rh = mod['rotor_holes']
    pz = pz or [0.0, max(mod['pad_t'], mod['rotor_pad_t'])]
    z_lo = mod['fused_top']['journal_z'][0] - C.CUT_EPS
    z_hi = pz[1] + C.CUT_EPS
    tools = []
    for a in rh['angles_deg']:
        x, y = rh['radius'] * math.cos(math.radians(a)), rh['radius'] * math.sin(math.radians(a))
        tools.append(G.cylinder(rh['hole_r'], z_lo, z_hi, x, y))
        tools.append(G.cylinder(rh['cbore_r'], rh['seat_z'], z_hi, x, y))
    tools.append(G.cylinder(C.TOP_CENTRE_R, z_lo, z_hi))
    tools.append(G.cylinder(C.TOP_RECESS_R, z_lo, C.TOP_RECESS_Z[1]))
    j0 = mod['fused_top']['journal_z'][0]
    for a in C.TOP_PEG_ANGLES:
        tools.append(G.cylinder(C.TOP_SOCKET_R, z_lo, j0 + C.TOP_SOCKET_D,
                                C.TOP_PEG_AT * math.cos(math.radians(a)),
                                C.TOP_PEG_AT * math.sin(math.radians(a))))
    return [G.place(s, FA) for s in tools]


def stator_end_cuts(mod, FB):
    """In module B's true frame: the three insert holes through the plate, the actuator
    opening through the whole exclusion volume, the assembly mark on the mating face.
    BuildArmGen.build_link."""
    ins = mod['inserts']
    under = mod['stator_z'][0]
    pz0, pz1 = mod['plate_z']
    zm = 0.5 * (pz0 + pz1)
    half = 0.5 * (pz1 - pz0) + C.CUT_EPS
    tools = []
    for a in ins['angles_deg']:
        tools.append(G.cylinder(ins['hole_r'], zm - half, zm + half,
                                ins['radius'] * math.cos(math.radians(a)),
                                ins['radius'] * math.sin(math.radians(a))))
    ab, m = mod['actuator_box'], mod['opening_margin']
    z0 = ab['z'][0] - m
    tools.append(G.box(ab['x'][0] - m, ab['x'][1] + m, ab['y'][0] - m, ab['y'][1] + m,
                       z0 - C.CUT_EPS, under + C.CUT_EPS))
    mark = G.box(C.ALIGN_MARK_R_IN, C.ALIGN_MARK_R_OUT, -C.ALIGN_MARK_W / 2.0, C.ALIGN_MARK_W / 2.0,
                 under - C.ALIGN_MARK_D, under + 0.1)
    from build123d import Axis
    tools.append(mark.rotate(Axis.Z, C.ALIGN_MARK_ANGLE))
    return [G.place(s, FB) for s in tools]


def module_numbers(d):
    """The dump's module block, checked for the keys the builder reads."""
    mod = d['module']
    for k in ('pad_t', 'rotor_pad_t', 'fused_top', 'rotor_holes', 'inserts', 'actuator_box',
              'opening_margin', 'stator_z', 'stator_r', 'joint_stop', 'plate_z', 'module_profile'):
        if k not in mod:
            raise D.DumpError('the dump\'s module block has no %r' % k)
    return mod


# ---------------- links ----------------

def pad_z(mod, pad):
    """The pad's own z interval in frame A: the dump's per-part `pad.z` (EXO-713, Codex
    finding 6: a 6 mm end pad drawn 8 mm thick filled a screw channel), else the module's."""
    z = (pad or {}).get('z')
    if z:
        return [float(z[0]), float(z[1])]
    return [0.0, max(mod['pad_t'], mod['rotor_pad_t'])]


def ribbon_frames(L):
    """The ribbon's segments as drawn: per segment the carried normals and, from the dump's
    vectors, how far its stored n0 / n1 are from them; per junction the same (deg, as lines).
    Not measured: the solid's own section is measured in check.section_frames."""
    cl = L['centre_line']
    carried = G.carried_normals(cl)
    segs, junctions = [], []
    for i, (s, (n0, n1)) in enumerate(zip(cl, carried)):
        segs.append({'type': s['type'], 'n_start': n0, 'n_end': n1,
                     'dump_n0_off_carried_deg': G.line_angle_deg(s['n0'], n0),
                     'dump_n1_off_carried_deg': G.line_angle_deg(s['n1'], n1)})
    for i, (s0, s1) in enumerate(zip(cl, cl[1:])):
        junctions.append({'after_segment': i, 'gap_mm': G.v_norm(G.v_sub(s0['p1'], s1['p0'])),
                          'dump_n1_vs_next_n0_deg': G.line_angle_deg(s0['n1'], s1['n0']),
                          'dump_next_n0_off_carried_deg': G.line_angle_deg(s1['n0'], carried[i + 1][0])})
    worst = max([0.0] + [max(x['dump_n0_off_carried_deg'], x['dump_n1_off_carried_deg']) for x in segs])
    return carried, segs, junctions, worst


def build_link(d, L, mods):
    """A planned link as one solid (or a part that says why it is not one)."""
    mod = module_numbers(d)
    FA = (L['frame_a']['R'], L['frame_a']['t'])
    mb = mods[L['b']]
    FB = D.frame_of(mb)
    hw, ht = 0.5 * L['section']['width'], 0.5 * L['section']['thickness']
    carried, seg_rows, junction, worst = ribbon_frames(L)
    segs = []
    for s, (n0, _n1) in zip(L['centre_line'], carried):
        sol, _info = G.ribbon_segment(s, hw, ht, n0)
        if sol is not None:
            segs.append(sol)
    checks = seg_rows
    pad = L['pad']
    stop = L.get('stop_block')
    adds = rotor_adds(mod, FA, pad['r'], pad.get('outline'), stop, pad_z(mod, pad))
    pl = L['plate']
    FP = (pl['R'], pl['origin'])
    plate = G.place(G.outline_prism(pl['outline'], pl['z'][0], pl['z'][1]), FP)
    body = G.fuse_all(segs + adds + [plate])
    body = G.cut_all(body, rotor_cuts(mod, FA, pad_z(mod, pad)) + stator_end_cuts(mod, FB))
    a_idx = [m['label'] for m in D.modules(d)].index(L['a'])
    p = Part(L['name'], 'link', G.single_solid(body), a_idx + 1, a=L['a'], b=L['b'])
    p.checks['segments'] = checks
    p.checks['junctions'] = junction
    p.checks['dump_normals_off_carried_max_deg'] = worst
    p.meta['carried'] = carried
    p.meta['pad_z'] = pad_z(mod, pad)
    p.meta['stop'] = stop
    p.meta['frame_a'] = FA
    p.meta['frame_b'] = FB
    p.meta['plate_frame'] = FP
    p.skipped += ['fillets and rounds (EXO-151 elbow rounds, the pad and plate rounds): out of scope',
                  'collar: the EXO-151/183 r %.1f inside fillet where the ribbon enters the plate '
                  '(a fillet, out of scope)' % L['collar']['r'] if L.get('collar') else None,
                  'joint number labels (EXO-421): out of scope']
    p.skipped = [s for s in p.skipped if s]
    return p


# ---------------- the end link ----------------

def build_end_link(d, E):
    mod = module_numbers(d)
    FA = (E['frame_a']['R'], E['frame_a']['t'])
    stop = E.get('stop_block')
    pz = pad_z(mod, E['pad'])
    adds = rotor_adds(mod, FA, E['pad']['r'], None, stop, pz)
    mo = E['mount']
    z0, z1 = mo['z']
    block = G.place(G.polygon_prism(mo['outline_xy'], z0, z1), FA)
    body = G.fuse_all(adds + [block])
    cuts = []
    holes = list(mo.get('holes') or [])
    pin = mo.get('pin')
    for h in holes + ([pin] if pin else []):
        cuts.append(G.place(G.cylinder(h['r'], z0 - 0.5, z1 + 0.5, h['x'], h['y']), FA))
    idx = E.get('index')
    if idx:
        dep, past, hw = C.INDEX_NOTCH
        r = E['pad']['r']
        from build123d import Axis
        notch = G.box(r - dep, r + past, -hw, hw, pz[0] - 0.5, pz[1] + 0.5)
        cuts.append(G.place(notch.rotate(Axis.Z, float(idx.get('angle_deg') or 0.0)), FA))
    body = G.cut_all(body, cuts + rotor_cuts(mod, FA, pz))
    a_idx = [m['label'] for m in D.modules(d)].index(E['a'])
    p = Part(E['name'], 'end_link', G.single_solid(body), a_idx + 1, a=E['a'])
    p.meta['stop'] = stop
    p.meta['frame_a'] = FA
    p.meta['pad_z'] = pz
    p.meta['holes'] = holes
    p.meta['pin'] = pin
    p.meta['index'] = idx
    p.skipped.append('fillets, labels: out of scope')
    if 'holes' not in mo:
        p.skipped.append('flange holes, dowel pin, channels as data, index notch: this dump\'s planner '
                         '(%s) records none (gen-v3 adds them)' % D.tag(d))
    return p


def build_tool(d, E):
    T = D.tool_of(E)
    if not T:
        return None
    FA = (E['frame_a']['R'], E['frame_a']['t'])
    c = [G.frame_point(FA, q) for q in T['corners']]
    # corners are generated (sx, sy, z) with z fastest: c[0] origin, c[4] +x, c[2] +y, c[1] +z
    ex, ey, ez = G.v_sub(c[4], c[0]), G.v_sub(c[2], c[0]), G.v_sub(c[1], c[0])
    if G.v_dot(G.v_cross(ex, ey), ez) < 0:
        ex, ey = ey, ex
    x, y, z = G.v_unit(ex), G.v_unit(ey), G.v_unit(ez)
    R = [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]]
    shape = G.place(G.box(0, G.v_norm(ex), 0, G.v_norm(ey), 0, G.v_norm(ez)), (R, c[0]))
    a_idx = [m['label'] for m in D.modules(d)].index(E['a'])
    p = Part('%s tool box (reference)' % E['name'], 'tool_box', shape, a_idx + 1, a=E['a'])
    p.meta['reference'] = 'the planner\'s tool stand-in (%s), not a part to print' % T.get('why')
    p.meta['corners_world'] = c
    return p


# ---------------- modules ----------------

class StandInModule(object):
    """The module drawn from the dump's own module block: stator shell (r stator_r over
    stator_z), joint stop sector, rotor face (the profile's top band) and the actuator box.
    Solid stand-ins, the same shapes the planner's range gate uses."""

    name = 'stand-in from the dump\'s module block'

    def __init__(self, mod):
        self.mod = mod

    def bodies(self, module=None):
        """The stand-in bodies in the module frame. `module`: the dump's module record; its own
        `joint_stop` (tools/plan_dump.py writes one per module since EXO-736) is drawn when it has
        one, else the shared module block's (EXO-876)."""
        m = self.mod
        js = joint_stop_of(m, module)
        prof = [b for b in m['module_profile'] if abs(b[1]) < 1e-9]
        rz0, rz1, rr = prof[-1] if prof else (-0.4, 0.0, m['fused_top']['disk_r'])
        ab = m['actuator_box']
        return [
            ('stator', 'stator', 'stator', G.cylinder(m['stator_r'], m['stator_z'][0], m['stator_z'][1])),
            ('joint stop', 'joint_stop', 'stator', G.sector(js['lo_deg'], js['hi_deg'], js['r_in'],
                                                             js['r_out'], js['z'][0], js['z'][1])),
            ('rotor face', 'rotor', 'rotor', G.cylinder(rr, rz0, rz1)),
            ('actuator', 'actuator', 'stator', G.box(ab['x'][0], ab['x'][1], ab['y'][0], ab['y'][1],
                                                     ab['z'][0], ab['z'][1])),
        ]


def joint_stop_of(mod, module=None):
    """The joint stop of one module: the module record's own `joint_stop` when the dump carries it,
    else the shared module block's (a dump without it means the documented 15 deg block)."""
    js = (module or {}).get('joint_stop')
    return js if isinstance(js, dict) else mod['joint_stop']


class ModuleMapError(ValueError):
    """The module STEP's bodies are not all assigned to a side, or the map is malformed."""


SIDES = ('stator', 'rotor')


def load_module_map(path):
    """A module map (JSON): which imported body rides the stator side and which the rotor side,
    and whether the STEP carries the rotor screws itself. EXO-713: ownership is stated, never
    guessed from names (a 'stator_screw' went to the rotor, an 'output_shaft' to the stator).

        {"format": "exo-module-map/1",
         "bodies": {"<top-level child label>": "stator" | "rotor", ...},
         "rotor_screws_in_step": true | false}

    Every top-level child of the STEP (or the root, for a STEP of one body) must be named in
    `bodies`, and every name in `bodies` must exist in the STEP."""
    import json
    with open(path) as fh:
        m = json.load(fh)
    if not isinstance(m, dict) or m.get('format') != 'exo-module-map/1':
        raise ModuleMapError('%s: not an exo-module-map/1 file' % path)
    b = m.get('bodies')
    if not isinstance(b, dict) or not b:
        raise ModuleMapError('%s: no "bodies" mapping' % path)
    bad = sorted(k for k, v in b.items() if v not in SIDES)
    if bad:
        raise ModuleMapError('%s: bodies %s are assigned to neither "stator" nor "rotor"' % (path, bad))
    if not isinstance(m.get('rotor_screws_in_step'), bool):
        raise ModuleMapError('%s: "rotor_screws_in_step" must be true or false (does the STEP carry '
                             'the bolts that hold a link\'s pad to the rotor?)' % path)
    m['_path'] = path
    return m


class StepModule(object):
    """A real module from a STEP file in the module frame (origin = rotor face centre, z = the
    axis out of the rotor face, +Y = the connector side). Which body rides the rotor and which
    the stator comes from an explicit module map (`load_module_map`), validated against the
    STEP's bodies; nothing is decided from names."""

    def __init__(self, path, module_map=None):
        from build123d import import_step
        import hashlib
        self.path = path
        with open(path, 'rb') as fh:
            self.sha256 = hashlib.sha256(fh.read()).hexdigest()
        self.map = module_map
        self.name = 'STEP %s (sha256 %s), sides from %s' % (
            os.path.basename(path), self.sha256[:12],
            os.path.basename(module_map['_path']) if module_map else 'NO MAP')
        self.root = import_step(path)
        self.rotor_screws_in_step = bool(module_map and module_map.get('rotor_screws_in_step'))

    def groups(self):
        """[(label, [solids])] of the STEP's top-level children; the root itself when it has
        none (a STEP of one body)."""
        kids = list(getattr(self.root, 'children', []) or [])
        if len(kids) == 1 and list(getattr(kids[0], 'children', []) or []):
            kids = list(kids[0].children)
        if not kids:
            kids = [self.root]
        out = []
        for c in kids:
            lab = c.label or 'part'
            out.append((lab, [s for s in c.solids() if s.volume > 1e-6]))
        return out

    def bodies(self, module=None):
        """One body per solid of each top-level child, named by the child, on the side the map
        gives (the same STEP at every module: `module` is not read). Raises ModuleMapError when there is no map, a body is unassigned, a map name is
        not in the STEP, or the STEP holds no solid."""
        groups = self.groups()
        labels = [g[0] for g in groups]
        if not any(sols for _l, sols in groups):
            raise ModuleMapError('%s: the module STEP holds no solid' % self.path)
        if self.map is None:
            raise ModuleMapError('%s: no module map: which bodies ride the rotor is not stated; bodies: %s'
                                 % (self.path, sorted(set(labels))))
        sides = self.map['bodies']
        unassigned = sorted(set(l for l in labels if l not in sides))
        unknown = sorted(set(k for k in sides if k not in labels))
        if unassigned or unknown:
            raise ModuleMapError('%s: %s%s' % (
                os.path.basename(self.map['_path']),
                ('bodies in the STEP with no side: %s' % unassigned) if unassigned else '',
                ('%snames in the map not in the STEP: %s' % ('; ' if unassigned else '', unknown)) if unknown else ''))
        out = []
        seen = {}
        for lab, sols in groups:
            for i, sol in enumerate(sols):
                nm = '%s%s' % (lab, '' if len(sols) == 1 else '.%d' % i)
                seen[nm] = seen.get(nm, 0) + 1
                if seen[nm] > 1:
                    nm = '%s#%d' % (nm, seen[nm])
                out.append((nm, 'module_step', sides[lab], sol))
        return out


def build_modules(d, source):
    out = []
    labels = [m['label'] for m in D.modules(d)]
    for k, m in enumerate(D.modules(d)):
        F = D.frame_of(m)
        for nm, kind, side, shp in source.bodies(m):
            p = Part('%s %s' % (m['label'], nm), kind, G.place(shp, F), k if side == 'stator' else k + 1,
                     joint=m['label'], side=side)
            p.meta['frame'] = F
            out.append(p)
    return out


# ---------------- screw heads ----------------

def head_provenance(d):
    """Where the M3 head shape (O5.5 x 3.0) comes from, for this dump's generator (EXO-713:
    gen-v0 has no rangegate.py and gen-v1's has no HEAD_R; the same 2.75 x 3.0 head is
    BuildArm.V3_BOLT_HEAD_R / _H at every tag)."""
    tag = D.tag(d)
    if tag in ('gen-v0', 'gen-v1'):
        return ('M3 heads ISO 4762 O5.5 x 3.0 as the Fusion builder draws them (BuildArm.V3_BOLT_HEAD_R/H); '
                '%s\'s planner has no head model' % tag)
    return 'M3 heads O5.5 x 3.0, the planner\'s range gate model (rangegate.HEAD_R/H, %s)' % tag


def build_heads(d, links, end, rotor_heads=True, built=None):
    """Four rotor M3 heads on every BUILT rotor pad (seat to seat + HEAD_H) and three insert M3
    heads under every BUILT plate's free face. `built`: the names of the links and end link
    that built; heads of a link the builder lost are not drawn (EXO-713), and are returned in
    `skipped` with the reason. Returns (parts, skipped)."""
    mod = module_numbers(d)
    rh, ins = mod['rotor_holes'], mod['inserts']
    out, skipped = [], []
    prov = head_provenance(d)

    def ok(name):
        return built is None or name in built
    carriers = [(L['a'], (L['frame_a']['R'], L['frame_a']['t']), L['name']) for L in links
                if L['status'] == 'planned']
    if end is not None and end.get('status') == 'planned':
        carriers.append((end['a'], (end['frame_a']['R'], end['frame_a']['t']), end['name']))
    labels = [m['label'] for m in D.modules(d)]
    for a, FA, nm in (carriers if rotor_heads else []):
        if not ok(nm):
            skipped.append({'part': '%s rotor M3 heads (%s)' % (a, nm),
                            'why': 'not drawn: their carrier %s was not built' % nm})
            continue
        for i, ang in enumerate(rh['angles_deg']):
            x, y = rh['radius'] * math.cos(math.radians(ang)), rh['radius'] * math.sin(math.radians(ang))
            s = G.place(G.cylinder(C.HEAD_R, rh['seat_z'], rh['seat_z'] + C.HEAD_H, x, y), FA)
            out.append(Part('%s rotor M3 head %d (%s)' % (a, i + 1, nm), 'rotor_head', s,
                            labels.index(a) + 1, joint=a, carrier=nm, angle=ang, provenance=prov))
    mods = D.module_by_label(d)
    for L in links:
        if L['status'] != 'planned':
            continue
        if not ok(L['name']):
            skipped.append({'part': '%s insert M3 heads (%s)' % (L['b'], L['name']),
                            'why': 'not drawn: their carrier %s was not built' % L['name']})
            continue
        FB = D.frame_of(mods[L['b']])
        zf = mod['plate_z'][0]
        for i, ang in enumerate(ins['angles_deg']):
            x, y = ins['radius'] * math.cos(math.radians(ang)), ins['radius'] * math.sin(math.radians(ang))
            s = G.place(G.cylinder(C.HEAD_R, zf - C.HEAD_H, zf, x, y), FB)
            out.append(Part('%s insert M3 head %d (%s)' % (L['b'], i + 1, L['name']), 'insert_head', s,
                            labels.index(L['a']) + 1, joint=L['b'], carrier=L['name'], angle=ang,
                            provenance=prov))
    return out, skipped
