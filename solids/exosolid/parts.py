"""The parts of one arm, built from a plan dump as B-rep solids in WORLD at q = 0.

One part per link (ribbon, rotor pad, link stop, fused top, landing plate, then the cuts:
the same operations in the same order as BuildArmGen.build_link, fillets and labels left
out), one per end link, one tool box (reference body), and per module the stand-in bodies
the dump's module block defines (stator, joint stop, rotor face, actuator), plus the screw
heads the planner models. Every number comes from the dump first; constants.py lists the
ones taken from the pure-Python modules.
"""
import math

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

def rotor_adds(mod, FA, pad_r, pad_segs, stop):
    """Pad disk (or the plan's chord outline), link stop block, fused top (shoulder and 45 deg
    chamfer, revolved) and journal, in frame A. BuildArmGen._rotor_adds."""
    pad_z = [0.0, max(mod['pad_t'], mod['rotor_pad_t'])]
    pad = (G.outline_prism(pad_segs, pad_z[0], pad_z[1]) if pad_segs
           else G.cylinder(pad_r, pad_z[0], pad_z[1]))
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


def rotor_cuts(mod, FA):
    """Four M3 holes, the centre hole, the boss recess, four head counterbores, eight register
    sockets, in frame A. BuildArmGen._rotor_cuts (the head flat is drawn only when the rotor
    pad is thinner than the ribbon; never in these dumps)."""
    rh = mod['rotor_holes']
    z_lo = mod['fused_top']['journal_z'][0] - C.CUT_EPS
    z_hi = max(mod['pad_t'], mod['rotor_pad_t']) + C.CUT_EPS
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

def build_link(d, L, mods):
    """A planned link as one solid (or a part that says why it is not one)."""
    mod = module_numbers(d)
    FA = (L['frame_a']['R'], L['frame_a']['t'])
    mb = mods[L['b']]
    FB = D.frame_of(mb)
    hw, ht = 0.5 * L['section']['width'], 0.5 * L['section']['thickness']
    segs, checks = [], []
    for s in L['centre_line']:
        sol, ck = G.ribbon_segment(s, hw, ht)
        segs.append(sol)
        checks.append(dict(ck, type=s['type']))
    junction = []
    cl = L['centre_line']
    for s0, s1 in zip(cl, cl[1:]):
        junction.append({'gap_mm': G.v_norm(G.v_sub(s0['p1'], s1['p0'])),
                         'n_jump_deg': G.angle_deg(s0['n1'], s1['n0'])})
    pad = L['pad']
    stop = L.get('stop_block')
    adds = rotor_adds(mod, FA, pad['r'], pad.get('outline'), stop)
    pl = L['plate']
    FP = (pl['R'], pl['origin'])
    plate = G.place(G.outline_prism(pl['outline'], pl['z'][0], pl['z'][1]), FP)
    body = G.fuse_all(segs + adds + [plate])
    body = G.cut_all(body, rotor_cuts(mod, FA) + stator_end_cuts(mod, FB))
    a_idx = [m['label'] for m in D.modules(d)].index(L['a'])
    p = Part(L['name'], 'link', G.single_solid(body), a_idx + 1, a=L['a'], b=L['b'])
    p.checks['segments'] = checks
    p.checks['junctions'] = junction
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
    adds = rotor_adds(mod, FA, E['pad']['r'], None, stop)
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
        notch = G.box(r - dep, r + past, -hw, hw, -0.5, mod['rotor_pad_t'] + 0.5)
        cuts.append(G.place(notch.rotate(Axis.Z, float(idx.get('angle_deg') or 0.0)), FA))
    body = G.cut_all(body, cuts + rotor_cuts(mod, FA))
    a_idx = [m['label'] for m in D.modules(d)].index(E['a'])
    p = Part(E['name'], 'end_link', G.single_solid(body), a_idx + 1, a=E['a'])
    p.meta['stop'] = stop
    p.meta['frame_a'] = FA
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

    def bodies(self):
        m = self.mod
        js = m['joint_stop']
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


class StepModule(object):
    """A real module from a STEP file in the module frame (origin = rotor face centre, z = the
    axis out of the rotor face, +Y = the connector side). Leaves whose name matches
    `rotor_names` ride on the rotor; everything else on the stator."""

    rotor_names = ('inner', 'bottom', 'bolt', 'nut', 'screw', 'rotor')

    def __init__(self, path):
        from build123d import import_step
        self.path = path
        self.name = 'STEP %s' % path
        self.root = import_step(path)

    def bodies(self):
        """One body per solid of each top-level child (a child's solids() carries its own
        sub-assembly placements), named by the child."""
        out = []
        kids = list(getattr(self.root, 'children', []) or [])
        if len(kids) == 1 and list(getattr(kids[0], 'children', []) or []):
            kids = list(kids[0].children)
        seen = {}
        for c in kids:
            lab = c.label or 'part'
            side = 'rotor' if any(k in lab.lower() for k in self.rotor_names) else 'stator'
            sols = [s for s in c.solids() if s.volume > 1e-6]
            for i, sol in enumerate(sols):
                nm = '%s%s' % (lab, '' if len(sols) == 1 else '.%d' % i)
                seen[nm] = seen.get(nm, 0) + 1
                if seen[nm] > 1:
                    nm = '%s#%d' % (nm, seen[nm])
                out.append((nm, 'module_step', side, sol))
        return out


def build_modules(d, source):
    out = []
    labels = [m['label'] for m in D.modules(d)]
    for k, m in enumerate(D.modules(d)):
        F = D.frame_of(m)
        for nm, kind, side, shp in source.bodies():
            p = Part('%s %s' % (m['label'], nm), kind, G.place(shp, F), k if side == 'stator' else k + 1,
                     joint=m['label'], side=side)
            p.meta['frame'] = F
            out.append(p)
    return out


# ---------------- screw heads (the planner's own, rangegate) ----------------

def build_heads(d, links, end, rotor_heads=True):
    """Four rotor M3 heads on every planned rotor pad (seat to seat + HEAD_H) and three insert
    M3 heads under every planned plate's free face, as the planner's range gate models them."""
    mod = module_numbers(d)
    rh, ins = mod['rotor_holes'], mod['inserts']
    out = []
    carriers = [(L['a'], (L['frame_a']['R'], L['frame_a']['t']), L['name']) for L in links
                if L['status'] == 'planned']
    if end is not None and end.get('status') == 'planned':
        carriers.append((end['a'], (end['frame_a']['R'], end['frame_a']['t']), end['name']))
    labels = [m['label'] for m in D.modules(d)]
    for a, FA, nm in (carriers if rotor_heads else []):
        for i, ang in enumerate(rh['angles_deg']):
            x, y = rh['radius'] * math.cos(math.radians(ang)), rh['radius'] * math.sin(math.radians(ang))
            s = G.place(G.cylinder(C.HEAD_R, rh['seat_z'], rh['seat_z'] + C.HEAD_H, x, y), FA)
            out.append(Part('%s rotor M3 head %d (%s)' % (a, i + 1, nm), 'rotor_head', s,
                            labels.index(a) + 1, joint=a, carrier=nm, angle=ang))
    mods = D.module_by_label(d)
    for L in links:
        if L['status'] != 'planned':
            continue
        FB = D.frame_of(mods[L['b']])
        zf = mod['plate_z'][0]
        for i, ang in enumerate(ins['angles_deg']):
            x, y = ins['radius'] * math.cos(math.radians(ang)), ins['radius'] * math.sin(math.radians(ang))
            s = G.place(G.cylinder(C.HEAD_R, zf - C.HEAD_H, zf, x, y), FB)
            out.append(Part('%s insert M3 head %d (%s)' % (L['b'], i + 1, L['name']), 'insert_head', s,
                            labels.index(L['a']) + 1, joint=L['b'], carrier=L['name'], angle=ang))
    return out
