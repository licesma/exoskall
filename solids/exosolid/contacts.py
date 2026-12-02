"""Which contacts the design intends, as DATA (EXO-816, EXO-876): a list of part pairs, each with
what its overlap may be by design. The clash step (clash.py) reads only this list: the verdict and
the class name come from the entry (a zone's `class`, the entry's `allowance_mm3`), never from a
part's kind or a zone's name. The list is written beside the URDF (`contacts.json` in the package)
and into the report.

Ours (no tool knows the design). The rules that write the list:
1. two bodies of one module (stand-in, or the bodies of a module STEP): the overlap the module's
   own bodies have by construction, measured by manifold3d on the bodies as the module source
   defines them (the dump's module block for the stand-in, the STEP otherwise), at q = 0, plus a
   stated tolerance (`allowance_mm3`, `tolerance_mm3`); 0 where they only touch;
2. a link or end link against each body of the module its rotor carries: two zones no larger than
   the link's own material that sits in the module: its journal and fused top (the revolved
   profile the builder draws, from the dump's `fused_top`), class `intended`, and its stop block,
   class `stop contact` (the stop engaging, at a pose past the window).
Any other overlap, and the part of an intended pair's overlap outside its zones and allowance, is
a finding. Module bodies are the parts the module source placed (`side` stator or rotor and
`joint`), whatever their kind.

A zone is a solid given in a frame (R columns, t mm, world at q = 0) and rides one body (the
body numbering of pose.py); every zone is PAD_MM larger than the feature it bounds (0.05 deg at a
stop block's angular edges).
"""
import math

from . import constants as C
from . import geom as G

FORMAT = 'exo-intended-contacts/2'
PAD_MM = 0.01                   # every zone is this much larger than the feature it bounds
ALLOW_TOL_MM3 = 0.01            # the tolerance on a module pair's own overlap
SIDES = ('stator', 'rotor')


def _frame(F):
    R, t = F
    return {'R': [list(map(float, r)) for r in R], 't': [float(x) for x in t]}


def journal_top(d, part, body):
    """The link's journal and fused top (BuildArmGen._rotor_adds' revolved profile and journal,
    above the centre hole), PAD_MM larger, in frame A: an (r, z) polygon revolved about z."""
    ft, p = d['module']['fused_top'], PAD_MM
    sh_z, disk_r, jr = ft['disk_z'][0], ft['disk_r'], ft['journal_r']
    chamfer_z = sh_z + (disk_r - C.TOP_SHOULDER_R)
    k = p * (math.sqrt(2.0) - 1.0)            # the 45 deg chamfer moved out by p
    rz = [(C.TOP_CENTRE_R - p, ft['journal_z'][0] - p), (jr + p, ft['journal_z'][0] - p), (jr + p, sh_z - p),
          (C.TOP_SHOULDER_R + k, sh_z - p), (disk_r + p, chamfer_z - k), (disk_r + p, p), (C.TOP_CENTRE_R - p, p)]
    return {'name': 'journal and fused top of %s' % part.name, 'class': 'intended', 'shape': 'revolved polygon',
            'rz': [list(x) for x in rz], 'frame': _frame(part.meta['frame_a']), 'body': body}


def stop_block(part):
    st = part.meta.get('stop')
    if not st:
        return None
    return {'name': 'stop block of %s' % part.name, 'class': 'stop contact', 'shape': 'sector',
            'deg': [st['centre_deg'] - st['half_deg'] - 0.05, st['centre_deg'] + st['half_deg'] + 0.05],
            'r': [st['r_in'] - PAD_MM, st['r_out'] + PAD_MM],
            'z': [st['z'][0] - PAD_MM, st['z'][1] + C.JOIN_OVERLAP + PAD_MM],
            'frame': _frame(part.meta['frame_a']), 'body': part.body}


def module_allowances(d, source):
    """{label: {frozenset((name a, name b)): overlap mm3}}: the overlap of every two bodies of
    each module as the module source defines them (module frame, q = 0), by manifold3d. A STEP
    source gives the same bodies at every module (measured once)."""
    from . import meshes as MS
    from . import parts as P
    out, vols = {}, None
    for m in d['modules']:
        if vols is None or isinstance(source, P.StandInModule):     # the stand-in's stop is per module
            bodies = source.bodies(m)
            ms = [MS.manifold_of(b[3])[0] for b in bodies]
            vols = dict((frozenset((bodies[i][0], bodies[j][0])), max(0.0, (ms[i] ^ ms[j]).volume()))
                        for i in range(len(bodies)) for j in range(i + 1, len(bodies)))
        out[m['label']] = dict((frozenset('%s %s' % (m['label'], n) for n in k), v) for k, v in vols.items())
    return out


def intended(d, parts, source=None):
    """The intended contacts of this build: [{'a', 'b', 'rule', 'zones': [zone], 'allowance_mm3',
    'tolerance_mm3'}]. `source`: the module source the parts were built from (default the stand-in
    from the dump's module block)."""
    if source is None:
        from . import parts as P
        source = P.StandInModule(P.module_numbers(d))
    labels = [m['label'] for m in d['modules']]
    by_joint = {}
    for p in parts:
        if p.meta.get('side') in SIDES and p.meta.get('joint') in labels:
            by_joint.setdefault(p.meta['joint'], []).append(p)
    allow = module_allowances(d, source) if by_joint else {}
    out = []
    for lab, ps in by_joint.items():
        for i in range(len(ps)):
            for j in range(i + 1, len(ps)):
                v = allow.get(lab, {}).get(frozenset((ps[i].name, ps[j].name)), 0.0)
                out.append({'a': ps[i].name, 'b': ps[j].name, 'zones': [], 'allowance_mm3': v,
                            'tolerance_mm3': ALLOW_TOL_MM3, 'class': 'intended',
                            'rule': 'two bodies of one module: their own overlap by construction, measured on the '
                                    'module\'s bodies at q = 0'})
    for L in parts:
        if L.kind not in ('link', 'end_link'):
            continue
        lab = L.meta['a']
        zones = [journal_top(d, L, labels.index(lab) + 1)] + [z for z in [stop_block(L)] if z]
        for p in by_joint.get(lab, []):
            out.append({'a': L.name, 'b': p.name, 'zones': zones, 'allowance_mm3': 0.0, 'tolerance_mm3': 0.0,
                        'rule': 'the module that carries the link: its journal and fused top in the module; its stop '
                                'block against the module (the stop engaging)'})
    return out


def zone_solid(z):
    """The zone as a build123d solid in world at q = 0."""
    if z['shape'] == 'revolved polygon':
        s = G.revolved_profile(z['rz'])
    elif z['shape'] == 'sector':
        a0, a1 = z['deg']
        s = G.sector(a0, a1, z['r'][0], z['r'][1], z['z'][0], z['z'][1])
    else:
        raise ValueError('zone shape %r' % z['shape'])
    return G.place(s, (z['frame']['R'], z['frame']['t']))


def by_pair(entries):
    """{frozenset((a, b)): entry}; a pair named twice is an error of the list."""
    out = {}
    for e in entries:
        k = frozenset((e['a'], e['b']))
        if k in out:
            raise ValueError('intended contact %s x %s listed twice' % (e['a'], e['b']))
        out[k] = e
    return out


def describe(entries):
    """One line per rule, for the report."""
    n = {}
    for e in entries:
        n[e['rule']] = n.get(e['rule'], 0) + 1
    return ['%d pairs: %s' % (v, k) for k, v in sorted(n.items())]
