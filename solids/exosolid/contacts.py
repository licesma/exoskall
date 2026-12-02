"""Which contacts the design intends, as DATA (EXO-816): a list of part pairs, each with the
zones where their overlap is the design. The clash step (clash.py) reads only this list; no
class is decided there from a part's label or kind. The list is written beside the URDF
(`contacts.json` in the package) and into the report.

Ours (no tool knows the design). The rules that write the list:
1. two bodies of one module (stand-in, or the bodies of a module STEP): the module envelope,
   the dump's `module_profile` bands revolved about the joint axis;
2. a module's bodies against the link or end link its rotor carries: the bearing room, the
   fused top and journal room (r <= disk_r, journal_z0 .. 0 in the module frame);
3. a link or end link that has a stop block, against its module's stand-in joint stop: the
   stop block itself (the stop engaging, at a pose past the window).
Any other overlap, and the part of an intended pair's overlap outside its zones, is a finding.

A zone is a solid given in a frame (R columns, t mm, world at q = 0) and rides one body (the
body numbering of pose.py). The two revolved zones are symmetric about the joint axis, so
they are the same on the stator and the rotor side.
"""
from . import constants as C
from . import geom as G

FORMAT = 'exo-intended-contacts/1'
PAD_MM = 0.01                   # every zone is this much larger than the feature it bounds
MODULE_KINDS = ('stator', 'joint_stop', 'rotor', 'actuator', 'module_step')


def _frame(F):
    R, t = F
    return {'R': [list(map(float, r)) for r in R], 't': [float(x) for x in t]}


def bearing_room(d, label, F, body):
    ft = d['module']['fused_top']
    return {'name': 'bearing room of %s' % label, 'shape': 'cylinder', 'r': ft['disk_r'] + PAD_MM,
            'z': [ft['journal_z'][0] - PAD_MM, PAD_MM], 'frame': _frame(F), 'body': body}


def module_envelope(d, label, F, body):
    bands = [list(b) for b in d['module'].get('module_profile') or [] if b[1] > b[0] and b[2] > 0]
    if not bands:
        return None
    return {'name': 'module envelope of %s' % label, 'shape': 'revolved bands',
            'bands_z0_z1_r': [[z0 - PAD_MM, z1 + PAD_MM, r + PAD_MM] for z0, z1, r in bands],
            'frame': _frame(F), 'body': body}


def stop_block(part):
    st = part.meta.get('stop')
    if not st:
        return None
    return {'name': 'stop block of %s' % part.name, 'shape': 'sector',
            'deg': [st['centre_deg'] - st['half_deg'] - 0.05, st['centre_deg'] + st['half_deg'] + 0.05],
            'r': [st['r_in'] - PAD_MM, st['r_out'] + PAD_MM],
            'z': [st['z'][0] - PAD_MM, st['z'][1] + C.JOIN_OVERLAP + PAD_MM],
            'frame': _frame(part.meta['frame_a']), 'body': part.body}


def intended(d, parts):
    """The intended contacts of this build: [{'a', 'b', 'zones': [zone], 'rule'}]."""
    labels = [m['label'] for m in d['modules']]
    frames = dict((m['label'], (m['R'], m['t'])) for m in d['modules'])
    by_joint = {}
    for p in parts:
        if p.kind in MODULE_KINDS:
            by_joint.setdefault(p.meta['joint'], []).append(p)
    out = []
    for lab, ps in by_joint.items():
        env = module_envelope(d, lab, frames[lab], labels.index(lab))
        if env is None:
            continue
        for i in range(len(ps)):
            for j in range(i + 1, len(ps)):
                out.append({'a': ps[i].name, 'b': ps[j].name, 'zones': [env],
                            'rule': 'two bodies of one module: inside its envelope'})
    for L in parts:
        if L.kind not in ('link', 'end_link'):
            continue
        lab = L.meta['a']
        room = bearing_room(d, lab, frames[lab], labels.index(lab))
        stop = stop_block(L)
        for p in by_joint.get(lab, []):
            if p.kind == 'joint_stop':
                if stop is None:
                    continue                # no stop block on this carrier: nothing may touch the stop
                out.append({'a': L.name, 'b': p.name, 'zones': [stop],
                            'rule': 'the link\'s stop block against its module\'s joint stop: the stop engaging'})
            else:
                out.append({'a': L.name, 'b': p.name, 'zones': [room],
                            'rule': 'the module that carries the link: inside the bearing room'})
    return out


def zone_solid(z):
    """The zone as a build123d solid in world at q = 0."""
    if z['shape'] == 'cylinder':
        s = G.cylinder(z['r'], z['z'][0], z['z'][1])
    elif z['shape'] == 'revolved bands':
        s = None
        for z0, z1, r in z['bands_z0_z1_r']:
            c = G.cylinder(r, z0, z1)
            s = c if s is None else s.fuse(c)
        s = s.clean()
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
