"""The planned arm as rigid bodies of convex proxies at the home pose (world millimetres).

`Model(dump, urdf, entry)` builds, from the plan dump's GEOMETRY only:
  * per module i (body i, the stator side): its stator (solid cylinder), its actuator (the
    XL330 box) and its joint stop (15 deg sector), all with the checker's own dimensions
    (checker.common.module.DOC_MODULE; the dump's module record is never read here);
  * per planned link, on body ia + 1 (the rotor of the module its pad sits on): the rotor side
    (pad as annular pieces round the bore, cut by the pad chord when it has an outline; the
    fused top; the link stop; the four rotor M3 heads), the swept ribbon (checker.common.ribbon,
    starting where its centre line leaves the bore), the landing plate (outline simplified to
    OUTLINE_TOL_MM less the actuator opening, convex pieces) and the three insert M3 heads under
    the plate;
  * the end link (gen-v2 on), when planned and on a rotor: the rotor side of a link plus its
    mount block (the dumped convex pieces over the mount's z range).
A link is placed by MEASURED geometry, not by its labels a / b (`locate`): its pad on the
module whose frame its frame_a coincides with, its plate under the module whose origin and
axis its plate frame coincides with. Module axis directions are measured too: module z signed
to agree with the URDF axis of the corpus joint in the same place.

Pairs meant to touch are listed explicitly in `exempt` (a link's fused top inside its own
module's stator, actuator and joint stop; its link stop against that joint stop); nothing else
is exempt, and nothing is exempted for touching at home.

Kinematics: `body_T(q)` is the device's own product of exponentials (q in URDF radians, one per
module). Collision queries: `pair_hits` (parts of two bodies), `collides` (any pair of bodies at
a configuration in degrees), `envelope_hits` (a probe solid against every part).

Ported unchanged from scorer-3 (tools/score_arm.py at df7949b): class `Model` (with its methods
locate, opening_quad, _build, _rotor_side, _end_link, link_module, _label_index, body_T,
pair_hits, _part_hit), function `envelope_hits`, and `Workspace.collides` as `collides`.
Added (not in scorer-3): `points`, `add_part` (planted-fault tests add a part, as the scorer's
tests did by hand) and `LOCATE_TOL_MM` / `PLATE_AXIS_TOL_DEG` naming the two placement
tolerances (scorer-3 used its rule 1 constant CONNECT_TOL_MM = 1e-3 and an inline 1 deg).
EXO-653: `axis_sign` (the measured sign per module, `axis_sign_source` 'measured', or
'declared' for a module beyond the corpus joints).
"""
import math

from .collision import Prim, Placed, gjk, prims_overlap
from .geometry2d import clip_halfplane, convex_pieces, ensure_ccw, simplify_ring
from .kinematics import body_transforms
from .module import DOC_BORE_R, DOC_MODULE, DOC_RECESS_R, M3_HEAD_H, M3_HEAD_R
from .proxies import (OUTLINE_TOL_MM, Part, annulus_pieces, face_point, plate_pieces,
                      sector_pieces)
from .ribbon import bore_skip, ribbon_pieces
from .transforms import col, dot, frame_of, mul, norm, sub, xf

LOCATE_TOL_MM = 1e-3          # a link's frame_a (plate origin) within this of a module's frame
                              # origin places its pad (plate) on that module
PLATE_AXIS_TOL_DEG = 1.0      # ... with the plate normal within this of the module axis


class Model(object):
    """Bodies, parts and primitives of one plan at its home pose (world mm).

    Module dimensions are the checker's own (DOC_MODULE, from .knuth/docs/exo-joint.md); the
    dump's module record is only cross-checked (checker.common.module.module_differences). A
    link is placed by its measured geometry, not by its labels: its pad on the module whose
    frame its `frame_a` coincides with, its plate under the module whose origin and axis its
    plate frame coincides with. Axis signs are measured (module z against the URDF axis of the
    corpus joint in the same place). Source: score_arm.Model."""

    def __init__(self, dump, urdf, entry):
        self.dump, self.urdf, self.entry = dump, urdf, entry
        self.M = DOC_MODULE
        self.mods = dump['modules']
        self.n = len(self.mods)
        self.frames = [frame_of(m) for m in self.mods]
        names = list(entry['arm_joints'])
        self.axis = []
        self.axis_sign, self.axis_sign_source = [], []
        for i, F in enumerate(self.frames):
            zt = col(F[0], 2)
            if i < len(names) and names[i] in urdf.joints:
                _T, ua = urdf.joint_frame(names[i], {})
                sgn = 1.0 if dot(zt, ua) >= 0.0 else -1.0
                self.axis_sign_source.append('measured')
            else:
                sgn = float(self.mods[i]['axis_sign'])
                self.axis_sign_source.append('declared')
            self.axis_sign.append(int(sgn))
            self.axis.append(mul(zt, sgn))
        self.points = [F[1] for F in self.frames]     # a point on each axis line (module origin)
        self.links = dump['links']
        self.link_parts = {}
        self.attach = {}
        self.notes = []
        self.parts = []
        self.body_parts = [[] for _ in range(self.n + 1)]
        self.exempt = set()
        self._build()

    def _add(self, part):
        if part.prims:
            self.parts.append(part)
            self.body_parts[part.body].append(part)
        return part

    def add_part(self, part):
        """Add a part after the build (planted-fault tests: a strut, a probe) and refresh the
        body bounding spheres. Not in scorer-3, whose tests did the same by hand."""
        self._add(part)
        self.p_names = [p.name for p in self.parts]
        self._body_spheres()
        return part

    def locate(self, L):
        """(module index of the pad, module index of the plate), each None when the link's
        geometry does not sit on a module. Measured; the labels a and b are not read.
        Source: score_arm.Model.locate."""
        ia = ib = None
        fa = L.get('frame_a')
        if fa:
            R = tuple(tuple(float(v) for v in r) for r in fa['R'])
            tt = tuple(float(v) for v in fa['t'])
            for i, F in enumerate(self.frames):
                if norm(sub(tt, F[1])) <= LOCATE_TOL_MM and all(
                        dot(col(R, k), col(F[0], k)) >= 1.0 - 1e-9 for k in range(3)):
                    ia = i
                    break
        P = L.get('plate')
        if P and P.get('R') is not None and P.get('origin') is not None:
            PR = tuple(tuple(float(v) for v in r) for r in P['R'])
            PO = tuple(float(v) for v in P['origin'])
            for j, F in enumerate(self.frames):
                if norm(sub(PO, F[1])) <= LOCATE_TOL_MM and \
                        dot(col(PR, 2), col(F[0], 2)) >= math.cos(math.radians(
                            PLATE_AXIS_TOL_DEG)):
                    ib = j
                    break
        return ia, ib

    def opening_quad(self, FB, PR, PO, z):
        """The actuator opening (XL330 box plus the opening margin) of module b projected along
        its axis onto the plate face z (plate frame). Source: score_arm.Model.opening_quad."""
        box = self.M['actuator_box']
        mo = self.M['opening_margin']
        ox = (box['x'][0] - mo, box['x'][1] + mo)
        oy = (box['y'][0] - mo, box['y'][1] + mo)
        return [face_point(FB, PR, PO, (x, y), z) for x, y in
                ((ox[0], oy[0]), (ox[1], oy[0]), (ox[1], oy[1]), (ox[0], oy[1]))]

    def _build(self):
        M = self.M
        sz0, sz1 = M['stator_z']
        box = M['actuator_box']
        js = M['joint_stop']
        tops = {}
        for i, m in enumerate(self.mods):
            F = self.frames[i]
            lab = m['label']
            body = i
            st_part = self._add(Part('%s.stator' % lab, body, [Prim(
                'cyl', (M['stator_r'], sz0, sz1), F[0], F[1])], i, 'stator'))
            st_part.sym_axis = i
            cx = ((box['x'][0] + box['x'][1]) / 2.0, (box['y'][0] + box['y'][1]) / 2.0,
                  (box['z'][0] + box['z'][1]) / 2.0)
            hx = ((box['x'][1] - box['x'][0]) / 2.0, (box['y'][1] - box['y'][0]) / 2.0,
                  (box['z'][1] - box['z'][0]) / 2.0)
            self._add(Part('%s.xl330' % lab, body, [Prim('box', hx, F[0], xf(F, cx))], i,
                           'xl330'))
            mid = (js['lo_deg'] + js['hi_deg']) / 2.0
            half = (js['hi_deg'] - js['lo_deg']) / 2.0
            self._add(Part('%s.joint_stop' % lab, body, [
                Prim('prism', pc, F[0], F[1]) for pc in
                sector_pieces(mid, half, js['r_in'], js['r_out'], js['z'][0], js['z'][1])],
                i, 'joint_stop'))
        ins = M['inserts']
        used = set()
        for L in self.links:
            if L['status'] != 'planned':
                continue
            ia, ib = self.locate(L)
            if ia is None and L.get('frame_a') is None:
                # an old dump without frame_a: the label is all there is (stated)
                ia = self._label_index(L['a'])
                self.notes.append('%s placed by its label: no frame_a in the dump' % L['name'])
            self.attach[id(L)] = (ia, ib)
            if ia is None:
                self.notes.append('%s is on no module rotor: not modelled' % L['name'])
                continue
            body = ia + 1
            FA = self.frames[ia]
            FB = self.frames[ib] if ib is not None else None
            name = L['name']
            if name in used:
                name = '%s#%d' % (name, len(used))
            used.add(name)
            first_part = len(self.parts)
            tops[ia] = self._rotor_side(name, ia, body, L, FA)
            rib = [Prim('box', h, R, c) for (c, R, h, _si) in
                   ribbon_pieces(L, skip_start=bore_skip(L, FA))]
            self._add(Part('%s.ribbon' % name, body, rib, ia, 'ribbon'))
            P = L['plate']
            PR = tuple(tuple(float(v) for v in row) for row in P['R'])
            PO = tuple(float(v) for v in P['origin'])
            poly = ensure_ccw(simplify_ring([tuple(p) for p in P['outline_xy']],
                                            OUTLINE_TOL_MM))
            pieces = None
            if FB is not None:
                zm = (P['z'][0] + P['z'][1]) / 2.0
                pieces, ok = plate_pieces(poly, self.opening_quad(FB, PR, PO, zm))
                if not ok:
                    self.notes.append('%s: the opening could not be cut from the plate '
                                      'outline; plate kept solid' % name)
                    pieces = None
            if pieces is None:
                pieces = convex_pieces(poly)
            self._add(Part('%s.plate' % name, body,
                           [Prim('prism', (pc, P['z'][0], P['z'][1]), PR, PO)
                            for pc in pieces], ib, 'plate'))
            if FB is not None:
                ih = []
                fz = min(P['z'])
                for a in ins['angles_deg']:
                    hc = (ins['radius'] * math.cos(math.radians(a)),
                          ins['radius'] * math.sin(math.radians(a)), 0.0)
                    ih.append(Prim('cyl', (M3_HEAD_R, fz - M3_HEAD_H, fz), FB[0], xf(FB, hc)))
                self._add(Part('%s.insert_heads' % name, body, ih, ib, 'insert_heads'))
            self.link_parts[id(L)] = self.parts[first_part:]
        self._end_link(tops)
        # joint-internal pairs that are MEANT to touch, listed explicitly (nothing else is
        # exempt, and nothing is exempted for touching at the home pose):
        #   the rotor's fused top / journal inside its own stator, actuator and stop rim
        #   (the bearing seat; the proxies model the stator as a solid cylinder), and
        #   the link stop against the joint stop of the same joint (the designated stop).
        for i, m in enumerate(self.mods):
            lab = m['label']
            top = tops.get(i)
            if top is not None:
                for role in ('stator', 'xl330', 'joint_stop'):
                    self.exempt.add(frozenset((top.name, '%s.%s' % (lab, role))))
                self.exempt.add(frozenset((top.name.replace('.top', '.stop'),
                                           '%s.joint_stop' % lab)))
        self.exempt_list = sorted(' x '.join(sorted(e)) for e in self.exempt)
        self.p_names = [p.name for p in self.parts]
        self._body_spheres()

    def _body_spheres(self):
        """A bounding sphere per body at home (None for a body without parts)."""
        self.body_sphere = []
        for parts in self.body_parts:
            if not parts:
                self.body_sphere.append(None)
                continue
            c = (sum(p.c[0] for p in parts) / len(parts), sum(p.c[1] for p in parts) / len(parts),
                 sum(p.c[2] for p in parts) / len(parts))
            self.body_sphere.append((c, max(norm(sub(p.c, c)) + p.r for p in parts)))

    def _rotor_side(self, name, ia, body, L, FA):
        """The parts a link (or the end link) puts on module ia's rotor: the pad (annular
        pieces round the bore, cut by its chord), the fused top, the link stop, the four
        rotor M3 heads. Returns the top. Source: score_arm.Model._rotor_side."""
        M = self.M
        rh, ft = M['rotor_holes'], M['fused_top']
        pz0, pz1 = L['pad']['z']
        clip_poly = None
        if L['pad'].get('outline_xy'):
            clip_poly = ensure_ccw(simplify_ring([tuple(p) for p in L['pad']['outline_xy']],
                                                 OUTLINE_TOL_MM))
        pad = []
        for pc, z0, z1 in annulus_pieces(DOC_BORE_R, float(L['pad']['r']) + (
                0.5 if clip_poly else 0.0), pz0, pz1):
            if clip_poly:
                for k in range(len(clip_poly)):
                    a, b = clip_poly[k], clip_poly[(k + 1) % len(clip_poly)]
                    nx, ny = -(b[1] - a[1]), b[0] - a[0]
                    pc = clip_halfplane(pc, nx, ny, nx * a[0] + ny * a[1]) if pc else []
                if not pc:
                    continue
            pad.append(Prim('prism', (ensure_ccw(pc), z0, z1), FA[0], FA[1]))
        pp = self._add(Part('%s.pad' % name, body, pad, ia, 'pad'))
        if not clip_poly:
            pp.sym_axis = ia
        top = [Prim('prism', pc, FA[0], FA[1]) for pc in
               annulus_pieces(DOC_BORE_R, ft['disk_r'], ft['disk_z'][0], ft['disk_z'][1])]
        top += [Prim('prism', pc, FA[0], FA[1]) for pc in
                annulus_pieces(DOC_RECESS_R, ft['journal_r'], ft['journal_z'][0],
                               ft['journal_z'][1])]
        tp = self._add(Part('%s.top' % name, body, top, ia, 'top'))
        tp.sym_axis = ia
        sb = L.get('stop_block')
        if sb:
            self._add(Part('%s.stop' % name, body, [
                Prim('prism', pc, FA[0], FA[1]) for pc in
                sector_pieces(sb['centre_deg'], sb['half_deg'], sb['r_in'], sb['r_out'],
                              sb['z'][0], sb['z'][1])], ia, 'link_stop'))
        heads = []
        for a in rh['angles_deg']:
            hc = (rh['radius'] * math.cos(math.radians(a)),
                  rh['radius'] * math.sin(math.radians(a)), 0.0)
            heads.append(Prim('cyl', (M3_HEAD_R, rh['seat_z'], rh['seat_z'] + M3_HEAD_H),
                              FA[0], xf(FA, hc)))
        self._add(Part('%s.rotor_heads' % name, body, heads, ia, 'rotor_heads'))
        return tp

    def _end_link(self, tops):
        """The end link (gen-v2 on): on the rotor its frame_a sits on, by measured geometry,
        the rotor side of a link plus its mount block (prism pieces in that module's frame).
        Sets `end_link` (the dumped record) and `end_attach` (its module index), else None.
        Source: score_arm.Model._end_link."""
        E = self.dump.get('end_link')
        self.end_link, self.end_attach = None, None
        if not E or E.get('status') != 'planned':
            return
        ia, _ib = self.locate(dict(E, plate=None))
        if ia is None:
            self.notes.append('%s is on no module rotor: not modelled' % E.get('name'))
            return
        self.end_link, self.end_attach = E, ia
        FA = self.frames[ia]
        name = E.get('name') or 'end_link'
        first = len(self.parts)
        tops[ia] = self._rotor_side(name, ia, ia + 1, E, FA)
        mo = E.get('mount') or {}
        if mo.get('pieces_xy'):
            z0, z1 = min(mo['z']), max(mo['z'])
            self._add(Part('%s.mount' % name, ia + 1, [
                Prim('prism', (ensure_ccw([tuple(p) for p in pc]), z0, z1), FA[0], FA[1])
                for pc in mo['pieces_xy'] if len(pc) >= 3], ia, 'mount'))
        self.link_parts[id(E)] = self.parts[first:]

    def link_module(self, L):
        """The measured (pad module, plate module) of a link, or (None, None).
        Source: score_arm.Model.link_module."""
        return self.attach.get(id(L), (None, None))

    def _label_index(self, lab):
        for i, m in enumerate(self.mods):
            if m['label'] == lab:
                return i
        raise KeyError(lab)

    # -- kinematics of the exo: product of exponentials on its own module axes --
    def body_T(self, q):
        """q: URDF angles (rad), one per module. Returns the transform of every body.
        Source: score_arm.Model.body_T (checker.common.kinematics.body_transforms)."""
        return body_transforms(self.axis, self.points, q)

    def pair_hits(self, bi, bj, Ts, first_only=False):
        """Colliding part pairs [(part a, part b, (prim a, prim b))] between bodies bi and bj
        at body transforms Ts, exempt pairs skipped. Source: score_arm.Model.pair_hits."""
        sa, sb = self.body_sphere[bi], self.body_sphere[bj]
        if sa is None or sb is None:
            return []
        Ti, Tj = Ts[bi], Ts[bj]
        ca, cb = xf(Ti, sa[0]), xf(Tj, sb[0])
        if norm(sub(ca, cb)) > sa[1] + sb[1]:
            return []
        hits = []
        pcs_b = [(p, xf(Tj, p.c)) for p in self.body_parts[bj]]
        for pa in self.body_parts[bi]:
            ca = xf(Ti, pa.c)
            for pb, cb in pcs_b:
                if norm(sub(ca, cb)) > pa.r + pb.r:
                    continue
                if frozenset((pa.name, pb.name)) in self.exempt:
                    continue
                hit = self._part_hit(pa, Ti, pb, Tj)
                if hit is not None:
                    hits.append((pa, pb, hit))
                    if first_only:
                        return hits
        return hits

    @staticmethod
    def _part_hit(pa, Ti, pb, Tj):
        """The first overlapping (prim of pa, prim of pb), or None. Source:
        score_arm.Model._part_hit."""
        cbs = [(q, xf(Tj, q.c)) for q in pb.prims]
        for p in pa.prims:
            cp = xf(Ti, p.c)
            for q, cq in cbs:
                if norm(sub(cp, cq)) > p.r + q.r:
                    continue
                if prims_overlap(p, Ti, q, Tj):
                    return (p, q)
        return None


def collides(model, qd, skip_adjacent=False, hint=None):
    """Does the device collide with itself at qd (URDF degrees, one per module)? Every pair of
    bodies is tested (neighbouring bodies left out with `skip_adjacent`). `hint` is an optional
    caller-owned one-element list holding the body pair that collided last: it is tried first
    and updated, a speed-up only (the answer does not depend on it). Source:
    score_arm.Workspace.collides (its `_last_pair` attribute is the hint)."""
    Ts = model.body_T([math.radians(v) for v in qd])
    n = model.n
    pairs = [(i, j) for i in range(n + 1) for j in range(i + 1 + (1 if skip_adjacent else 0),
                                                          n + 1)]
    last = hint[0] if hint else None
    if last in pairs:                       # the pair that collided last, first
        pairs.remove(last)
        pairs.insert(0, last)
    for pr in pairs:
        if model.pair_hits(pr[0], pr[1], Ts, first_only=True):
            if hint is not None:
                if hint:
                    hint[0] = pr
                else:
                    hint.append(pr)
            return True
    return False


def envelope_hits(model, env, T_env, skip, Ts):
    """Names of the parts (not in `skip`) that a probe primitive `env`, moved by T_env, meets
    with the bodies at transforms Ts; each part's eroded primitives are tested against the
    probe as it is. Source: score_arm.envelope_hits."""
    out = []
    for part in model.parts:
        if part.name in skip:
            continue
        Tp = Ts[part.body]
        if norm(sub(xf(T_env, env.c), xf(Tp, part.c))) > env.r + part.r:
            continue
        for p in part.prims:
            if norm(sub(xf(T_env, env.c), xf(Tp, p.c))) > env.r + p.r:
                continue
            q = p.ero if p.ero is not None else p
            if gjk(Placed(env, T_env), Placed(q, Tp)):
                out.append(part.name)
                break
    return out
