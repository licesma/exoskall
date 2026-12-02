"""The device's own collisions, each named by the two parts that meet: at one shape, and over a
straight joint-space move, certified by swept volume.

All on the plan's convex proxies (checker.common.model: pairs meant to touch exempt,
`model.is_exempt`; overlaps under checker.common.collision.COLLISION_TOL_MM not counted).

  at(q)                which two parts meet at shape q (None: free). Exact at that shape;
                       all_at(q) every pair that meets there.
  first_contact(a, d, pairs)  the first contact on the move from shape a by d (deg), shape(s) =
                       a + s d for s from 0 to 1, between the given body pairs: (last free s,
                       first s in contact, the pair) or None. EXACT to `resolution_mm` of point
                       travel: a segment whose swept volume meets nothing is free; one that may
                       meet is halved, left half first, until its parts travel under the
                       resolution, where the shape at its far end decides. Nothing can fall
                       between samples (Codex EXO-581, EXO-673; Fable EXO-716).
  on_path(a, d)        the pair met on the move, every pair of bodies that are not neighbours
                       (neighbours meet only through their own joint: the travel cut settles
                       them, reach.py), or None.
  turning(k, q, end)   joint k alone from q[k] to `end`, bodies k and k + 1: (last free angle,
                       first angle in contact, the pair) or None.

THE SWEPT VOLUME. Hold body i still. Body j > i moves by joints i .. j - 1 only. A point x of
body j follows a curve whose second derivative along the move is at most (sum_k |d_k|)^2 rho,
d_k the joint moves in radians and rho a bound on x's distance from any of the moving axes; so
the curve strays from the chord of its two end positions by at most (sum |d_k|)^2 rho / 8, and
moves at most (sum |d_k|) rho in all. rho for a primitive: its distance from the point of axis
j - 1 plus its radius plus the distances between the axis points of joints i .. j - 1 (each
fixed in one body, so the bound holds at every shape). The swept volume of a primitive is
therefore inside the hull of its two end placements grown by that sag (`Swept`, a support
function for checker.common.collision.gjk); for one joint alone the sag is the arc's own,
rho (1 - cos(turn / 2)), rho the distance from that axis. Parts round the only moving joint's
axis are skipped (turning there changes nothing; the shape at the start settled them).

`NoContacts` answers None to all: the device with no links and nothing to collide.

Ported from scorer-3 (tools/score_arm.py at df7949b): Workspace.collides (as
checker.common.model.collides, here naming the pair), free_at; the sampled path_free and
reach_from_home walk are replaced by the certified move (fix round, decision 1).
"""
import math

from ..common.collision import Placed, gjk
from ..common.transforms import add, compose, cross, dot, mt, mtv, mul, mv, norm, sub, xf

CACHE_DECIMALS = 6            # shapes equal to this many decimals of a degree share one answer
TINY = 1e-15                  # a support direction shorter than this has no direction to grow
SAG_FACTOR = 1.0 / 8.0        # a curve strays from its chord by at most this times its
                              # largest second derivative


def pair_name(pa, pb):
    """The name of a part pair, the same whichever order it was found in."""
    return ' x '.join(sorted((pa.name, pb.name)))


def distance_to_line(p, point, axis):
    """Distance of p from the line through `point` along the unit `axis`."""
    return norm(cross(sub(p, point), axis))


def inverse(T):
    """The inverse of a rigid transform (R, t)."""
    return (mt(T[0]), mul(mtv(T[0], T[1]), -1.0))


class Swept(object):
    """The volume a convex primitive sweeps between two placements, bounded by the hull of its
    two placements grown by `sag`: a support function for gjk."""
    __slots__ = ('a', 'b', 'sag', 't')

    def __init__(self, prim, T0, T1, sag):
        self.a, self.b, self.sag = Placed(prim, T0), Placed(prim, T1), sag
        self.t = mul(add(self.a.t, self.b.t), 0.5)

    def support(self, v):
        pa, pb = self.a.support(v), self.b.support(v)
        p = pa if dot(pa, v) >= dot(pb, v) else pb
        n = norm(v)
        return p if n < TINY else add(p, mul(v, self.sag / n))


class Contacts(object):
    """The device's own collisions (module docstring). `resolution_mm` and `coarse_mm` (a
    segment whose parts travel more than this is tested with bounding spheres only and halved:
    speed only, the answer does not change) from the settings."""

    def __init__(self, model, resolution_mm, coarse_mm):
        self.model, self.resolution_mm, self.coarse_mm = model, resolution_mm, coarse_mm
        self._cache = {}
        self._hint = []          # the body pair that met last, tried first (speed only)
        # pose-independent distances along the chain: |o_t+1 - o_t|, o_t module t's axis point
        o = model.points
        self._link = [norm(sub(o[t + 1], o[t])) for t in range(len(o) - 1)]

    # -- one shape --
    def at(self, q):
        """The two parts that meet at shape q (a name 'a x b'), or None."""
        key = tuple(round(v, CACHE_DECIMALS) for v in q)
        if key not in self._cache:
            m = self.model
            Ts = m.body_T([math.radians(v) for v in q])
            self._cache[key] = self._pair_at(Ts, self._ordered(
                [(i, j) for i in range(m.n + 1) for j in range(i + 1, m.n + 1)]))
        return self._cache[key]

    def all_at(self, q):
        """Every pair of parts that meet at shape q (names, sorted)."""
        m = self.model
        Ts = m.body_T([math.radians(v) for v in q])
        return sorted(set(pair_name(a, b) for i in range(m.n + 1) for j in range(i + 1, m.n + 1)
                          for a, b, _h in m.pair_hits(i, j, Ts)))

    def _ordered(self, pairs):
        if self._hint and self._hint[0] in pairs:
            pairs = [self._hint[0]] + [p for p in pairs if p != self._hint[0]]
        return pairs

    def _pair_at(self, Ts, pairs):
        for i, j in pairs:
            hits = self.model.pair_hits(i, j, Ts, first_only=True)
            if hits:
                self._hint[:] = [(i, j)]
                return pair_name(hits[0][0], hits[0][1])
        return None

    # -- a straight joint-space move --
    def on_path(self, a, d):
        """The pair met on the move from a by d between bodies that are not neighbours, or
        None (module docstring)."""
        m = self.model
        pairs = [(i, j) for i in range(m.n + 1) for j in range(i + 2, m.n + 1)]
        hit = self.first_contact(a, d, self._ordered(pairs), first_only=False)
        return None if hit is None else hit[2]

    def turning(self, k, q, end):
        """Joint k alone from q[k] towards `end` (deg; q free there): None when bodies k and
        k + 1 never meet on the way, else (last free angle, first angle in contact, the pair)."""
        if end == q[k]:
            return None
        d = [0.0] * len(q)
        d[k] = end - q[k]
        hit = self.first_contact(q, d, [(k, k + 1)])
        return None if hit is None else (q[k] + hit[0] * d[k], q[k] + hit[1] * d[k], hit[2])

    def first_contact(self, a, d, pairs, first_only=True):
        """(last free s, first s in contact, pair) on the move from a by d between the body
        pairs, or None. With first_only False any contact found is returned (on_path)."""
        move = _Move(self, a, d)
        best = None
        for i, j in pairs:
            hit = move.pair_contact(i, j)
            if hit is not None and (best is None or hit[1] < best[1]):
                best = hit
                self._hint[:] = [(i, j)]
                if not first_only:
                    return best
        return best


class _Move(object):
    """One straight move a + s d (s in [0, 1]) of the model, its body transforms cached by s."""

    def __init__(self, contacts, a, d):
        self.c, self.m, self.a, self.d = contacts, contacts.model, list(a), list(d)
        self._T = {}

    def bodies(self, s):
        if s not in self._T:
            self._T[s] = self.m.body_T([math.radians(x + s * v) for x, v in zip(self.a, self.d)])
        return self._T[s]

    def pair_contact(self, i, j):
        """The first contact between bodies i < j on the move, or None."""
        m = self.m
        moving = [k for k in range(i, j) if self.d[k] != 0.0]
        if not moving or m.body_sphere[i] is None or m.body_sphere[j] is None:
            return None                     # their relative pose never changes: start settles it
        turn = math.radians(sum(abs(self.d[k]) for k in moving))   # sum |d_k| over the whole move
        single = moving[0] if len(moving) == 1 else None
        chain = sum(self.c._link[t] for t in range(i, j - 1))      # axis points i .. j - 1
        pairs = [(pa, pb) for pa in m.body_parts[i] for pb in m.body_parts[j]
                 if not m.is_exempt(pa, pb) and
                 (single is None or (pa.sym_axis != single and pb.sym_axis != single))]
        if not pairs:
            return None
        pivot = m.points[j - 1]
        lever = max(norm(sub(pb.c, pivot)) + pb.r for _pa, pb in pairs) + chain
        geo = _Geometry(self, i, j, single, chain, pivot, turn)
        return self._first(geo, pairs, 0.0, 1.0, lever * turn)

    def _first(self, geo, pairs, s0, s1, travel_per_unit):
        """Left-first halving of [s0, s1] (module docstring); s0 is free."""
        travel = travel_per_unit * (s1 - s0)
        if not geo.swept_hits(pairs, s0, s1, spheres_only=travel > self.c.coarse_mm):
            return None
        if travel <= self.c.resolution_mm:
            Ts = self.bodies(s1)
            for pa, pb in pairs:
                if norm(sub(xf(Ts[geo.i], pa.c), xf(Ts[geo.j], pb.c))) <= pa.r + pb.r and \
                        self.m._part_hit(pa, Ts[geo.i], pb, Ts[geo.j]) is not None:
                    return s0, s1, pair_name(pa, pb)
            return None
        mid = (s0 + s1) / 2.0
        return self._first(geo, pairs, s0, mid, travel_per_unit) or \
            self._first(geo, pairs, mid, s1, travel_per_unit)


class _Geometry(object):
    """The swept-volume test of one body pair (i still, j moving) on segments of a move."""

    def __init__(self, move, i, j, single, chain, pivot, turn):
        self.move, self.i, self.j = move, i, j
        self.single, self.chain, self.pivot, self.turn = single, chain, pivot, turn

    def swept_hits(self, pairs, s0, s1, spheres_only=False):
        """May a pair meet while the move runs from s0 to s1? A True may be a near miss; a
        False is certain (bounding spheres, then, unless `spheres_only`, GJK on the swept
        hull)."""
        seg = _Segment(self, s0, s1)
        for pa, pb in pairs:
            if not seg.near(pa, pb):
                continue
            for p in pa.prims:
                if p.ero is None or not seg.near(p.ero, pb):
                    continue
                for e in pb.prims:
                    if e.ero is not None and seg.near(p.ero, e.ero) and \
                            (spheres_only or gjk(seg.still(p.ero), seg.swept(e.ero))):
                        return True
        return False


class _Segment(object):
    """One segment [s0, s1] of a move for one body pair: body i held at its s0 pose, body j at
    s0 and at s1 relative to it; placements and swept spheres cached by primitive."""

    def __init__(self, geo, s0, s1):
        m, T0, T1 = geo.move.m, geo.move.bodies(s0), geo.move.bodies(s1)
        self.geo, self.A0, self.B0 = geo, T0[geo.i], T0[geo.j]
        self.B1 = compose(self.A0, compose(inverse(T1[geo.i]), T1[geo.j]))   # body i held
        self.line = None
        if geo.single is not None:
            k = geo.single
            self.line = (xf(T0[k], m.points[k]), mv(T0[k][0], m.axis[k]))
        self.rad = geo.turn * (s1 - s0)
        self._still, self._moving, self._placed, self._swept = {}, {}, {}, {}

    def sag(self, c, r):
        """How far a sphere (c, r; home coordinates) on body j strays from its chord here."""
        g = self.geo
        if self.line is not None:            # one axis: the arc's own sag about it
            rho = distance_to_line(xf(self.B0, c), self.line[0], self.line[1]) + r
            return rho * (1.0 - math.cos(self.rad / 2.0))
        rho = norm(sub(c, g.pivot)) + r + g.chain
        return rho * self.rad * self.rad * SAG_FACTOR

    def near(self, a, b):
        """Can the still sphere of `a` (body i) meet the moving sphere of `b` (body j)? b's
        centre stays within half its chord plus its sag of the chord's midpoint."""
        ca = self._still.get(id(a))
        if ca is None:
            ca = self._still[id(a)] = xf(self.A0, a.c)
        mb = self._moving.get(id(b))
        if mb is None:
            c0, c1 = xf(self.B0, b.c), xf(self.B1, b.c)
            mb = self._moving[id(b)] = (mul(add(c0, c1), 0.5),
                                        norm(sub(c1, c0)) / 2.0 + self.sag(b.c, 0.0) + b.r)
        return norm(sub(ca, mb[0])) <= a.r + mb[1]

    def still(self, p):
        if id(p) not in self._placed:
            self._placed[id(p)] = Placed(p, self.A0)
        return self._placed[id(p)]

    def swept(self, e):
        if id(e) not in self._swept:
            self._swept[id(e)] = Swept(e, self.B0, self.B1, self.sag(e.c, e.r))
        return self._swept[id(e)]


class NoContacts(object):
    """The device with no links and nothing to collide: every shape, move and turn is free."""

    def at(self, q):
        return None

    def on_path(self, a, d):
        return None

    def turning(self, k, q, end):
        return None


NO_CONTACTS = NoContacts()
