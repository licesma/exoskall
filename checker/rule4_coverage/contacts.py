"""The device's own collisions, each named by the two parts that meet.

Three questions, all on the plan's convex proxies (checker.common.model: every body pair, pairs
meant to touch exempt, overlaps under checker.common.collision.COLLISION_TOL_MM not counted):

  at(q)            which two parts meet at shape q (None: free). Exact at that shape.
  on_path(a, d)    which two parts meet on the straight joint-space move from a by d, tested
                   every `path_step_deg` of the largest joint move, midpoints first (a SAMPLE:
                   a contact thinner than the step can be missed). Neighbouring bodies are left
                   out: their contact depends on their own joint alone, settled by `turning`.
  turning(k, q, end)  the first angle where body k and body k + 1 meet as joint k alone turns
                   from q[k] to `end`. EXACT to `resolution_mm` of point travel: each step's
                   swept volume is tested (the hull of the moving part at both ends, grown by
                   the arc's sag), and a step that may touch is halved until the travel is under
                   the resolution; so a contact cannot fall between samples (Codex EXO-581: two
                   plates touching only at 4.132102 deg escaped every grid).

`NoContacts` answers None to all three: the device with no links and nothing to collide (the
stop-only bound, information).

Ported from scorer-3 (tools/score_arm.py at df7949b): Workspace.collides (as
checker.common.model.collides, here naming the pair), free_at, path_free; `turning` replaces the
sampled walk of Workspace.reach_from_home (every C_REACH_STEP_DEG, which a thin contact escapes).
"""
import math

from ..common.collision import Placed, gjk
from ..common.transforms import add, compose, cross, dot, mul, mv, norm, rot_about_line, sub, \
    xf

CACHE_DECIMALS = 6            # shapes equal to this many decimals of a degree share one answer
TINY = 1e-15                  # a support direction shorter than this has no direction to grow


def pair_name(pa, pb):
    """The name of a part pair, the same whichever order it was found in."""
    return ' x '.join(sorted((pa.name, pb.name)))


class Swept(object):
    """The volume a convex primitive sweeps turning about a line between two angles, bounded by
    the hull of its two end placements grown by `sag` (the most an arc strays from its chord):
    a support function for checker.common.collision.gjk."""
    __slots__ = ('a', 'b', 'sag', 't')

    def __init__(self, prim, T0, T1, sag):
        self.a, self.b, self.sag = Placed(prim, T0), Placed(prim, T1), sag
        self.t = mul(add(self.a.t, self.b.t), 0.5)

    def support(self, v):
        pa, pb = self.a.support(v), self.b.support(v)
        p = pa if dot(pa, v) >= dot(pb, v) else pb
        n = norm(v)
        return p if n < TINY else add(p, mul(v, self.sag / n))


def distance_to_line(p, point, axis):
    """Distance of p from the line through `point` along the unit `axis`."""
    return norm(cross(sub(p, point), axis))


class Contacts(object):
    """The device's own collisions (see the module docstring). `path_step_deg`, `step_deg`
    (the first step of `turning`) and `resolution_mm` come from the rule's settings."""

    def __init__(self, model, path_step_deg, step_deg, resolution_mm):
        self.model = model
        self.path_step_deg, self.step_deg = path_step_deg, step_deg
        self.resolution_mm = resolution_mm
        self._cache = {}
        self._hint = []          # the body pair that met last, tried first (speed only)

    # -- one shape --
    def at(self, q):
        """The two parts that meet at shape q (a name 'a x b'), or None."""
        key = tuple(round(v, CACHE_DECIMALS) for v in q)
        if key not in self._cache:
            self._cache[key] = self._first_pair(q, skip_adjacent=False)
        return self._cache[key]

    def _first_pair(self, q, skip_adjacent):
        m = self.model
        Ts = m.body_T([math.radians(v) for v in q])
        gap = 2 if skip_adjacent else 1
        pairs = [(i, j) for i in range(m.n + 1) for j in range(i + gap, m.n + 1)]
        if self._hint and self._hint[0] in pairs:
            pairs.remove(self._hint[0])
            pairs.insert(0, self._hint[0])
        for i, j in pairs:
            hits = m.pair_hits(i, j, Ts, first_only=True)
            if hits:
                self._hint[:] = [(i, j)]
                return pair_name(hits[0][0], hits[0][1])
        return None

    # -- a straight joint-space move --
    def on_path(self, a, d):
        """The two parts that meet on the move from shape a by d (deg), sampled every
        path_step_deg of the largest joint move, midpoints first; None when every sample is
        free. Neighbouring bodies are not tested (see the module docstring)."""
        steps = int(math.ceil(max([abs(v) for v in d] + [0.0]) / self.path_step_deg))
        order, seen, lev = [], set(), 2
        while len(order) < steps - 1:
            for k in range(1, lev, 2):
                i = int(round(k * steps / float(lev)))
                if 0 < i < steps and i not in seen:
                    seen.add(i)
                    order.append(i)
            lev *= 2
            if lev > 4 * steps + 4:
                break
        for i in order:
            pair = self._first_pair([x + v * i / float(steps) for x, v in zip(a, d)],
                                    skip_adjacent=True)
            if pair:
                return pair
        return None

    # -- one joint turning alone --
    def turning(self, k, q, end):
        """Turn joint k alone from q[k] towards `end` (deg; q free there). Returns None when
        bodies k and k + 1 never meet on the way, else (last free angle, first angle in contact,
        the pair). Exact to resolution_mm of travel of the moving parts (module docstring)."""
        turn = Turn(self.model, k, q)
        if not turn.pairs or end == q[k]:
            return None
        sgn = 1.0 if end > q[k] else -1.0
        x = q[k]
        while (end - x) * sgn > 0.0:
            x2 = x + sgn * self.step_deg
            if (x2 - end) * sgn > 0.0:
                x2 = end
            hit = turn.first_contact(x, x2, self.resolution_mm)
            if hit:
                return hit
            x = x2
        return None


class Turn(object):
    """Joint k of the model turning alone, every other joint at q: the part pairs it can bring
    together (bodies k and k + 1, none exempt, none round joint k's own axis: those meet the
    other body the same way at every angle, so the check at q settled them) and the geometry of
    the turn (the axis in the world, the largest distance of a moving part from it)."""

    def __init__(self, model, k, q):
        m = self.model = model
        self.k = k
        self.pairs = [(pa, pb) for pa in m.body_parts[k] for pb in m.body_parts[k + 1]
                      if frozenset((pa.name, pb.name)) not in m.exempt
                      and pa.sym_axis != k and pb.sym_axis != k]
        self.Ti = m.body_T([math.radians(v) for v in q])[k]        # body k: does not move
        self.axis = mv(self.Ti[0], m.axis[k])
        self.point = xf(self.Ti, m.points[k])
        T = self.moving(q[k])
        self.lever = max([distance_to_line(xf(T, pb.c), self.point, self.axis) + pb.r
                          for _pa, pb in self.pairs] or [0.0])

    def moving(self, x):
        """Body k + 1's transform with joint k at x (deg)."""
        return compose(self.Ti, rot_about_line(self.model.axis[self.k], self.model.points[self.k],
                                               math.radians(x)))

    def first_contact(self, a, b, resolution_mm):
        """The first contact on the turn from a (free) to b: (last free, contact, pair) or None.
        A step whose swept volume touches nothing is free; otherwise it is halved until its
        parts travel under resolution_mm, where the shape at its far end decides."""
        T0, T1 = self.moving(a), self.moving(b)
        rad = math.radians(abs(b - a))
        if not self.swept_hits(T0, T1, rad):
            return None
        if self.lever * rad <= resolution_mm:
            for pa, pb in self.pairs:
                if norm(sub(xf(self.Ti, pa.c), xf(T1, pb.c))) <= pa.r + pb.r and \
                        self.model._part_hit(pa, self.Ti, pb, T1) is not None:
                    return a, b, pair_name(pa, pb)
            return None
        mid = (a + b) / 2.0
        return self.first_contact(a, mid, resolution_mm) or \
            self.first_contact(mid, b, resolution_mm)

    def swept_hits(self, T0, T1, rad):
        """May a pair meet while body k + 1 turns from T0 to T1 (by rad)? A True may be a near
        miss; a False is certain (bounding spheres, then GJK on the swept hull)."""
        sag = 1.0 - math.cos(rad / 2.0)          # an arc of radius rho strays rho * sag
        for pa, pb in self.pairs:
            if not self._spheres_near(xf(self.Ti, pa.c), pa.r, pb.c, pb.r, T0, T1, sag):
                continue
            for p in pa.prims:
                if p.ero is None:
                    continue
                A = None
                for e in (s.ero for s in pb.prims if s.ero is not None):
                    if not self._spheres_near(xf(self.Ti, p.ero.c), p.ero.r, e.c, e.r, T0, T1,
                                              sag):
                        continue
                    A = A or Placed(p.ero, self.Ti)
                    rho = distance_to_line(xf(T0, e.c), self.point, self.axis) + e.r
                    if gjk(A, Swept(e, T0, T1, rho * sag)):
                        return True
        return False

    def _spheres_near(self, ca, ra, cb, rb, T0, T1, sag):
        """Can a fixed sphere (ca, ra) meet a sphere (cb, rb) of body k + 1 on the turn? Its
        centre stays within half the chord plus the sag of the chord's midpoint."""
        c0, c1 = xf(T0, cb), xf(T1, cb)
        reach = norm(sub(c1, c0)) / 2.0 + (distance_to_line(c0, self.point, self.axis) + rb) * sag
        return norm(sub(ca, mul(add(c0, c1), 0.5))) <= ra + rb + reach


class NoContacts(object):
    """The device with no links and nothing to collide: every shape, move and turn is free (the
    stop-only bound)."""

    def at(self, q):
        return None

    def on_path(self, a, d):
        return None

    def turning(self, k, q, end):
        return None


NO_CONTACTS = NoContacts()
