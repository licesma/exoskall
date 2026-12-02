"""Step 2 and the reachability half of step 3: a valid home, and a pose counts only if the device
gets there from home without passing through a collision (Fable EXO-580: a strut blocking
joint 2 at 14 deg scored 0.962 shape by shape; the real share was 0.077).

  find_home         step 2. The URDF zero (a joint whose zero lies outside its URDF limits
                    takes the nearest limit), moved into the box the device and the robot share
                    (each joint's stop interval inside its URDF limits). If the device collides
                    there, the nearest collision-free shape: rings of HOME_STEP_DEG around it,
                    HOME_DIRECTIONS seeded directions each, first free one (nearest to that
                    resolution). The card says which was used and how far it moved. None when
                    no free shape is found, or a joint's stops never meet its URDF limits.
  travel_from_home  each joint turned alone from home, both ways, until its own two bodies meet
                    (exact: contacts.turning). Bodies k and k + 1 move against each other by
                    joint k alone, so a contact between them blocks every shape beyond it
                    whatever the other joints do: the joint's interval is cut there, and inside
                    the cut intervals neighbouring bodies never meet.
  witness_box       per joint, the cut travel narrowed to the URDF limits around home: where a
                    witness is searched (fix round, decision 2: a shape the robot itself can take;
                    search.py refuses any witness outside the limits).
  Roadmap           a collision-free witness is reached from home when a straight joint-space
                    move joins it to home, or to one of the `tries` nearest witnesses already
                    reached, and the move is CERTIFIED free (contacts.on_path: swept volumes,
                    exact to the resolution; fix round, decision 1). Reached witnesses join the
                    roadmap. A move found blocked does not prove the witness unreachable
                    (another route may exist): the measure is a lower bound.

Ported from scorer-3 (tools/score_arm.py at df7949b, Workspace: the home of run, clamp,
reach_from_home, connect, path_free, _delta).
"""
import collections
import math

from ..common.sampling import rng as stream
from ..common.transforms import wrap180
from .intervals import ANGLE_EPS_DEG, CLAMP_TURNS, TURN_DEG, Interval, delta, nearest

Home = collections.namedtuple('Home', 'q source moved_deg moved_max_deg moved met_at_zero why')
Travel = collections.namedtuple('Travel', 'intervals cuts')
URDF_ZERO = 'URDF zero'
NEAREST_FREE = 'nearest collision-free shape'


def zero_in(limits):
    """The URDF zero of a joint, or its nearest limit when zero lies outside the limits."""
    return 0.0 if limits.free or limits.lo <= 0.0 <= limits.hi else \
        min(max(0.0, limits.lo), limits.hi)


def shared_box(device, robot):
    """Per joint, (the piece of its stop interval inside its URDF limits nearest the URDF zero,
    the angle of that piece nearest the zero); (None, None) when the stops never meet the
    limits. Equal to scorer-3's clamp of zero into the stops whenever the stops lie inside the
    limits."""
    out = []
    for iv, lim in zip(device.stops, robot.limits):
        z = zero_in(lim)
        if lim.free:
            out.append((iv, iv.nearest(z)))
            continue
        if iv.free:
            out.append((Interval(lim.lo, lim.hi, False), z))
            continue
        best = None
        for k in range(-CLAMP_TURNS, CLAMP_TURNS + 1):
            piece = Interval(max(iv.lo, lim.lo + TURN_DEG * k),
                             min(iv.hi, lim.hi + TURN_DEG * k), False)
            if piece.lo > piece.hi:
                continue
            w = piece.nearest(z)
            if best is None or abs(wrap180(w - z)) < best[0]:
                best = (abs(wrap180(w - z)), piece, w)
        out.append((None, None) if best is None else (best[1], best[2]))
    return out


def find_home(device, robot, contacts, s):
    """Home (module docstring): Home(q or None, source, moved_deg (Euclidean, from the URDF
    zero), moved_max_deg (largest joint move), moved (per joint, the reason it is not 0),
    met_at_zero (the pair met there, or None), why (when q is None))."""
    box = shared_box(device, robot)
    missing = [n for n, (iv, _z) in zip(device.names, box) if iv is None]
    if missing:
        return Home(None, None, None, None, [], None,
                    'the stops of %s never meet their URDF limits' % ', '.join(missing))
    ivs = [iv for iv, _z in box]
    zero = [z for _iv, z in box]
    met = contacts.at(zero)
    if met is None:
        return _home(zero, URDF_ZERO, zero, device, robot, None)
    rnd = stream(s.seed_home)
    for ring in range(1, int(math.ceil(s.home_max_deg / s.home_step_deg)) + 1):
        for _k in range(s.home_directions):
            u = [rnd.gauss(0.0, 1.0) for _j in zero]
            n = math.sqrt(sum(x * x for x in u)) or 1.0
            q = nearest([z + ring * s.home_step_deg * x / n for z, x in zip(zero, u)], ivs)
            if contacts.at(q) is None:
                return _home(q, NEAREST_FREE, zero, device, robot, met)
    return Home(None, None, None, None, [], met,
                'the device collides at the URDF zero (%s) and at every shape tried within %g '
                'deg of it' % (met, s.home_max_deg))


def _home(q, source, zero, device, robot, met):
    moved = []
    for name, v, lim in zip(device.names, q, robot.limits):
        if abs(v) > ANGLE_EPS_DEG:
            why = []
            if not lim.free and not lim.lo <= 0.0 <= lim.hi:
                why.append('URDF zero outside the URDF limits [%.3f, %.3f]' % (lim.lo, lim.hi))
            if source == NEAREST_FREE:
                why.append('the device collides at the URDF zero')
            moved.append({'joint': name, 'home_deg': round(v, 6),
                          'why': '; '.join(why) or 'outside the stop interval'})
    d = [v - z for v, z in zip(q, zero)]
    return Home(list(q), source, math.sqrt(sum(x * x for x in d)),
                max([abs(x) for x in d] + [0.0]), moved, met, None)


def travel_from_home(device, contacts, home):
    """Each joint's interval reachable from home before its own two bodies meet: Travel(the
    intervals, one record per joint cut: its stop interval, the interval reached, which ends are
    blocked and by which pair)."""
    out, cuts = [], []
    for k, iv in enumerate(device.stops):
        h = home.q[k]
        ends = []
        for end in ((h + TURN_DEG) if iv.free else iv.hi, (h - TURN_DEG) if iv.free else iv.lo):
            hit = contacts.turning(k, home.q, end)
            ends.append((end, None) if hit is None else (hit[0], hit[2]))
        (hi, pair_hi), (lo, pair_lo) = ends
        if not (pair_hi or pair_lo) or (iv.free and hi - lo >= TURN_DEG):
            out.append(iv)
            continue
        out.append(Interval(lo, hi, False))
        cuts.append({'joint': device.names[k],
                     'stop_interval_deg': None if iv.free else [round(iv.lo, 3), round(iv.hi, 3)],
                     'reach_deg': [round(lo, 3), round(hi, 3)],
                     'blocked_above': pair_hi, 'blocked_below': pair_lo})
    return Travel(out, cuts)


def witness_box(travel, robot, home):
    """Per joint, the travel narrowed to the URDF limits around home (intervals.Interval.within):
    where the search looks for a witness, which must also lie inside the limits (search.py)."""
    return [iv.within(lim, h) for iv, lim, h in zip(travel.intervals, robot.limits, home.q)]


def beyond_a_cut(device, travel, box, target, tol_mm, tol_deg):
    """The pair that cut a joint's travel when the robot's own shape fits the stops and the
    URDF limits, confirms, but lies beyond that cut (the target is then blocked, not merely
    given up on); else None."""
    if not travel.cuts:
        return None
    fit = [iv.fit(v) for v, iv in zip(target.q, box)]
    if None not in fit:
        return None                                   # inside the box: the search had it
    q = [iv.fit(v) for v, iv in zip(target.q, device.stops)]
    if None in q or not device.confirms(q, target.T, tol_mm, tol_deg)[0]:
        return None
    cut = dict((c['joint'], c) for c in travel.cuts)
    for name, v, iv in zip(device.names, q, travel.intervals):
        c = cut.get(name)
        if c is not None and iv.fit(v) is None:
            above = (v - iv.hi) % TURN_DEG <= (iv.lo - v) % TURN_DEG
            return (c['blocked_above'] if above else c['blocked_below']) or \
                c['blocked_above'] or c['blocked_below']
    return None


class Roadmap(object):
    """Shapes reached from home (module docstring)."""

    def __init__(self, contacts, home, box, tries):
        self.contacts, self.box, self.tries = contacts, box, tries
        self.nodes = [list(home.q)]

    def connect(self, q):
        """(True, None) when q joins the roadmap; (False, the pair met on the move from home)
        when no move tried is certified free."""
        nodes = self.nodes
        near = sorted(nodes[1:], key=lambda r: max(abs(v) for v in delta(r, q, self.box)))
        pair = None
        for r in near[:self.tries] + [nodes[0]]:           # short moves first, home last
            pair = self.contacts.on_path(r, delta(r, q, self.box))
            if pair is None:
                nodes.append(q)
                return True, None
        return False, pair
