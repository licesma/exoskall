"""Reachable from home: a pose counts only if the device can get there from home without passing
through a collision (Fable EXO-580: a strut that blocks joint 2 at 14 deg scored 0.962 shape by
shape; the real share was 0.077).

  valid_home        home is the URDF zero; a joint whose zero lies outside its URDF limits takes
                    the nearest limit instead, then every joint the nearest angle inside both its
                    stop interval and its URDF limits (stated, joint by joint). A device that
                    collides there reaches nothing (the rule fails).
  travel_from_home  each joint turned alone from home, both ways, until its own two bodies meet
                    (exact, checker/rule4_coverage/contacts.py `turning`): bodies k and k + 1 move
                    against each other by joint k alone, so a contact between them blocks every
                    shape beyond it whatever the other joints do. The joint's interval is cut
                    there. Inside the cut intervals neighbouring bodies never meet.
  Roadmap           a collision-free witness is reached from home when a straight joint-space
                    move joins it to home, or to one of the `tries` nearest witnesses already
                    reached, free at every path_step_deg (contacts.on_path: sampled). Reached
                    witnesses join the roadmap. A move found blocked does not prove the witness
                    unreachable (another route may exist): the measure is a lower bound.

Ported from scorer-3 (tools/score_arm.py at df7949b, Workspace: the home in run, clamp,
reach_from_home, connect, _delta); changed: home kept inside the URDF limits, stated; the walk
of each joint exact instead of every C_REACH_STEP_DEG.
"""
import collections

from .device import ANGLE_EPS_DEG, CLAMP_TURNS, TURN_DEG, Interval

Home = collections.namedtuple('Home', 'q moved')
Travel = collections.namedtuple('Travel', 'intervals cuts')


def _nearest_in(v, iv, limits):
    """The angle of the stop interval iv nearest to v (whole turns allowed) that also lies,
    modulo whole turns, inside the URDF limits (lo, hi); None when the two never meet. Ties go
    to the first turn of -CLAMP_TURNS .. CLAMP_TURNS, as scorer-3's clamp (which this equals
    when the stop interval lies inside the URDF limits)."""
    lo, hi = limits
    if hi - lo >= TURN_DEG:
        pieces = [(iv.lo, iv.hi)]
    else:
        pieces = [(max(iv.lo, lo + TURN_DEG * m), min(iv.hi, hi + TURN_DEG * m))
                  for m in range(-CLAMP_TURNS, CLAMP_TURNS + 1)]
        pieces = [(a, b) for a, b in pieces if a <= b]
    best = None
    for k in range(-CLAMP_TURNS, CLAMP_TURNS + 1):
        w = v + TURN_DEG * k
        for a, b in pieces:
            c = min(max(w, a), b)
            if best is None or abs(c - w) < best[0]:
                best = (abs(c - w), c)
    return None if best is None else best[1]


def valid_home(device, limits):
    """Home (see the module docstring): Home(q, moved), `moved` one record per joint whose home
    is not its URDF zero, with the reason."""
    q, moved = [], []
    for name, iv, (lo, hi) in zip(device.names, device.stops, limits):
        v, why = 0.0, None
        if not lo <= 0.0 <= hi:
            v = min(max(0.0, lo), hi)
            why = 'URDF zero outside the URDF limits [%.3f, %.3f]' % (lo, hi)
        if iv.free:
            h = v
        else:
            h = _nearest_in(v, iv, (lo, hi))
            if h is None:
                h = device.clamp([v], [iv])[0]
                why = (why + '; ' if why else '') + ('the stop interval [%.3f, %.3f] does not '
                                                     'meet the URDF limits' % (iv.lo, iv.hi))
            elif abs(h - v) > ANGLE_EPS_DEG:
                why = (why + '; ' if why else '') + ('outside the stop interval [%.3f, %.3f]'
                                                     % (iv.lo, iv.hi))
        q.append(h)
        if why:
            moved.append({'joint': name, 'home_deg': round(h, 6), 'why': why})
    return Home(q, moved)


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


def beyond_a_cut(device, travel, target, tol_mm, tol_deg):
    """The pair that cut a joint's travel, when the robot's own shape fits the stops, confirms,
    but lies beyond that cut (the target is then blocked, not merely unresolved); else None."""
    if travel.intervals == device.stops or \
            device.same_shape(target.q, travel.intervals) is not None:
        return None
    q = device.same_shape(target.q, device.stops)
    if q is None or not device.confirms(q, target.T, tol_mm, tol_deg)[0]:
        return None
    for v, iv, cut in zip(q, travel.intervals, _cuts_by_joint(device, travel)):
        if cut and device.same_shape([v], [iv]) is None:
            return cut['blocked_above'] or cut['blocked_below']
    return 'a joint cut from home'          # not reached: some joint lies outside its cut


def _cuts_by_joint(device, travel):
    by = dict((c['joint'], c) for c in travel.cuts)
    return [by.get(n) for n in device.names]


class Roadmap(object):
    """Shapes reached from home (see the module docstring)."""

    def __init__(self, device, contacts, home, intervals, tries):
        self.device, self.contacts, self.intervals = device, contacts, intervals
        self.tries = tries
        self.nodes = [list(home.q)]

    def connect(self, q):
        """(True, None) when q joins the roadmap; (False, the pair met on the move from home)
        when no move tried is free."""
        d = self.device.delta
        nodes = self.nodes
        near = sorted(nodes[1:], key=lambda r: max(abs(v) for v in d(r, q, self.intervals)))
        pair = None
        for r in near[:self.tries] + [nodes[0]]:           # short moves first, home last
            pair = self.contacts.on_path(r, d(r, q, self.intervals))
            if pair is None:
                nodes.append(q)
                return True, None
        return False, pair
