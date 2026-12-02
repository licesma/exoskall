"""Joint intervals and whole turns: the one type every angle comparison of rule 4 goes through.

A joint angle is in degrees and unwrapped (a stop interval may run past +-180). Two angles a
whole turn apart are the same shape of the joint. An `Interval` is (lo, hi, free): the angles
lo to hi, or, when `free`, every angle (the joint turns without end; lo, hi then name the turn
angles are written in, -180 to 180).

  fit(v)        v moved by whole turns into the interval, or None (scorer-3's to_box)
  nearest(v)    the angle of the interval nearest v, whole turns allowed (scorer-3's clamp)
  within(limits, v)  this interval narrowed to the URDF limits around v when they share one
                piece, else as it is (fix round, decision 2: a witness lies inside the robot's
                URDF limits; the search also refuses any witness outside them)
  share_of(lo, hi)  the share of the URDF range [lo, hi] whose angles, modulo a turn, lie in
                the interval (C_conf's closed form; a zero-width range is a point)

Ported from scorer-3 (tools/score_arm.py at df7949b: Workspace.to_box, clamp, in_robot,
conf_closed_form), the same arithmetic; new: within and the zero-width range (Codex
EXO-673: a zero-width URDF limit raised ZeroDivisionError in information).
"""
import collections
import math

from ..common.transforms import wrap180

TURN_DEG = 360.0              # one turn: two angles this far apart give the same shape
ANGLE_EPS_DEG = 1e-9          # numerical slack on interval ends (scorer-3's)
TURN_ROUND_EPS = 1e-12        # a whole-turn count this close to an integer is that integer
CLAMP_TURNS = 3               # nearest() tries the angle and this many turns either way
NO_LIMIT_DEG = (-180.0, 180.0)   # the turn a joint without limits is written in


class Interval(collections.namedtuple('Interval', 'lo hi free')):
    """A joint's interval in degrees (module docstring)."""
    __slots__ = ()

    @classmethod
    def turn(cls):
        """Every angle: a joint that turns without end."""
        return cls(NO_LIMIT_DEG[0], NO_LIMIT_DEG[1], True)

    @classmethod
    def of(cls, lo, hi):
        """[lo, hi], free when it spans a whole turn or more."""
        return cls(lo, hi, hi - lo >= TURN_DEG - ANGLE_EPS_DEG)

    def fit(self, v):
        """v moved by whole turns into the interval, or None."""
        if self.free:
            return wrap180(v)
        k = math.ceil((self.lo - v) / TURN_DEG - TURN_ROUND_EPS)
        w = v + TURN_DEG * k
        return None if w > self.hi + ANGLE_EPS_DEG else w

    def nearest(self, v):
        """The angle of the interval nearest v, whole turns allowed (ties: the first turn of
        -CLAMP_TURNS .. CLAMP_TURNS)."""
        if self.free:
            return wrap180(v)
        best = None
        for k in range(-CLAMP_TURNS, CLAMP_TURNS + 1):
            w = v + TURN_DEG * k
            c = min(max(w, self.lo), self.hi)
            if best is None or abs(c - w) < best[0]:
                best = (abs(c - w), c)
        return best[1]

    def within(self, limits, v):
        """This interval narrowed to the URDF `limits` (an Interval; modulo whole turns) around
        v, an angle of this interval inside the limits: the one piece they share when there is
        one piece; this interval as it is when it meets the limits in several pieces (it
        crosses the limits' seam: the device reaches robot angles on both sides by turning the
        long way round; the search then refuses witnesses outside the limits); None when v
        lies outside either. A free limit leaves the interval as it is; a free interval takes
        the limits' turn that holds v."""
        if limits.free:
            return self if self.fit(v) is not None else None
        if limits.fit(v) is None:
            return None
        k = math.ceil((limits.lo - v) / TURN_DEG - TURN_ROUND_EPS)
        if self.free:
            return Interval(limits.lo - TURN_DEG * k, limits.hi - TURN_DEG * k, False)
        pieces = [(max(self.lo, limits.lo + TURN_DEG * m), min(self.hi, limits.hi + TURN_DEG * m))
                  for m in range(-CLAMP_TURNS, CLAMP_TURNS + 1)]
        pieces = [(a, b) for a, b in pieces if a <= b]
        if len(pieces) != 1:
            return self
        return Interval(pieces[0][0], pieces[0][1], False)

    def share_of(self, lo, hi):
        """The share of [lo, hi] whose angles, modulo a turn, lie in the interval; a zero-width
        range counts its one angle."""
        if self.free:
            return 1.0
        if hi - lo >= TURN_DEG - ANGLE_EPS_DEG:
            return min(1.0, (self.hi - self.lo) / TURN_DEG)
        if hi - lo <= ANGLE_EPS_DEG:
            return 1.0 if self.fit(lo) is not None else 0.0
        inside = sum(max(0.0, min(hi, self.hi + TURN_DEG * k) - max(lo, self.lo + TURN_DEG * k))
                     for k in range(-CLAMP_TURNS, CLAMP_TURNS + 1))
        return min(1.0, inside / (hi - lo))


def fits(q, intervals):
    """The shape q moved joint by joint into the intervals by whole turns, or None."""
    out = []
    for v, iv in zip(q, intervals):
        w = iv.fit(v)
        if w is None:
            return None
        out.append(w)
    return out


def nearest(q, intervals):
    """The shape of the intervals nearest q, joint by joint."""
    return [iv.nearest(v) for v, iv in zip(q, intervals)]


def delta(a, b, intervals):
    """The joint move from shape a to shape b: the short way round on a free joint."""
    return [wrap180(y - x) if iv.free else (y - x) for x, y, iv in zip(a, b, intervals)]
