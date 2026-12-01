"""Step 4, count: each target's outcome, and the share covered with its 95 % interval.

OUTCOMES of one target (`Judge`):
  covered     a confirmed witness free of the device's own collisions and reached from home;
  blocked     a confirmed collision-free witness none of whose moves from home is free, or the
              robot's own shape fits the stops but lies beyond a joint's cut from home;
  colliding   confirmed witnesses, every one in collision;
  unresolved  no witness found: the search gave up (not a proof);
  proven      farther from module 1's axis point than the device can reach: proven not covered.
Each lost target (blocked or colliding) names the pair of parts that stopped its first witness
(information: the share of targets lost to each pair).

THE ESTIMATE (`estimate`): batches of `batch` targets are judged until the Wilson interval of
covered / targets at z clears the pass mark either way, or `max_targets` were judged. The value
is covered / targets: a lower bound of the true share under this target distribution (unresolved
targets count as lost).

`coverage(...)` runs the whole measure for one device and one contact model: the travel from
home, the witness search and the roadmap (`Judge`), the batches (`estimate`). The rule calls it
with the device's own collisions; the stop-only bound (information) calls the very same function
with none.

Ported from scorer-3 (tools/score_arm.py at df7949b: Workspace.pose_test and the target loop of
Workspace.run); information measures no longer add shapes to the roadmap (scorer-3's C_conf_cf
did, so information could move the verdict).
"""
import collections

from ..common.sampling import rng as stream, wilson
from .reach import Roadmap, beyond_a_cut, travel_from_home
from .search import WitnessSearch

COVERED, BLOCKED, COLLIDING, UNRESOLVED, PROVEN = (
    'covered', 'blocked', 'colliding', 'unresolved', 'proven')
OUTCOMES = (COVERED, BLOCKED, COLLIDING, UNRESOLVED, PROVEN)
PASS_SLACK = 1e-12            # the share is compared with the pass mark less this (float noise)

Outcome = collections.namedtuple('Outcome', 'status q lost_to')


class Judge(object):
    """The outcome of one target (module docstring) for one device and contact model: built
    once, it walks each joint from home, draws the device sample and keeps the roadmap."""

    def __init__(self, device, targets, contacts, home, s):
        self.device, self.contacts, self.s = device, contacts, s
        self.travel = travel_from_home(device, contacts, home)
        self.search = WitnessSearch(device, self.travel.intervals, targets.in_limits, s)
        self.roadmap = Roadmap(device, contacts, home, self.travel.intervals, s.roadmap_tries)
        self.rng = stream(s.seed_ik)

    def __call__(self, target):
        device, s = self.device, self.s
        if device.beyond_reach(target.T, s.pose_tol_mm):
            return Outcome(PROVEN, None, None)
        reached, collided_with, path_met = False, None, None
        for q in self.search.witnesses(target, self.rng):      # each confirmed by device FK
            reached = True
            pair = self.contacts.at(q)
            if pair is not None:
                collided_with = collided_with or pair
                continue
            joined, pair = self.roadmap.connect(q)
            if joined:
                return Outcome(COVERED, q, None)
            path_met = path_met or pair or 'no free move from home'
        if not reached:
            path_met = beyond_a_cut(device, self.travel, target, s.pose_tol_mm, s.pose_tol_deg)
        if path_met:
            return Outcome(BLOCKED, None, path_met)
        return Outcome(COLLIDING, None, collided_with) if reached else \
            Outcome(UNRESOLVED, None, None)


class Tally(object):
    """The targets judged and their outcomes: `targets`, `outcomes` (parallel lists),
    `counts` per outcome, `rejected` (draws where the robot hits itself)."""

    def __init__(self):
        self.targets, self.outcomes, self.rejected = [], [], 0
        self.counts = dict((k, 0) for k in OUTCOMES)

    def add(self, target, outcome):
        self.targets.append(target)
        self.outcomes.append(outcome)
        self.counts[outcome.status] += 1

    @property
    def n(self):
        return len(self.targets)

    @property
    def share(self):
        return self.counts[COVERED] / float(self.n) if self.n else 0.0

    def interval(self, z):
        return wilson(self.counts[COVERED], self.n, z)

    def passes(self, mark):
        return self.n > 0 and self.share >= mark - PASS_SLACK


def estimate(targets, judge_one, s, mark):
    """Batches of targets drawn from seed_targets, each judged, until the interval clears the
    mark or max_targets were judged: a Tally."""
    rnd = stream(s.seed_targets)
    tally = Tally()
    while True:
        batch = targets.draw(rnd, s.batch)
        tally.rejected += batch.rejected
        for t in batch.targets:
            tally.add(t, judge_one(t))
        lo, hi = tally.interval(s.z)
        if not batch.targets or tally.n >= s.max_targets or lo >= mark or hi < mark:
            return tally


Coverage = collections.namedtuple('Coverage', 'tally travel search')


def coverage(device, targets, contacts, home, s, mark):
    """The whole measure for this device and contact model (module docstring): Coverage(the
    tally, the travel from home, the witness search with its device sample)."""
    judge = Judge(device, targets, contacts, home, s)
    return Coverage(estimate(targets, judge, s, mark), judge.travel, judge.search)
