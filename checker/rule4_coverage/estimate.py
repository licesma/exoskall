"""Step 3c, count: batches of targets judged one by one (covered.py), and the share covered with
its 95 % interval.

THE ESTIMATE. Batches of `batch` targets are drawn (seed `seed_targets`) and judged until the
Wilson interval of covered / targets at z lies wholly above or below the pass mark, or
`max_targets` were judged, or a batch brings no target (the robot model rejected every draw).
The value is covered / targets: a lower bound of the true share under this target distribution
(a target the search gave up on counts as not covered). The interval is nominal: the stopping is
adaptive and earlier witnesses join the roadmap for later ones, so it is no exact 95 % coverage
statement (Codex EXO-673).

Ported from scorer-3 (tools/score_arm.py at df7949b: the target loop of Workspace.run); the
batches stop on an empty one (Codex EXO-673: an empty population scored 0 and failed).
"""
from ..common.sampling import rng as stream, wilson
from .covered import BLOCKED, COLLIDING, COVERED, OUTCOMES, PROVEN, UNRESOLVED

PASS_SLACK = 1e-12            # the share is compared with the pass mark less this (float noise)


class Tally(object):
    """The targets judged and their outcomes: `targets`, `outcomes` (parallel lists), `counts`
    per outcome, `drawn` and `rejected` (draws, and draws where the robot hits itself)."""

    def __init__(self):
        self.targets, self.outcomes = [], []
        self.drawn = self.rejected = 0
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
        """covered / targets (0 without targets)."""
        return self.counts[COVERED] / float(self.n) if self.n else 0.0

    @property
    def lost_to_a_cause(self):
        """Targets lost with a named cause: proven, colliding, blocked."""
        return self.counts[PROVEN] + self.counts[COLLIDING] + self.counts[BLOCKED]

    def interval(self, z):
        return wilson(self.counts[COVERED], self.n, z)

    def passes(self, mark):
        """covered / targets at the mark or above (PASS_SLACK: float noise)."""
        return self.n > 0 and self.share >= mark - PASS_SLACK

    def undecided_value(self, without_model):
        """The share if every give-up were covered and, when `without_model` (no
        robot model), no colliding target were a pose the robot can take: the most the measure
        cannot rule out (step 4)."""
        n = self.n - (self.counts[COLLIDING] if without_model else 0)
        return (self.counts[COVERED] + self.counts[UNRESOLVED]) / float(n) if n > 0 else 1.0


def estimate(robot, covered, s, mark):
    """Batches of the robot's targets, each judged by `covered`, until the interval clears the
    mark (module docstring): a Tally."""
    rnd = stream(s.seed_targets)
    tally = Tally()
    while True:
        batch = robot.draw(rnd, s.batch)
        tally.drawn += batch.draws
        tally.rejected += batch.rejected
        for t in batch.targets:
            tally.add(t, covered(t))
        lo, hi = tally.interval(s.z)
        if not batch.targets or tally.n >= s.max_targets or lo >= mark or hi < mark:
            return tally
