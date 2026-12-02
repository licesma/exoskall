"""Step 3, the rule's sentence for one target: is the robot's flange pose covered, by a device
shape confirmed by forward kinematics, inside the robot's URDF limits, free of the device's own
collisions and reached from home?

OUTCOMES of one target (`Covered.__call__`):
  covered     a confirmed witness (search.py) with no contact (contacts.at) that the roadmap
              joins to home by a certified move (reach.Roadmap);
  blocked     a confirmed collision-free witness none of whose moves from home is free, or the
              robot's own shape fits the stops and confirms but lies beyond a joint's cut from
              home (reach.beyond_a_cut);
  colliding   confirmed witnesses, every one in contact;
  unresolved  no witness found: the search gave up (not a proof);
  proven      outside the flange's certified reach over the witness box (reach.FlangeReach):
              no shape reachable from home inside the URDF limits reaches it, cause "not
              reachable from home".
Blocked, colliding and proven are losses with a named cause; unresolved is a give-up (step 4
decides with that difference). Each lost target names the pair of parts that stopped it
(information: the share of targets lost to each pair).

Ported from scorer-3 (tools/score_arm.py at df7949b, Workspace.pose_test).
"""
import collections

from ..common.sampling import rng as stream
from .reach import FlangeReach, beyond_a_cut

COVERED, BLOCKED, COLLIDING, UNRESOLVED, PROVEN = (
    'covered', 'blocked', 'colliding', 'unresolved', 'proven')
OUTCOMES = (COVERED, BLOCKED, COLLIDING, UNRESOLVED, PROVEN)
REACHED = (COVERED, BLOCKED, COLLIDING)     # a confirmed shape inside the stops exists

Outcome = collections.namedtuple('Outcome', 'status q lost_to')


class Covered(object):
    """The outcome of a target (module docstring), for one device, its witness search, its
    contacts and its roadmap from home."""

    def __init__(self, device, search, contacts, roadmap, travel, s):
        self.device, self.search, self.contacts = device, search, contacts
        self.roadmap, self.travel, self.s = roadmap, travel, s
        self.reach = FlangeReach(device, search.box)
        self.rng = stream(s.seed_ik)

    def __call__(self, target):
        device, s = self.device, self.s
        cause = self.reach.excludes(target.T, s.pose_tol_mm, s.pose_tol_deg)
        if cause:
            return Outcome(PROVEN, None, cause)
        reached, collided_with, path_met = False, None, None
        for q in self.search.witnesses(target, self.rng):   # confirmed, inside the limits
            reached = True
            pair = self.contacts.at(q)                         # free of the device's contacts
            if pair is not None:
                collided_with = collided_with or pair
                continue
            joined, pair = self.roadmap.connect(q)             # reached from home
            if joined:
                return Outcome(COVERED, q, None)
            path_met = path_met or pair
        if not reached:
            path_met = beyond_a_cut(device, self.travel, self.search.box, target,
                                    s.pose_tol_mm, s.pose_tol_deg)
        if path_met:
            return Outcome(BLOCKED, None, path_met)
        return Outcome(COLLIDING, None, collided_with) if reached else \
            Outcome(UNRESOLVED, None, None)
