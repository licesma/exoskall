"""Step 1, the robot's target poses: robot shapes drawn uniformly in its URDF joint box, the
target being the robot's flange frame at each.

THE DISTRIBUTION. Each arm joint is drawn uniformly over its URDF limits; a joint of more than
one turn over one turn from its lower limit (angles a turn apart give the same pose, so the
wider range would count those poses twice); a joint without limits (continuous) over one turn.
Where a robot collision model exists (`arm.robot_collision()`: the robot's meshes, or the URDF's
own primitive collision geometry), shapes where the robot hits itself are drawn again: only poses
the robot itself can take are targets. Without a model they are kept (stated on the result).

What this over-weights: a pose counts once per robot shape that reaches it and in proportion to
how densely the shapes crowd there, so poses near the robot's singular shapes (stretched arm,
wrist axes aligned) and poses reached by several inverse kinematics branches weigh more than in
a uniform measure on poses; poses near the workspace boundary weigh less. A stated choice
(EXO-549), not a uniform measure on positions and orientations.

The flange frame is the corpus `flange_link` (null: the tip link), by the checker's own URDF
forward kinematics (checker.common.kinematics.link_frame), the same frame the device carries.
Ported from scorer-3 (tools/score_arm.py at df7949b, Workspace: robot_iv, target_iv, in_robot,
robot_fk, draw_targets).
"""
import collections
import math

from ..common.flange import flange_link
from ..common.kinematics import link_frame
from ..common.sampling import uniform_vector

from .device import ANGLE_EPS_DEG, TURN_DEG, TURN_ROUND_EPS

NO_LIMIT_DEG = (-180.0, 180.0)    # a joint without limits is drawn over this turn
DRAWS_PER_TARGET = 4              # a batch gives up after this many draws per target asked
                                  # (scorer-3's: a robot that hits itself everywhere ends)

Target = collections.namedtuple('Target', 'q T')     # robot shape (deg), its flange frame
Batch = collections.namedtuple('Batch', 'targets rejected draws')

DISTRIBUTION = ('robot shapes uniform in the URDF joint box (one turn per joint over 360 deg, '
                'continuous joints over one turn), shapes where the robot hits itself drawn '
                'again where a robot collision model exists; the target is the robot flange '
                'frame. Over-weights poses near singular shapes and poses with several inverse '
                'kinematics branches; under-weights the workspace boundary.')


class RobotTargets(object):
    """The robot side of rule 4: `limits` (URDF interval per arm joint, deg), `draw_box` (the
    box targets are drawn from), `collision` (the robot's own collision model or None) and
    `collision_source` (what it is, or why there is none)."""

    def __init__(self, arm):
        self.urdf = arm.urdf
        self.names = list(arm.entry['arm_joints'])
        self.base_link = arm.entry['base_link']
        self.flange = flange_link(arm.urdf, arm.entry)
        self.limits, self.draw_box = [], []
        for jn in self.names:
            j = arm.urdf.joints[jn]
            if j['lower'] is None:
                self.limits.append(NO_LIMIT_DEG)
                self.draw_box.append(NO_LIMIT_DEG)
            else:
                lo, hi = math.degrees(j['lower']), math.degrees(j['upper'])
                self.limits.append((lo, hi))
                self.draw_box.append((lo, min(hi, lo + TURN_DEG)))
        self.collision, self.collision_source = arm.robot_collision()

    def flange_pose(self, q):
        """The robot's flange frame at shape q (deg)."""
        return link_frame(self.urdf, self.flange,
                          dict(zip(self.names, [math.radians(v) for v in q])))

    def in_limits(self, q):
        """Is shape q inside the URDF limits (whole turns allowed on a joint under one turn)?"""
        for v, (a, b) in zip(q, self.limits):
            if b - a >= TURN_DEG - ANGLE_EPS_DEG:
                continue
            k = math.ceil((a - v) / TURN_DEG - TURN_ROUND_EPS)
            if v + TURN_DEG * k > b + ANGLE_EPS_DEG:
                return False
        return True

    def draw(self, rnd, n):
        """Up to n targets from the stream rnd: a Batch of Targets, the draws rejected because
        the robot hits itself there, and the draws made."""
        out, rejected, draws = [], 0, 0
        while len(out) < n and draws < DRAWS_PER_TARGET * n:
            draws += 1
            q = uniform_vector(rnd, self.draw_box)
            T = self.flange_pose(q)
            if self.collision is not None and self.collision.collides(q):
                rejected += 1
                continue
            out.append(Target(q, T))
        return Batch(out, rejected, draws)
