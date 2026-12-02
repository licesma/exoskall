"""Rule 3b, the software half, reported only (owner, 2026-11-30): of the device's own poses,
the share the ROBOT also takes without hitting itself. Links shaped differently from the
robot's are expected and encouraged, and the recorder filters such poses, so 3b never fails an
arm and is never a pass when it cannot be computed.

The population, explicit (`population`): every corpus joint drawn uniformly in
  FREE_RANGE  its URDF limits (one turn, -180 to 180, for a continuous joint), when no stop
              holds it (no stop, or one that is not solid, not attached or does not engage:
              such a stop narrows nothing);
  BOUNDED     the held stop travel (checker.common.stops `held_travel_deg`, on the turn that
              fits) inside the URDF limits;
and the population is EMPTY when a joint has no angle both inside its stops and inside the
robot's limits (the blocks fill the circle, or the travel lies off the limits): the share is
then undefined, not a number. It is UNRESOLVED (not computed) when a joint cannot be drawn: no
module, not a turning joint, no URDF limits. Of R3B_SAMPLES draws (seed R3B_SEED), those free
of the device's own collisions (checker.common.model.collides) are the denominator; the share
is the part the robot model finds free of its own collisions.

The robot model (`arm.robot_collision()`): COMPLETE, PARTIAL (a mesh set or a primitive set
that leaves bodies out: optimistic, a body left out cannot be hit; YAM's vendored meshes leave
the gripper out) or UNAVAILABLE (no meshes and no URDF primitives, or a mesh that cannot be
read: never an exception, never a pass).

Source: scorer-3's rule3b (tools/score_arm.py at df7949b), with the population made explicit
(EXO-642, EXO-643: a stop that does not hold no longer narrows the box; an empty intersection
is undefined; an unresolved joint is not computed).
"""
import math

from ..common import stops
from ..common.model import collides
from ..common.sampling import rng, uniform_vector
from ..common.urdf import CONTINUOUS

R3B_SAMPLES = 1000            # device poses drawn (scorer-3's count; a sample, not a proof)
R3B_SEED = 5353               # their seed (scorer-3's, checker.common.sampling SCORER3_SEEDS)
R3B_WITNESSES = 5             # poses kept where the robot hits itself (scorer-3's count)
WITNESS_DECIMALS = 2          # a witness is reported in deg to this many decimals (scorer-3)
ONE_TURN_RANGE_DEG = (-180.0, 180.0)   # a continuous joint without a holding stop: one turn

# how each joint is drawn (`population`)
FREE_RANGE = 'free: the URDF limits'
BOUNDED = 'bounded: the held stop travel inside the URDF limits'
EMPTY = 'empty: no angle inside both the stops and the URDF limits'
UNRESOLVED = 'unresolved: cannot be drawn'

# the robot model
COMPLETE = 'complete'
PARTIAL = 'partial'
UNAVAILABLE = 'unavailable'

CONDITIONED_ON = ('device poses with every joint inside the robot\'s URDF limits (one turn for '
                  'a continuous joint) and inside its stop travel where a stop holds it, drawn '
                  'uniformly, free of the device\'s own collisions')


def robot_also_reaches(arm, joints, samples=R3B_SAMPLES):
    """3b on the corpus joints [(name, stop row or None)]: a record, never an exception from
    optional data; `share_robot_also_reaches` None unless computed over a non-empty
    population."""
    if not joints:
        return {'computed': False, 'why': 'not computed, no plan judged',
                'share_robot_also_reaches': None}
    draws = population(arm, joints)
    out = {'conditioned_on': CONDITIONED_ON, 'population': [
        {'joint': name, 'drawn': state, 'interval_deg': iv} for name, (state, iv) in
        zip([n for n, _r in joints], draws)], 'share_robot_also_reaches': None}
    unresolved = [n for (n, _r), (s, _iv) in zip(joints, draws) if s == UNRESOLVED]
    if unresolved:
        return dict(out, computed=False, why='not computed, joints that cannot be drawn: %s'
                    % ', '.join(unresolved))
    if len(arm.stops()) != len(joints):
        return dict(out, computed=False, why='not computed, the plan has %d modules for %d '
                    'robot joints' % (len(arm.stops()), len(joints)))
    empty = [n for (n, _r), (s, _iv) in zip(joints, draws) if s == EMPTY]
    if empty:
        return dict(out, computed=False, why='not computed, the population is empty (no angle '
                    'inside both the stops and the URDF limits: %s): the share is undefined'
                    % ', '.join(empty))
    robot, source = arm.robot_collision()
    state = robot_model_state(robot)
    out.update(robot_model=state, model=source)
    if robot is None:
        return dict(out, computed=False, why=source)
    out.update(draw(arm, robot, [iv for _s, iv in draws], samples))
    if state == PARTIAL:
        out['note'] = ('the robot model is partial: a body it leaves out cannot be hit, so the '
                       'share is optimistic')
    return out


def population(arm, joints):
    """[(how the joint is drawn, (a, b) deg or None)] per corpus joint, from the shared
    `travel_state` and `held_travel_deg` (checker.common.stops)."""
    return [joint_population(arm.urdf.joints.get(name), row) for name, row in joints]


def joint_population(j, row):
    """(FREE_RANGE | BOUNDED | EMPTY | UNRESOLVED, interval) of one joint."""
    if row is None or j is None or row['travel_state'] in (
            stops.NOT_A_CORPUS_JOINT, stops.UNSUPPORTED_MOTION, stops.LIMITS_UNKNOWN):
        return UNRESOLVED, None
    if row['travel_state'] == stops.BLOCKED:
        return EMPTY, None
    if row['motion'] == CONTINUOUS:
        lo, hi = ONE_TURN_RANGE_DEG
    else:
        lo, hi = math.degrees(j['lower']), math.degrees(j['upper'])
    held = row['held_travel_deg']
    if held is None:
        return FREE_RANGE, (lo, hi)
    if row['motion'] == CONTINUOUS:
        return BOUNDED, (held[0], held[1])
    a, b = max(lo, held[0]), min(hi, held[1])
    return (BOUNDED, (a, b)) if a < b else (EMPTY, None)


def robot_model_state(robot):
    """COMPLETE, PARTIAL or UNAVAILABLE."""
    if robot is None:
        return UNAVAILABLE
    return PARTIAL if getattr(robot, 'partial', False) else COMPLETE


def draw(arm, robot, box, samples):
    """The seeded draws: counts, the share (None when no draw is free of device collisions)
    and up to R3B_WITNESSES poses where the robot hits itself."""
    stream, hint = rng(R3B_SEED), []
    device_free = robot_hits = 0
    witnesses = []
    for _ in range(samples):
        q = uniform_vector(stream, box)
        if collides(arm.model, q, hint=hint):
            continue
        device_free += 1
        if robot.collides(q):
            robot_hits += 1
            if len(witnesses) < R3B_WITNESSES:
                witnesses.append([round(v, WITNESS_DECIMALS) for v in q])
    return {'computed': True, 'samples': samples, 'seed': R3B_SEED,
            'sample_box_deg': [list(iv) for iv in box],
            'device_collision_free': device_free, 'robot_also_free': device_free - robot_hits,
            'share_robot_also_reaches': ((device_free - robot_hits) / float(device_free)
                                         if device_free else None),
            'witnesses_robot_hits_itself_deg': witnesses}


def not_covered(r3b):
    """The `not_checked` line of 3b: why it was not computed, or what its sample leaves out."""
    if not r3b['computed']:
        return '3b: %s' % r3b['why']
    return ('3b is a sample of %d device poses (%s), the robot\'s self-collision only with a %s '
            'robot model (no table, no environment); no recorder is run'
            % (r3b['samples'], CONDITIONED_ON, r3b['robot_model']))
