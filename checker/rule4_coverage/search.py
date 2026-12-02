"""Step 3b: for one target, find device shapes that reach it, each one CONFIRMED by the device's
own forward kinematics (its flange within the pose tolerance of the target), each inside the
witness box (reach.witness_box: the travel from home inside the robot's URDF limits, so a
witness is a shape the robot itself can take; fix round, decision 2).

`WitnessSearch.witnesses(target, rng)` yields confirmed, distinct witnesses, in this order:
  1. the robot's own shape, every angle moved by whole turns into the box (a full-turn joint
     matches modulo a turn), when the device's flange there confirms. Same
     joint angles are NOT taken on trust: a chain that could not move its tip scored 2,000 of
     2,000 that way (Codex EXO-579);
  2. damped least squares on the device's own axes (pinocchio's frame Jacobian of the flange,
     numpy.linalg.solve: pinocchio's documented inverse kinematics pattern; EXO-885: the same
     iterates as scorer-3's own on 2,000 solves, scipy's bounded least squares converged on
     fewer), every step clamped into the box, from the clamped robot shape and the
     `ik_seeds - 1` device samples nearest the target (the NEAREST_OVERSAMPLE times as many
     nearest flange positions, scipy's KDTree, ranked by position plus `rot_scale_mm` per rad
     of rotation), `ik_iters` steps each; other inverse kinematics branches are found this
     way;
  3. `ik_seeds2` more seeds (twice on arms of 7 joints or more: Codex EXO-579, Panda's target 10
     needed its eighth seed; Fable EXO-587, 28 of 120 Panda targets given up had a free shape),
     half drawn from the 200 nearest samples, the rest from the whole sample, `ik_iters2` steps.
A solution within `dedupe_deg` (every joint) of one already yielded is skipped; at most
`cf_tries` witnesses are yielded. A target the search gives up on is not covered (unresolved):
the measure is a lower bound.

The device sample: `device_samples` shapes uniform in the box, their flange positions in a
scipy KDTree, the seeds of steps 2 and 3.

Ported from scorer-3 (tools/score_arm.py at df7949b: Workspace.ik, prepare,
nearest and the witness part of pose_test), the same draws in the same order; the box is new
(scorer-3 searched the travel, so a free joint gave witnesses beyond the robot's limits: Fable
EXO-718, YAM gen-v0 0.625 against 0.583).
"""
import math

import numpy as np
import pinocchio as pin
from scipy.spatial import cKDTree

from ..common.sampling import rng as stream, uniform_vector
from .device import pose_error, wrapped_distance
from .intervals import fits, nearest

SEED_POOL = 200               # step 3 draws half its seeds from this many nearest samples
NEAREST_OVERSAMPLE = 3        # nearest(): this many nearest flange positions per seed wanted,
                              # ranked by position and rotation
DEEP_ARM_JOINTS = 7           # arms with this many joints get twice the step-3 seeds
DRAWS_PER_SAMPLE = 4          # the device sample gives up after this many draws per shape


def solve_ik(device, T, q0, box, s, iters, orientation=True, tol_mm=None):
    """Damped least squares from q0 towards the flange frame T, each step clamped into the
    box, on pinocchio's frame Jacobian of the device's flange (in the world's axes). Returns
    (q, position error mm, rotation error deg) by device FK. With `orientation` False only the
    position is solved (C_pos, information), to tol_mm."""
    tol_mm = s.pose_tol_mm if tol_mm is None else tol_mm
    kin = device.kin
    TR, Tt = np.asarray(T[0], float), np.asarray(T[1], float)
    lam2 = s.ik_damping * s.ik_damping
    q = list(q0)
    for _ in range(iters):
        qr = np.radians(q)
        U = kin.flange(qr)
        ep = Tt - U.translation * 1000.0
        er = pin.log3(TR @ U.rotation.T)
        e_mm, e_deg = float(np.linalg.norm(ep)), math.degrees(float(np.linalg.norm(er)))
        if e_mm <= tol_mm * s.ik_exit_fraction and \
                (not orientation or e_deg <= s.pose_tol_deg * s.ik_exit_fraction):
            return q, e_mm, e_deg
        J6 = kin.jacobian(qr)
        if orientation:
            J = np.vstack([J6[:3] * 1000.0, J6[3:] * s.rot_scale_mm])
            e = np.concatenate([ep, er * s.rot_scale_mm])
        else:
            J, e = J6[:3] * 1000.0, ep
        try:
            y = np.linalg.solve(J @ J.T + lam2 * np.eye(len(e)), e)
        except np.linalg.LinAlgError:
            break
        dq = J.T @ y
        step = float(np.max(np.abs(dq)))
        if step > s.ik_max_step_rad:
            dq = dq * (s.ik_max_step_rad / step)
        q = nearest([q[k] + math.degrees(float(dq[k])) for k in range(device.n)], box)
    e_mm, e_deg = pose_error(T, device.flange_frame(q))
    return q, e_mm, e_deg


class DeviceSample(object):
    """`shapes`: [(q, flange frame)] uniform in the box and inside the URDF limits;
    `nearest(T, k)` the indices of the k shapes whose flange lies nearest T."""

    def __init__(self, device, box, in_limits, s):
        rnd = stream(s.seed_device)
        self.rot_scale_mm = s.rot_scale_mm
        self.shapes, rotations = [], []
        tries = 0
        while len(self.shapes) < s.device_samples and tries < DRAWS_PER_SAMPLE * \
                s.device_samples:
            tries += 1
            q = uniform_vector(rnd, [(iv.lo, iv.hi) for iv in box])
            if not in_limits(q):
                continue
            U = device.kin.flange(np.radians(q))
            self.shapes.append((q, (tuple(tuple(float(v) for v in row) for row in U.rotation),
                                    tuple(float(v) * 1000.0 for v in U.translation))))
            rotations.append(np.array(U.rotation))
        self.positions = np.array([T[1] for _q, T in self.shapes], float).reshape(-1, 3)
        self.rotations = rotations
        self.tree = cKDTree(self.positions) if self.shapes else None

    def nearest(self, T, k, pool=None):
        """The k (or `pool`) sample indices nearest T: of the NEAREST_OVERSAMPLE x k (or `pool`)
        nearest flange positions (scipy KDTree), those of least position plus rot_scale_mm per
        rad of rotation."""
        want = min(pool or NEAREST_OVERSAMPLE * k, len(self.shapes))
        if want <= 0:
            return []
        p, TR = np.asarray(T[1], float), np.asarray(T[0], float)
        _d, idx = self.tree.query(p, k=want)
        found = [int(i) for i in np.atleast_1d(idx)]

        def score(i):
            return float(np.linalg.norm(self.positions[i] - p)) + self.rot_scale_mm * float(
                np.linalg.norm(pin.log3(TR @ self.rotations[i].T)))
        found.sort(key=score)
        return found[:k] if pool is None else found[:pool]


class WitnessSearch(object):
    """Confirmed witnesses for targets (module docstring), inside the witness `box` and the
    robot's URDF limits (`in_limits`)."""

    def __init__(self, device, box, in_limits, s):
        self.device, self.box, self.in_limits, self.s = device, box, in_limits, s
        self.sample = DeviceSample(device, box, in_limits, s)

    def _seed_rounds(self, target, rng):
        """The seeds of steps 2 and 3 with their step counts (step 3 drawn from rng)."""
        s, smp = self.s, self.sample
        first = [nearest(target.q, self.box)] + \
            [smp.shapes[i][0] for i in smp.nearest(target.T, s.ik_seeds - 1)]
        pool = smp.nearest(target.T, 0, pool=SEED_POOL)
        n2 = s.ik_seeds2 * (2 if self.device.n >= DEEP_ARM_JOINTS else 1)
        extra = [smp.shapes[i][0] for i in (rng.sample(pool, min(len(pool), n2 // 2))
                                            if pool else [])]
        extra += [smp.shapes[rng.randrange(len(smp.shapes))][0]
                  for _ in range(n2 - len(extra))] if smp.shapes else []
        return [(first, s.ik_iters), (extra, s.ik_iters2)]

    def witnesses(self, target, rng):
        """Confirmed, distinct witnesses of the target (a generator; module docstring)."""
        s, dev = self.s, self.device
        found = []
        q = fits(target.q, self.box)
        if q is not None and dev.confirms(q, target.T, s.pose_tol_mm, s.pose_tol_deg)[0]:
            found.append(q)
            yield q
        for seeds, iters in self._seed_rounds(target, rng):
            for seed in seeds:
                if len(found) >= s.cf_tries:
                    return
                q, e_mm, e_deg = solve_ik(dev, target.T, seed, self.box, s, iters)
                if e_mm <= s.pose_tol_mm and e_deg <= s.pose_tol_deg and \
                        self.in_limits(q) and \
                        all(wrapped_distance(q, c) > s.dedupe_deg for c in found):
                    found.append(q)
                    yield q
