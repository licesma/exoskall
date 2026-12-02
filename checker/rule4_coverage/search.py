"""Step 3b: for one target, find device shapes that reach it, each one CONFIRMED by the device's
own forward kinematics (its flange within the pose tolerance of the target), each inside the
witness box (reach.witness_box: the travel from home inside the robot's URDF limits, so a
witness is a shape the robot itself can take; fix round, decision 2).

`WitnessSearch.witnesses(target, rng)` yields confirmed, distinct witnesses, in this order:
  1. the robot's own shape, every angle moved by whole turns into the box (a full-turn joint
     matches modulo a turn), when the device's flange there confirms. Same
     joint angles are NOT taken on trust: a chain that could not move its tip scored 2,000 of
     2,000 that way (Codex EXO-579);
  2. damped least squares on the device's own axes, every step clamped into the box, from
     the clamped robot shape and the `ik_seeds - 1` device samples nearest the target (by
     position plus `rot_scale_mm` per rad of rotation), `ik_iters` steps each; other inverse
     kinematics branches are found this way;
  3. `ik_seeds2` more seeds (twice on arms of 7 joints or more: Codex EXO-579, Panda's target 10
     needed its eighth seed; Fable EXO-587, 28 of 120 Panda targets given up had a free shape),
     half drawn from the 200 nearest samples, the rest from the whole sample, `ik_iters2` steps.
A solution within `dedupe_deg` (every joint) of one already yielded is skipped; at most
`cf_tries` witnesses are yielded. A target the search gives up on is not covered (unresolved):
the measure is a lower bound.

The device sample: `device_samples` shapes uniform in the box, hashed by flange position in
cells of `hash_mm`, the seeds of steps 2 and 3.

Ported from scorer-3 (tools/score_arm.py at df7949b: solve_linear, Workspace.ik, prepare,
nearest and the witness part of pose_test), the same draws in the same order; the box is new
(scorer-3 searched the travel, so a free joint gave witnesses beyond the robot's limits: Fable
EXO-718, YAM gen-v0 0.625 against 0.583).
"""
import math

from ..common.sampling import rng as stream, uniform_vector
from ..common.transforms import cross, mm, mt, mul, mv, norm, rot_log, sub, xf
from .device import pose_error, wrapped_distance
from .intervals import fits, nearest

SINGULAR = 1e-18              # a pivot under this: the linear system has no solution
HASH_RINGS = 10               # nearest(): rings of hash cells searched at most
SEED_POOL = 200               # step 3 draws half its seeds from this many nearest samples
NEAREST_OVERSAMPLE = 3        # nearest(): gather this many candidates per seed wanted
DEEP_ARM_JOINTS = 7           # arms with this many joints get twice the step-3 seeds
DRAWS_PER_SAMPLE = 4          # the device sample gives up after this many draws per shape


def solve_linear(A, b):
    """x with A x = b by Gaussian elimination with partial pivoting; None when singular."""
    n = len(b)
    M = [list(A[i]) + [b[i]] for i in range(n)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(M[r][c]))
        if abs(M[p][c]) < SINGULAR:
            return None
        M[c], M[p] = M[p], M[c]
        for r in range(c + 1, n):
            f = M[r][c] / M[c][c]
            if f:
                for k in range(c, n + 1):
                    M[r][k] -= f * M[c][k]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (M[r][n] - sum(M[r][k] * x[k] for k in range(r + 1, n))) / M[r][r]
    return x


def solve_ik(device, T, q0, box, s, iters, orientation=True, tol_mm=None):
    """Damped least squares from q0 towards the flange frame T, each step clamped into the
    box. Returns (q, position error mm, rotation error deg) by device FK. With
    `orientation` False only the position is solved (C_pos, information), to tol_mm."""
    tol_mm = s.pose_tol_mm if tol_mm is None else tol_mm
    model = device.model
    q = list(q0)
    for _ in range(iters):
        Ts, U = device.flange_pose(q)
        ep = sub(T[1], U[1])
        er = rot_log(mm(T[0], mt(U[0])))
        e_mm, e_deg = norm(ep), math.degrees(norm(er))
        if e_mm <= tol_mm * s.ik_exit_fraction and \
                (not orientation or e_deg <= s.pose_tol_deg * s.ik_exit_fraction):
            return q, e_mm, e_deg
        cols = []
        for i in range(device.n):
            w = mv(Ts[i][0], model.axis[i])
            p = xf(Ts[i], model.points[i])
            cols.append((cross(w, sub(U[1], p)), mul(w, s.rot_scale_mm)))
        e = list(ep) + (list(mul(er, s.rot_scale_mm)) if orientation else [])
        m = len(e)
        J = [[(c[0][r] if r < 3 else c[1][r - 3]) for c in cols] for r in range(m)]
        lam2 = s.ik_damping * s.ik_damping
        JJ = [[sum(J[r][k] * J[c][k] for k in range(device.n)) + (lam2 if r == c else 0.0)
               for c in range(m)] for r in range(m)]
        y = solve_linear(JJ, e)
        if y is None:
            break
        dq = [sum(J[r][k] * y[r] for r in range(m)) for k in range(device.n)]
        step = max(abs(v) for v in dq)
        if step > s.ik_max_step_rad:
            dq = [v * s.ik_max_step_rad / step for v in dq]
        q = nearest([q[k] + math.degrees(dq[k]) for k in range(device.n)], box)
    e_mm, e_deg = pose_error(T, device.flange_pose(q)[1])
    return q, e_mm, e_deg


class DeviceSample(object):
    """`shapes`: [(q, flange frame)] uniform in the box and inside the URDF limits;
    `nearest(T, k)` the indices of the k shapes whose flange lies nearest T."""

    def __init__(self, device, box, in_limits, s):
        rnd = stream(s.seed_device)
        self.hash_mm, self.rot_scale_mm = s.hash_mm, s.rot_scale_mm
        self.shapes, self.grid = [], {}
        tries = 0
        while len(self.shapes) < s.device_samples and tries < DRAWS_PER_SAMPLE * \
                s.device_samples:
            tries += 1
            q = uniform_vector(rnd, [(iv.lo, iv.hi) for iv in box])
            if not in_limits(q):
                continue
            T = device.flange_pose(q)[1]
            self.shapes.append((q, T))
            self.grid.setdefault(self._cell(T[1]), []).append(len(self.shapes) - 1)

    def _cell(self, p):
        return tuple(int(math.floor(v / self.hash_mm)) for v in p)

    def nearest(self, T, k, pool=None):
        """The k (or `pool`) sample indices nearest T: position plus rot_scale_mm per rad."""
        c = self._cell(T[1])
        want = pool or NEAREST_OVERSAMPLE * k
        found = []
        for ring in range(HASH_RINGS):
            found = []
            for dx in range(-ring, ring + 1):
                for dy in range(-ring, ring + 1):
                    for dz in range(-ring, ring + 1):
                        found.extend(self.grid.get((c[0] + dx, c[1] + dy, c[2] + dz), ()))
            if len(found) >= want:
                break

        def score(i):
            U = self.shapes[i][1]
            return norm(sub(U[1], T[1])) + self.rot_scale_mm * norm(rot_log(mm(T[0], mt(U[0]))))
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
