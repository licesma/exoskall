"""Seeded sampling: every sampled number of the checker is repeatable.

Each sampled check draws from its own `random.Random(seed)` stream, with its seed a named
constant, so a re-run gives the same numbers and two generator versions are compared on paired
samples. The seeds scorer-3 used are listed in SCORER3_SEEDS; a rule that ports a sampled check
keeps its seed (parity with the stored cards depends on it) and states it on its result.

The streams are the standard library's `random.Random` (scorer-3's, so every draw is the same);
`uniform_vector` is the expression scorer-3 writes inline everywhere ([rnd.uniform(a, b) for
a, b in intervals]). The Wilson interval is scipy's (scipy.stats.binomtest(k, n).proportion_ci,
method 'wilson'; scorer-3's own formula agreed to 3.3e-16 on every k for n up to 4,000,
EXO-885) and `grid` is numpy's arange with b appended (EXO-885: standard libraries, not own
code). Source: tools/score_arm.py at df7949b (grid, wilson; z 1.96 is scorer-3's C_POSE_Z).
"""
import random

import numpy as np
from scipy.stats import binomtest, norm

# The seeds of scorer-3 and what they drive (keep them to reproduce its numbers):
SCORER3_SEEDS = {
    'touch_sweep': 535,        # RANDOM_SEED: rule 4 v0 random whole-arm poses (information)
    'axes_fk_poses': 536,      # RANDOM_SEED + 1: rule 2 random poses re-comparing the axes
    'coverage': 5352,          # C_SEED: C_pos robot shapes (coverage information)
    'coverage_device': 5353,   # C_SEED + 1: the device sample G
    'coverage_targets': 5354,  # C_SEED + 2: rule 4 targets (C_pose_cf)
    'coverage_task': 5355,     # C_SEED + 3: task region targets
    'coverage_ik': 5356,       # C_SEED + 4: extra IK seeds
    'robot_self_collision': 5353,   # R3B_SEED: rule 3b device poses (same number as
                                    # coverage_device, a separate stream)
    'mesh_kmeans': 7,          # robot mesh pieces (checker.common.robot_collision)
}


def rng(seed):
    """A private random stream for one sampled check."""
    return random.Random(seed)


def uniform_vector(rnd, intervals):
    """One joint vector drawn uniformly in the box of (a, b) intervals, in order (the draw
    sequence scorer-3 uses everywhere)."""
    return [rnd.uniform(a, b) for a, b in intervals]


GRID_END_EPS = 1e-9            # a grid point this close below b is b (scorer-3's grid)


def grid(a, b, step):
    """a, a + step, ... below b (numpy.arange: a + k step, not a running sum), then b itself
    (b always included). Source: score_arm.grid."""
    return [float(x) for x in np.arange(a, b - GRID_END_EPS, step)] + [b]


def wilson(k, n, z=1.96):
    """Wilson score interval (low, high) of a share k / n at the normal quantile z
    (scipy.stats.binomtest(k, n).proportion_ci, method 'wilson', at the confidence z stands
    for); (0, 1) for n = 0 (no sample says nothing; scipy refuses n = 0).
    Source: score_arm.wilson."""
    if n <= 0:
        return 0.0, 1.0
    ci = binomtest(int(k), int(n)).proportion_ci(confidence_level=2.0 * norm.cdf(z) - 1.0,
                                                 method='wilson')
    return float(ci.low), float(ci.high)
