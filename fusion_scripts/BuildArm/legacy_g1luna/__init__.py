"""DEPRECATED. The frozen planner that produced the G1 and Gento Luna arms (EXO-526).

Esteban, 2026-11-30: keep the version of the algorithm that produced G1 and Luna so the arm
that was built stays reproducible, and know that it is deprecated. This package is a byte copy
of `armgen.py`, `sweepgen.py` and `pairgen.py` at commit 210c84b (git tag
`legacy-g1-luna-planner`), with only their imports of one another made package-relative.
`BuildArmGen` plans every spec that carries `'planner': 'legacy'` (G1_SPEC, LUNA_SPEC) with
these modules; YAM and every new robot use the CURRENT modules next to this package, which
have moved on (EXO-526) and no longer reproduce G1 or Luna.

Do not edit these files. A fix belongs in the current modules; if G1 or Luna ever need it,
they move to the current planner, which is a decision, not a patch.
"""
