"""The five rules, in order. Each is a package exposing RULE (its number), TITLE, `check(arm)`
(returns a checker.common.results.RuleResult) and a `scorer3` module (how its result maps onto
a stored scorer-3 card, for checker/parity.py)."""
from . import (rule1_builds, rule2_matches_robot, rule3_no_extra_reach, rule4_coverage,
               rule5_printable)

RULES = (rule1_builds, rule2_matches_robot, rule3_no_extra_reach, rule4_coverage,
         rule5_printable)


def by_number(k):
    """The rule package of rule k (1 to 5)."""
    return RULES[k - 1]
