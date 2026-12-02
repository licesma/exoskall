"""What one part of rule 2 found (2a, 2b, 2c and the two preconditions each return one)."""
from ..common.results import Reason


class Finding(object):
    """`failures` (named Reasons: the part fails), `unjudged` (named Reasons: the part could
    not be judged, NOT CHECKED unless another part fails), `numbers`, `information`,
    `not_covered` (sentences: what this part's pass does not cover)."""

    def __init__(self):
        self.failures, self.unjudged, self.not_covered = [], [], []
        self.numbers, self.information = {}, {}

    def fail(self, code, text, **numbers):
        self.failures.append(Reason(code, text, numbers))

    def cannot_judge(self, code, text, **numbers):
        self.unjudged.append(Reason(code, text, numbers))

    @property
    def passed(self):
        return not self.failures and not self.unjudged
