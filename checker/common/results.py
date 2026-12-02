"""What a rule returns, and how five rule results make an arm's verdict.

A rule's `check(arm)` returns one `RuleResult`:
  verdict      PASS, FAIL, NOT_CHECKED (the rule could not be judged on this arm, for a stated
               reason: it is not a pass) or NOT_IMPLEMENTED (the rule's code is not written yet);
  reasons      the named reasons behind a FAIL or a NOT_CHECKED, each a `Reason`: a stable code
               ('R1 link refused'), a sentence, and the numbers that make it (measured value,
               threshold, units in the key name);
  numbers      the rule's measurements by name (always reported, pass or fail; parity compares
               these with scorer-3), e.g. {'links_planned': 5, 'links_needed': 5};
  not_checked  what this verdict does NOT cover, one sentence each (a sampled sweep is not a
               certificate; a part the plan does not export cannot be measured);
  information  reported beside the verdict, never part of it (bed fit, rule 3's software half,
               the tool box share).

`arm_verdict(results)`: REPRODUCED only if all five rules PASS; FAILED if any rule FAILS;
otherwise NOT CHECKED (naming the rules that were not judged), so "not checked" can never be
read as a pass.

New in the checker (scorer-3 returned plain dicts with 'pass', 'reasons', 'codes').
"""

PASS = 'pass'
FAIL = 'fail'
NOT_CHECKED = 'not checked'
NOT_IMPLEMENTED = 'not implemented'
VERDICTS = (PASS, FAIL, NOT_CHECKED, NOT_IMPLEMENTED)

REPRODUCED = 'REPRODUCED'
FAILED = 'FAILED'
NOT_JUDGED = 'NOT CHECKED'


class Reason(object):
    """One named reason: a stable `code` (what the card counts), a `text` for people, and the
    `numbers` behind it ({'web_mm': 2.71, 'need_mm': 3.0})."""
    __slots__ = ('code', 'text', 'numbers')

    def __init__(self, code, text, numbers=None):
        if not code or not isinstance(code, str):
            raise ValueError('a reason needs a code')
        self.code, self.text, self.numbers = code, text, dict(numbers or {})

    def to_dict(self):
        return {'code': self.code, 'text': self.text, 'numbers': self.numbers}

    def __repr__(self):
        return 'Reason(%r, %r)' % (self.code, self.text)


class RuleResult(object):
    """The result of one rule on one arm (see the module docstring)."""

    def __init__(self, rule, title, verdict, reasons=(), numbers=None, not_checked=(),
                 information=None):
        if rule not in (1, 2, 3, 4, 5):
            raise ValueError('rule must be 1 to 5, got %r' % (rule,))
        if verdict not in VERDICTS:
            raise ValueError('verdict must be one of %r, got %r' % (VERDICTS, verdict))
        reasons = list(reasons)
        for r in reasons:
            if not isinstance(r, Reason):
                raise TypeError('reasons must be Reason objects, got %r' % (r,))
        if verdict == FAIL and not reasons:
            raise ValueError('a FAIL needs at least one named reason')
        if verdict == NOT_CHECKED and not reasons:
            raise ValueError('NOT CHECKED needs the reason it was not checked')
        self.rule, self.title, self.verdict = rule, title, verdict
        self.reasons = reasons
        self.numbers = dict(numbers or {})
        self.not_checked = list(not_checked)
        self.information = dict(information or {})

    @property
    def passed(self):
        return self.verdict == PASS

    @property
    def codes(self):
        return [r.code for r in self.reasons]

    @classmethod
    def not_implemented(cls, rule, title, what):
        """The stub result of a rule whose code is not written yet."""
        return cls(rule, title, NOT_IMPLEMENTED, not_checked=[what])

    def to_dict(self):
        return {'rule': self.rule, 'title': self.title, 'verdict': self.verdict,
                'reasons': [r.to_dict() for r in self.reasons], 'numbers': self.numbers,
                'not_checked': self.not_checked, 'information': self.information}


def arm_verdict(results):
    """(verdict, rules not judged) from the five RuleResults (any iterable: it is read once,
    EXO-880: an iterator holding a FAIL gave REPRODUCED): REPRODUCED only if all five pass;
    FAILED if any fails; else NOT CHECKED, with the rules that were not judged."""
    results = list(results)
    by = dict((r.rule, r) for r in results)
    missing = [k for k in (1, 2, 3, 4, 5) if k not in by]
    if any(r.verdict == FAIL for r in results):
        return FAILED, missing + [r.rule for r in results if r.verdict in (NOT_CHECKED,
                                                                           NOT_IMPLEMENTED)]
    if not missing and all(r.verdict == PASS for r in results):
        return REPRODUCED, []
    return NOT_JUDGED, sorted(missing + [r.rule for r in results if r.verdict != PASS])
