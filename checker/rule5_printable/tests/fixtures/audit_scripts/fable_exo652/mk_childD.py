import json
body = """Commit 369c29d, read knowing the rule, not the code.

## What works
check.py (266 lines) reads top to bottom: thresholds with their reasons, REASONS, six short sub-checks in the rule's order, `check()` last (33 lines). Measurements are in small sibling modules named after what they measure.

## Proposed changes, in order of value
1. Say which sub-checks are the owner's (web, screw_rings, bends, screw_heads) and which are additions (`outlines` an input check, `section` scorer-3's): today all six look alike.
2. `screw_heads()` also computes `blocked_driver_paths`, information, inside a verdict sub-check: move it to `check()`'s information block.
3. `from .bends import ... section as ribbon_section`: the name clash shows the section measure is misplaced in bends.py; make it `PrintedPart.section_mm`.
4. check.py 202: `turn_deg > BEND_TURN_MAX_DEG + MEAS_TOL_MM`, a mm tolerance on degrees; add `over()` beside `under()`.
5. Reason codes carry a threshold's value (`under 3.0`, `under 2.0`, `over 135 deg`): a changed constant leaves a code that lies. Kept for parity; rename at the switch-over.
6. Duplicates: the opening rectangle (rings.py 47-50, information.py 137-138, common/model.py 130-135); the mount block Outline (rings.py 99-100, 128-129); `on_circle` (rings.py 43) and `_at` (screw_heads.py 34). `pad_outline()` builds a new Outline on every call.
7. rings.py 134-135: features compared by position (`c2 != c`), and a feature without bounds silently skipped; use indices and always return a ring.
8. `INSERT_HEAD_CLEAR` lacks `_MM`; bare numbers remain in siblings (information.py 38 and 128, footprint.py 38, web.py 21).
9. The section has a threshold and no entry in NUMBERS.
10. Leftovers: "Source: score_arm..." in most docstrings and the empty `scorer3.CODE_MAP` (drop at the switch-over); the "pad rotor side" rings, a face that stopped being a seat with the fused top (exo-link.md 85-88).
11. parts.py 131 reads the label `m['joint']` (EXO-683 item 4).
"""
assert '—' not in body and len(body.split()) <= 300, len(body.split())
json.dump({"title": "EXO-652 detail: rule 5 code reading and proposed restructuring",
           "description": "How check.py reads as the rule; eleven concrete changes for the builder, with file and line.",
           "body_md": body, "parent": "EXO-652"}, open('/tmp/exo652/scratch/childD.json', 'w'))
print(len(body.split()))
