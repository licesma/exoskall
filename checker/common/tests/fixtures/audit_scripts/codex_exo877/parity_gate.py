"""Two actual guard cases of parity.main, using round-4 iiwa and temporary card and
dump directories. Case 1: a required rule returns NOT_IMPLEMENTED. Case 2: a card and
dump have different combo counts. Both comparisons are incomplete; strict mode must
give a nonzero exit if it is used as the release gate."""
from pathlib import Path
import sys
sys.dont_write_bytecode=True
sys.path.insert(0,str(Path(__file__).resolve().parent))
from _env import ROOT
import tempfile,json
from types import SimpleNamespace
from checker import parity
from checker.common.testing import stored_dump
from checker.common.results import RuleResult
with tempfile.TemporaryDirectory() as tmp:
    base=Path(tmp)
    gen='gen-v3'; key='kuka_iiwa14'; d=stored_dump(key,'round-4')
    p0=base/(gen+'__criteria-v0__scorer-3')
    p1=base/(gen+'__criteria-v1__scorer-3')
    (p0/'dumps').mkdir(parents=True);p1.mkdir()
    (p0/'dumps'/(key+'.plan.json')).write_text(json.dumps(d))
    card={'rules':{},'planner':d['planner'],'plan_status':d['status'],'solve':dict(d['solve'])}
    parity.SCORES=str(base)
    parity.RULES=[SimpleNamespace(RULE=1,check=lambda a:RuleResult.not_implemented(1,'test','fixture stub'))]
    for state in ('stub','mismatch'):
        if state=='mismatch':
            card['solve']['combos_tried']=(card['solve'].get('combos_tried') or 0)+1
        (p1/(key+'.json')).write_text(json.dumps(card))
        print(state,'strict exit',parity.main(['--rules','1','--strict']),'expected nonzero')
