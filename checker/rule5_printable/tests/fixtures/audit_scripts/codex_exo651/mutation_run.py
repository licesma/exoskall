import copy, functools, importlib, io, json, os, sys, time, types, unittest
from pathlib import Path
from hashlib import sha256
root=Path(__file__).resolve().parents[1]/'review-369c29d'
sys.path.insert(0,str(root))
from checker.rule5_printable.tests import test_check as t
from checker.rule5_printable import parts
from checker.rule5_printable.outline import Outline
from checker.common import testing
original=importlib.import_module('checker.rule5_printable.check')
source=Path(original.__file__).read_text()
changes=[
('baseline','',''),
('discard_outline','outlines(part), web(part','Finding(), web(part'),
('discard_pad_outline',"gaps['pad'] = part.pad_outline().gap()","pass"),
('free_only_web','plate_webs(part.plate, faces, WEB_SAMPLE_MM)','plate_webs(part.plate, faces[:1], WEB_SAMPLE_MM)'),
('mating_only_web','plate_webs(part.plate, faces, WEB_SAMPLE_MM)','plate_webs(part.plate, faces[1:], WEB_SAMPLE_MM)'),
('skip_centre_radius',"under(b['r_mm'], BEND_R_MIN_MM) or ",''),
('ring_1p95','RING_MIN_MM = 2.0','RING_MIN_MM = 1.95'),
('width_24','SECTION_MIN_W_MM = 25.0','SECTION_MIN_W_MM = 24.0'),
('cap_149','BEND_TURN_MAX_DEG = 135.0','BEND_TURN_MAX_DEG = 149.0'),
('web_only_pass','RULE, TITLE, FAIL, reasons, numbers','RULE, TITLE, (PASS if all(r.code == "R5 web under 3.0" for r in reasons) else FAIL), reasons, numbers'),
('discard_mount_rings','+ mount_face_rings(part)', '+ []'),
('invert_web','if under(least, WEB_MIN_MM):','if not under(least, WEB_MIN_MM):'),
('early_exit_after_first_part','for part in placed:', 'for part in placed[:1]:'),
('skip_free_insert_face','insert_rings(part, faces) +', 'insert_rings(part, faces[1:]) +'),
('skip_mating_insert_face','insert_rings(part, faces) +', 'insert_rings(part, faces[:1]) +'),
('ignore_mixed_unplaced','if reasons:\n        return RuleResult','if unplaced and reasons:\n        return RuleResult(RULE, TITLE, NOT_CHECKED, unplaced, numbers, not_checked, information)\n    if reasons:\n        return RuleResult'),
]
# Cache deterministic fixture construction while leaving every check/decision/assertion live.
arm_cache={}
orig_arm=testing.arm_of
def arm_of(dump,key=None,**kw):
    cachekey=json.dumps((dump,key,kw),sort_keys=True).encode()
    cachekey=sha256(cachekey).digest()
    if cachekey not in arm_cache: arm_cache[cachekey]=orig_arm(copy.deepcopy(dump),key,**kw)
    return copy.copy(arm_cache[cachekey])
t.arm_of=testing.arm_of=arm_of
orig_add_box=t.add_box
planted={}
def add_box(arm,body,frame,centre_local,half):
    key=(arm.model,body,frame,centre_local,half)
    if key not in planted:
        arm.model=orig_arm(arm.dump,arm.key).model
        orig_add_box(arm,body,frame,centre_local,half)
        planted[key]=arm.model
    arm.model=planted[key]
    return arm
t.add_box=add_box
def memo(fn,key):
    results={}
    def call(*args):
        k=key(*args)
        if k not in results: results[k]=fn(*args)
        return results[k]
    return call
cache=functools.lru_cache(maxsize=None)
parts.PrintedPart.pad_outline=cache(parts.PrintedPart.pad_outline)
Outline.gap=cache(Outline.gap)
parts.Plate.faces=memo(parts.Plate.faces,lambda plate,model,rec,step,flush:(plate,model,id(rec),step,flush))
wrappers={
'printed_parts':cache(original.printed_parts),
'reference_pose':cache(original.reference_pose),
'bed_report':memo(original.bed_report,lambda parts,beds,*scalar:(tuple(parts),tuple(beds.items()),scalar)),
'part_count':memo(original.part_count,lambda parts,n:(tuple(parts),n)),
'printed_mass':memo(original.printed_mass,lambda parts,n,d:(tuple(parts),n,d)),
'plate_webs':memo(original.plate_webs,lambda plate,faces,s:(plate,tuple(faces),s)),
'insert_rings':memo(original.insert_rings,lambda part,faces:(part,tuple(faces))),
'rotor_pad_rings':cache(original.rotor_pad_rings),
'mount_face_rings':cache(original.mount_face_rings),
'bend_measures':memo(original.bend_measures,id),
'covered_heads':memo(original.covered_heads,lambda p,pose,r,fl:(p,tuple(pose),r,fl)),
'blocked_driver_paths':memo(original.blocked_driver_paths,lambda p,pose,r,l:(p,tuple(pose),r,l)),
}
for name,a,b in changes:
    src=source
    if a:
        assert src.count(a)==1,(name,a,src.count(a))
        src=src.replace(a,b)
    path=Path(__file__).resolve().parent/name/'check.py'
    path.parent.mkdir(exist_ok=True); path.write_text(src)
    mod=types.ModuleType(original.__name__)
    mod.__package__=original.__package__
    exec(compile(src,str(path),'exec'),mod.__dict__)
    mod.__dict__.update(wrappers)
    t._STORED.clear()
    t.check=mod.check
    t.WEB_MIN_MM=mod.WEB_MIN_MM
    t.OUTLINE_AGREE_TOL_MM=mod.OUTLINE_AGREE_TOL_MM
    buf=io.StringIO()
    start=time.monotonic()
    result=unittest.TextTestRunner(stream=buf).run(unittest.defaultTestLoader.loadTestsFromModule(t))
    print(name,result.testsRun,len(result.failures),len(result.errors),round(time.monotonic()-start,1),[x._testMethodName for x,err in result.failures+result.errors],flush=True)
    (path.parent/'results.txt').write_text(buf.getvalue())
    if name=='baseline' and not result.wasSuccessful(): break
