import sys
sys.path.insert(0, '/tmp/exo652/scratch')
from h import *
def run(label, edit, key='piper', gen='gen-v0', part=None, rules=()):
    d = stored_dump(key, gen); edit(d)
    try:
        r = check(arm_of(copy.deepcopy(d), key))
        print('%-58s R5 %s %s' % (label, r.verdict, sorted(set(codes(r, part)))), ('| others %s' % others(d, key, rules)) if rules else '')
        return r
    except Exception as e:
        import traceback
        tb = traceback.extract_tb(sys.exc_info()[2])[-1]
        print('%-58s R5 RAISES %s: %s  (%s:%d)' % (label, type(e).__name__, str(e)[:80], tb.filename.split('checker/')[-1], tb.lineno))
# labels: the module's joint name
def joint_label(d): d['modules'][2]['joint'] = 'no_such_joint'
run('modules[2].joint = no_such_joint', joint_label)
def joint_swap(d): d['modules'][2]['joint'], d['modules'][1]['joint'] = d['modules'][1]['joint'], d['modules'][2]['joint']
run('modules 1 and 2 joint names swapped', joint_swap)
# missing optional fields
def no_stop_key(d): del link(d, 'link_23')['stop_block']['r_in']
run('link_23 stop_block without r_in', no_stop_key)
def no_outline(d): link(d, 'link_23')['plate']['outline'] = None
r = run('link_23 plate.outline None (polygon only)', no_outline, part='link_23')
def no_poly(d): link(d, 'link_23')['plate']['outline_xy'] = []
run('link_23 plate.outline_xy [] (segments only)', no_poly, part='link_23')
def no_section(d): del link(d, 'link_23')['section']
run('link_23 without section', no_section)
def no_mount(d): d['end_link']['mount'] = None
run('gen-v2 yam end link mount None', no_mount, key='yam', gen='gen-v2')
def mount_no_pieces(d): d['end_link']['mount']['pieces_xy'] = []
r = run('gen-v2 yam end link mount.pieces_xy [] (outline kept)', mount_no_pieces, key='yam', gen='gen-v2', part='end_A6')
def hole_only(d):
    mo = d['end_link']['mount']; del mo['outline_xy']; mo['holes'] = [{'x': 40.0, 'y': 0.0, 'r': 2.0}]; mo['pin'] = None
r = run('gen-v2 yam: one flange hole at x 40 (off the block), no outline', hole_only, key='yam', gen='gen-v2', part='end_A6')
if r: print('      mount face rings:', [x for x in r.information['parts']['end_A6']['rings'] if x['face'] == 'mount face'])
def hole_dup(d):
    mo = d['end_link']['mount']; mo['holes'] = [{'x': 15.0, 'y': 15.0, 'r': 2.0}, {'x': 15.0, 'y': 15.0, 'r': 2.0}]; mo['pin'] = None
r = run('gen-v2 yam: two flange holes on the same spot', hole_dup, key='yam', gen='gen-v2', part='end_A6')
if r: print('      mount face rings:', [(x['screw'], round(x['ring_mm'], 3), x['bound']) for x in r.information['parts']['end_A6']['rings'] if x['face'] == 'mount face'])
def hole_on_rotor_screw(d):
    mo = d['end_link']['mount']; mo['holes'] = [{'x': 15.0, 'y': 15.0, 'r': 2.0}, {'x': -15.0, 'y': 15.0, 'r': 2.0}]; mo['pin'] = {'x': 15.0, 'y': 15.0, 'r': 1.5}
r = run('gen-v2 yam: dowel pin concentric with a flange hole', hole_on_rotor_screw, key='yam', gen='gen-v2', part='end_A6')
if r: print('      mount face rings:', [(x['screw'], round(x['ring_mm'], 3), x['bound']) for x in r.information['parts']['end_A6']['rings'] if x['face'] == 'mount face'])
def end_refused(d): d['end_link']['status'] = 'refused'
r = run('gen-v2 yam end link refused', end_refused, key='yam', gen='gen-v2')
def end_off(d): d['end_link']['frame_a']['t'][0] += 1.0
r = run('gen-v2 yam end link 1 mm off its rotor', end_off, key='yam', gen='gen-v2')
