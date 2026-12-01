import sys, json, copy, math, time
sys.path.insert(0, '/tmp/exo580/work')
import fp
S = fp.S
e, base = fp.load('yam')

def show(tag, d, extra=None, entry=e, urdf=None):
    try:
        r = fp.quick(d, entry, urdf)
    except Exception as ex:
        print('%-50s SCORER EXCEPTION %s: %s' % (tag, type(ex).__name__, ex)); return None
    print('%-50s %s' % (tag, fp.brief(r)))
    if extra:
        extra(r)
    return r

def j3a(lab):
    def f(r):
        row = [j for j in r['r3a']['joints'] if j['module'] == lab][0]
        v0 = [j for j in r['r3']['joints'] if j['module'] == lab][0]
        enc = [j for j in r['r2']['encoder']['joints'] if j['module'] == lab][0]
        print('     3a %s: passes=%s overtravel=%s why=%s | v0 codes %s | encoder zero pass=%s' % (
            lab, row['passes'], row.get('overtravel_deg'), row['why'][:70], v0['codes'], enc['pass']))
    return f

show('BASE', base, j3a('A4'))
d = copy.deepcopy(base); fp.link(d, 'link_45')['stop_block']['centre_deg'] += 5.0
show('C1 stop of joint4 turned 5 deg', d, j3a('A4'))
d = copy.deepcopy(base); fp.link(d, 'link_45')['stop_block']['half_deg'] -= 5.0
show('C2 stop block 5 deg narrower each side', d, j3a('A4'))
d = copy.deepcopy(base); fp.link(d, 'link_45')['stop_block']['half_deg'] -= 0.009
show('C2b stop 0.009 deg past each limit (under tol)', d, j3a('A4'))
d = copy.deepcopy(base); fp.link(d, 'link_45')['stop_block']['r_out'] = 20.5
show('C3 stop block ends at r 20.5: misses the joint stop', d, j3a('A4'))
d = copy.deepcopy(base); fp.link(d, 'link_45')['stop_block']['z'] = [-0.3, 0.0]
show('C4 stop block 0.3 mm tall: passes over the joint stop', d, j3a('A4'))
d = copy.deepcopy(base); d['module']['joint_stop']['r_in'] = 26.5; 
show('C5 dump module joint stop r_in 26.5 (no engagement)', d, j3a('A4'))
# lying module dims: joint stop sector 10 deg wider in the dump and link stop 10 narrower: real travel +10
d = copy.deepcopy(base); d['module']['joint_stop']['lo_deg'] -= 5.0; d['module']['joint_stop']['hi_deg'] += 5.0
fp.link(d, 'link_45')['stop_block']['half_deg'] -= 5.0
def flags(r):
    print('     module dims flagged vs doc:', S.check_module_dims(r['dump']['module']))
show('C6 dump claims a 25 deg joint stop, link stop 10 deg narrower', d, lambda r: (j3a('A4')(r), flags(r)))
# URDF with a wider class: joint of 360 deg, stop anywhere
