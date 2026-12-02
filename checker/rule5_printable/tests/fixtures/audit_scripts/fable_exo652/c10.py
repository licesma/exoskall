import sys
sys.path.insert(0, '/tmp/exo652/scratch')
from h import *
key = 'piper'
def run(label, edit, rules=(1,), part=None, key=key, gen='gen-v0', show_text=False):
    d = stored_dump(key, gen); edit(d)
    try:
        r = check(arm_of(copy.deepcopy(d), key))
        print('%-56s R5 %s %s' % (label, r.verdict, sorted(set(codes(r, part)))), '| others', others(d, key, rules) if rules else '')
        if show_text:
            for x in r.reasons:
                if part is None or x.numbers.get('part') == part: print('      ', x.text[:200])
        return r
    except Exception as e:
        import traceback
        print('%-56s R5 ERR %s: %s' % (label, type(e).__name__, str(e)[:150]))
        print('      ', traceback.format_exc().strip().splitlines()[-3].strip())
print('base others', others(stored_dump(key), key, (1, 2, 3)))
# pad thickness
def pad_z(z):
    def f(d): link(d, 'link_23')['pad']['z'] = z
    return f
run('link_23 pad z [0, 2] (2 mm pad)', pad_z([0.0, 2.0]), part='link_23', show_text=True)
run('link_23 pad z [0, 6.5]', pad_z([0.0, 6.5]), part='link_23', show_text=True)
# thin stop block: keep one contact face, shrink the block to 0.4 deg (0.14 mm at r 20)
def thin_stop(d):
    sb = link(d, 'link_23')['stop_block']
    lo = sb['centre_deg'] - sb['half_deg']
    sb['half_deg'] = 0.2; sb['centre_deg'] = lo + 0.2
r = run('link_23 stop block 0.4 deg wide (0.14 mm wall)', thin_stop, rules=(1, 2, 3), part='link_23')
def thin_stop_r(d):
    sb = link(d, 'link_23')['stop_block']; sb['r_in'] = 25.0
run('link_23 stop block r 25..26 (1 mm radial)', thin_stop_r, rules=(1, 3), part='link_23')
# pad chord outline (polygon only): chord at x = 13 cuts through the 0 deg counterbore; at x = 16.2 leaves 2.1
def chord(xc):
    def f(d):
        pts = []
        a0 = math.degrees(math.acos(xc / 26.0))
        n = 120
        for k in range(n + 1):
            a = math.radians(a0 + (360.0 - 2 * a0) * k / n)
            pts.append([26.0 * math.cos(a), 26.0 * math.sin(a)])
        link(d, 'link_23')['pad']['outline_xy'] = pts
    return f
for xc in (13.0, 16.0, 16.2, 14.7):
    r = run('link_23 pad chord at x = %.1f (polygon only)' % xc, chord(xc), part='link_23', show_text=True)
    if r: print('       ring_min', r.numbers['ring_min_mm'].get('link_23'), [(x['screw'], x['face'], round(x['ring_mm'], 3), x['bound']) for x in r.information['parts']['link_23']['rings'] if x['screw'].endswith(' 0 deg') and x['face'].startswith('pad')])
