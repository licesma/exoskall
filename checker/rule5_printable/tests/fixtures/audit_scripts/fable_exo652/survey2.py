import sys
sys.path.insert(0, '/tmp/exo652/scratch')
from h import *
import os, collections
from checker.common.ribbon import arc_info
D = '/tmp/exo652/src/scores/gen-v0__criteria-v0/dumps'
secs = collections.Counter(); pads = collections.Counter(); padout = 0; rolls = 0; arcs = []
platez = collections.Counter(); stops = collections.Counter(); rmis = []
for f in sorted(os.listdir(D)):
    if not f.endswith('.plan.json'): continue
    d = load_json(os.path.join(D, f))
    for L in d.get('links') or []:
        if L['status'] != 'planned': continue
        secs[(L['section']['width'], L['section']['thickness'])] += 1
        pads[L['pad']['r']] += 1
        padout += bool(L['pad'].get('outline_xy'))
        platez[tuple(L['plate']['z'])] += 1
        stops[L.get('stop_block') is not None] += 1
        for sg in L['centre_line']:
            if sg.get('roll_rad'): rolls += 1
            if sg['type'] == 'arc':
                c, r, ax, e1, e2, th = arc_info(sg)
                d0 = math.dist(sg['p0'], sg['c']); d1 = math.dist(sg['p1'], sg['c']); dm = math.dist(sg['pm'], sg['c'])
                arcs.append((round(r, 3), round(math.degrees(th), 1)))
                rmis.append(max(abs(d0 - r), abs(d1 - r), abs(dm - r)))
print('sections', secs); print('pad r', pads, 'pad outlines', padout); print('plate z', platez); print('stops', stops, 'rolls', rolls)
print('arcs n', len(arcs), 'r set', collections.Counter(a[0] for a in arcs), 'max turn', max(a[1] for a in arcs), 'max |p-c| - r', max(rmis))
