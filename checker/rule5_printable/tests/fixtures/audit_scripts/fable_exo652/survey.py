import sys
sys.path.insert(0, '/tmp/exo652/scratch')
from h import *
import os
for gen, key in (('gen-v0','yam'),('gen-v2','yam'),('gen-v0','piper')):
    d = stored_dump(key, gen)
    print('=====', gen, key, d.get('status'), 'keys', sorted(d.keys())[:60])
    for L in d['links']:
        if L['status'] != 'planned':
            print('  ', L['name'], L['status']); continue
        P = L['plate']
        print('  ', L['name'], 'attach', L.get('attach'), 'landing', L.get('landing'), 'sec', L['section']['width'], L['section']['thickness'],
              'pad r', L['pad']['r'], 'pad outline', bool(L['pad'].get('outline_xy')), bool(L['pad'].get('outline')),
              'plate z', P['z'], 'npoly', len(P['outline_xy']), 'nseg', len(P.get('outline') or []),
              'segs', [ (s['type'], round(s.get('r',0),2)) for s in L['centre_line']], 'stop', L.get('stop_block') and {k: L['stop_block'][k] for k in ('centre_deg','half_deg','r_in','r_out','z')})
    E = d.get('end_link')
    if E:
        print('  END', E.get('name'), E.get('status'), 'pad', E['pad'], 'stop', E.get('stop_block'), 'mount keys', sorted(E['mount'].keys()), 'z', E['mount']['z'])
        print('      outline_xy', E['mount'].get('outline_xy'))
        print('      pieces', len(E['mount'].get('pieces_xy') or []), E['mount'].get('pieces_xy'))
