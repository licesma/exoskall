import sys; sys.path.insert(0, "/tmp/exo646/scratch")
from h import *
from checker.common.collision import share_material
from checker.rule1_builds.check import CONNECT_OVERLAP_MM

print('--- end link (gen-v2 YAM)')
def v2(): return stored_dump('yam', 'gen-v2')
def bothv2(tag, d): return both(tag, d, 'yam', 'gen-v2')
bothv2('gen-v2 yam as stored', v2())
d = v2(); E = d['end_link']; print('   mount z', E['mount']['z'], 'pad', E['pad'], 'n pieces', len(E['mount']['pieces_xy']))
d = v2(); d['end_link']['mount']['z'] = [-50.0, -40.0]
bothv2('mount block z -50..-40 (48 mm below its pad top, inside the module)', d)
d = v2(); d['end_link']['mount']['z'] = [-100.0, -90.0]
bothv2('mount block z -100..-90 (far below the module)', d)
d = v2(); E = d['end_link']; sq = [[-4.0, -4.0], [4.0, -4.0], [4.0, 4.0], [-4.0, 4.0]]
E['mount']['pieces_xy'] = [sq]; E['mount']['outline_xy'] = sq
r = bothv2('mount block an 8 x 8 mm square on the axis (inside the 13.8 mm bore)', d)
arm = arm_of(d); parts = dict((p.role, p) for p in arm.model.link_parts[id(arm.dump['end_link'])])
print('      checker.common.collision.share_material(pad, mount, 0.5): %s; touching at all (0.0): %s' % (
    share_material(parts['pad'].prims, parts['mount'].prims, CONNECT_OVERLAP_MM), share_material(parts['pad'].prims, parts['mount'].prims, 0.0)))
d = v2(); d['end_link']['mount']['z'] = [8.0, 8.0]
bothv2('mount block of zero height (z 8..8)', d)
d = v2(); E = d['end_link']; E['mount']['pieces_xy'] = [[[x * 1.02, y * 1.02] for x, y in pc] for pc in E['mount']['pieces_xy']]
bothv2('mount block 2 percent larger (0.5 mm beyond the pad radius)', d)
d = v2(); d['end_link']['mount']['pieces_xy'] = []
bothv2('mount without pieces', d)
d = v2(); d['end_link']['pad']['z'] = [0.0, 1.0]; d['end_link']['mount']['z'][0] = 1.0
bothv2('end link pad 1 mm thick, mount from z 1', d)
d = v2(); d['end_link'] = None
bothv2('gen-v2 dump with end_link None', d)
d = v2(); del d['end_link']['frame_a']
bothv2('end link without frame_a', d)
d = v2(); d['end_link']['status'] = 'planned '; 
bothv2('end link status "planned " (trailing space)', d)
