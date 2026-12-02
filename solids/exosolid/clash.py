"""Clash volumes on standard tools (EXO-816): every pair of parts, placed by pinocchio's forward
kinematics on the exported device URDF (pose.Device), intersected by manifold3d on the parts'
meshes (meshes.MeshSet). No own prefilter: manifold3d's boolean decides every pair.

Ours: the verdict (CLASH at 1 mm3 or more outside any intended zone), the intended contacts
(contacts.py: a list of pairs and zones, read here; nothing is decided from a part's label),
NOT CHECKED for a part whose mesh is not a closed manifold.

What the number means: manifold3d's exact overlap of the two MESHES, at chord TOL mm (angle
ANG rad) from the B-rep. An overlap thinner than about the chord can read 0 (a 0.0026 mm
penetration of a r 100 cylinder: 1.25 mm3 true, 0 here), and two curved faces in exact contact
can read a small overlap (a r 26 pin in its bore: about 4 mm3 here). No band is added and no
second engine is run; the chord is stated with every result.
"""
from . import contacts as CT
from . import meshes as MS

CLASH_MM3 = 1.0
REPORT_MM3 = 1e-3


def engine_text():
    return ('manifold3d boolean intersection of the parts\' meshes (OpenCascade tessellation, chord %.3g mm, '
            'angle %.3g rad), placed by pinocchio forward kinematics on the exported device URDF; every pair '
            'of parts, no prefilter' % (MS.TOL, MS.ANG))


def clash_rule():
    return ('CLASH: %g mm3 or more outside the zones the intended contacts list gives that pair (contacts.json); '
            'sliver: %g to %g mm3; intended: inside its zone (stop contact: inside the stop block); an overlap '
            'thinner than about the chord can be missed' % (CLASH_MM3, REPORT_MM3, CLASH_MM3))


class Zones(object):
    """The zone solids of the intended contacts as manifolds in their body frames (cached)."""

    def __init__(self, rest):
        self.rest = rest
        self.cache = {}

    def manifold(self, z):
        key = (z['name'], z['body'])
        if key not in self.cache:
            m, st, _v = MS.manifold_of(CT.zone_solid(z), frame=self.rest[z['body']])
            if st != 'NoError':
                raise ValueError('zone %s: mesh %s' % (z['name'], st))
            self.cache[key] = m
        return self.cache[key]


def pair(parts, ms, P, i, j, entry, zones):
    """One pair at one pose (P: the body placements): the row, or None when they do not
    overlap."""
    pa, pb = parts[i], parts[j]
    inter = ms.posed(i, P[pa.body]) ^ ms.posed(j, P[pb.body])
    v = inter.volume()
    if v <= 0.0:
        return None
    row = {'a': pa.name, 'b': pb.name, 'volume_mm3': v}
    in_zone = 0.0
    if entry is not None:
        rest, per = inter, {}
        for z in entry['zones']:
            zm = zones.manifold(z).transform(MS.affine(P[z['body']]))
            inside = (rest ^ zm).volume()
            per[z['name']] = inside
            rest = rest - zm
            in_zone += inside
        row['intended'] = entry['rule']
        row['zones'] = per
    outside = max(0.0, v - in_zone)
    row['in_zone_mm3'] = in_zone
    row['outside_zone_mm3'] = outside
    where = (' outside the %s' % ', '.join(z['name'] for z in entry['zones'])) if entry else ''
    if outside >= CLASH_MM3:
        cls = 'CLASH' + where
    elif outside >= REPORT_MM3:
        cls = 'sliver (< %g mm3)%s' % (CLASH_MM3, where)
    elif in_zone >= REPORT_MM3:
        held = max(row['zones'].items(), key=lambda kv: kv[1])[0]
        cls = ('stop contact (inside the %s)' if held.startswith('stop block') else 'intended (inside the %s)') % held
    else:
        cls = 'contact (under %g mm3)' % REPORT_MM3
    row['class'] = cls
    return row


def run(parts, ms, P, entries, zones, fixed=None):
    """Every pair of parts at one pose. `entries`: contacts.by_pair of the intended list;
    `fixed`: a dict kept by the caller for pairs on one body (pose-independent, measured
    once). Returns the pose's block for the report."""
    n = len(parts)
    fixed = {} if fixed is None else fixed
    rows, not_checked, counts = [], [], {}
    for i in range(n):
        for j in range(i + 1, n):
            pa, pb = parts[i], parts[j]
            if not (ms.usable[i] and ms.usable[j]):
                why = '; '.join('%s: mesh %s' % (parts[k].name, ms.status[k]) for k in (i, j) if not ms.usable[k])
                not_checked.append({'a': pa.name, 'b': pb.name, 'why': why})
                rows.append({'a': pa.name, 'b': pb.name, 'volume_mm3': None, 'class': 'NOT CHECKED', 'why': why})
                counts['NOT CHECKED'] = counts.get('NOT CHECKED', 0) + 1
                continue
            entry = entries.get(frozenset((pa.name, pb.name)))
            if pa.body == pb.body and (i, j) in fixed:
                row = fixed[(i, j)]
            else:
                row = pair(parts, ms, P, i, j, entry, zones)
                if pa.body == pb.body:
                    fixed[(i, j)] = row
            key = 'clear' if row is None else row['class'].split(' (')[0].split(' outside')[0]
            counts[key] = counts.get(key, 0) + 1
            if row is not None and row['volume_mm3'] >= REPORT_MM3:
                rows.append(dict(row))
    rows.sort(key=lambda r: -(r['volume_mm3'] or 0.0))
    return {'pairs_total': n * (n - 1) // 2, 'pairs_checked': n * (n - 1) // 2 - len(not_checked),
            'not_checked': not_checked, 'counts': counts, 'rows': rows,
            'engine': engine_text(), 'clash_rule': clash_rule()}
