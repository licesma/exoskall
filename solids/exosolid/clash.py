"""Clash volumes on standard tools (EXO-816): every pair of parts, placed by pinocchio's forward
kinematics on the exported device URDF (pose.Device), intersected by manifold3d on the parts'
meshes (meshes.MeshSet). No own prefilter: manifold3d's boolean decides every pair.

Ours: the verdict (CLASH at 1 mm3 or more outside what the intended contacts allow), the
intended contacts (contacts.py: a list of pairs, zones with their class, and allowances, read
here; nothing is decided from a part's kind or a zone's name), NOT CHECKED for a part whose mesh
is not a closed manifold.

What the number means: manifold3d's exact overlap of the two MESHES, at chord TOL mm (angle ANG
rad) from the B-rep, the same chord on every part. Both error directions (EXO-876): an overlap
thinner than about the chord can read 0 (a 0.0026 mm penetration of a r 100 cylinder: 1.25 mm3
true, 0 here), and two curved faces in exact contact can read a small overlap (a r 26 pin in its
bore: 4.13 mm3 here, true 0). So, using manifold3d's own measures: a row over the line whose
overlap is no thicker on average than the chord (2 x volume / its surface area) is UNRESOLVED
NEAR THE LINE, not a CLASH; and a pair of parts on different bodies whose meshes do not overlap
but come within the chord of each other (manifold3d `min_gap`) is listed as near the line (an
overlap thinner than the chord there would read 0). Pairs on one body are fixed by construction
and pairs that already overlap inside their zones are not listed (min_gap is 0 for them). No second engine is run, and none overrules
the mesh.
"""
from . import meshes as MS

CLASH_MM3 = 1.0
REPORT_MM3 = 1e-3
UNRESOLVED = 'UNRESOLVED NEAR THE LINE'


def engine_text():
    return ('manifold3d boolean intersection of the parts\' meshes (build123d tessellation, chord %.3g mm and angle '
            '%.3g rad on every part), placed by pinocchio forward kinematics on the exported device URDF; every pair '
            'of parts, no prefilter' % (MS.TOL, MS.ANG))


def error_text():
    return ('both error directions of the mesh method: an overlap thinner than about the chord (%.3g mm) can read 0 '
            '(a true 1.25 mm3 reads 0); an exact fit of curved faces can read up to about area x chord as a clash '
            '(4.13 mm3 on a r 26 pin in its bore, true 0)' % MS.TOL)


def clash_rule():
    return ('CLASH: %g mm3 or more outside what the intended contacts allow that pair (contacts.json: zones, '
            'allowance); %s: such a row whose overlap is no thicker on average than the chord (2 x volume / surface '
            'area <= %g mm); sliver: %g to %g mm3; otherwise the class of the zone or allowance that holds it. %s'
            % (CLASH_MM3, UNRESOLVED, MS.TOL, REPORT_MM3, CLASH_MM3, error_text()))


class Zones(object):
    """The zone solids of the intended contacts as manifolds in their body frames (cached)."""

    def __init__(self, rest):
        self.rest = rest
        self.cache = {}

    def manifold(self, z):
        key = (z['name'], z['body'])
        if key not in self.cache:
            from . import contacts as CT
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
    rest, in_zone, per = inter, 0.0, {}
    for z in (entry or {}).get('zones') or []:
        zm = zones.manifold(z).transform(MS.affine(P[z['body']]))
        inside = (rest ^ zm).volume()
        per[z['name']] = inside
        rest = rest - zm
        in_zone += inside
    allow = ((entry or {}).get('allowance_mm3') or 0.0) + ((entry or {}).get('tolerance_mm3') or 0.0)
    outside = max(0.0, v - in_zone - allow)
    if entry is not None:
        row['intended'] = entry['rule']
        row['zones'] = per
        row['allowance_mm3'] = entry.get('allowance_mm3') or 0.0
    row['in_zone_mm3'] = in_zone
    row['outside_zone_mm3'] = outside
    where = (' outside %s' % ', '.join(['the %s' % z['name'] for z in entry['zones']] +
                                       (['an allowance of %.4g mm3' % allow] if allow else []))) if entry else ''
    if outside >= CLASH_MM3:
        area = rest.surface_area() if not allow else inter.surface_area()
        t = 2.0 * outside / area if area > 0 else 0.0
        row['mean_thickness_mm'] = t
        cls = (UNRESOLVED + ' (reads %.4g mm3 as a clash, no thicker on average than the chord: %.3g mm)' % (outside, t)
               if t <= MS.TOL else 'CLASH' + where)
    elif outside >= REPORT_MM3:
        cls = 'sliver (< %g mm3)%s' % (CLASH_MM3, where)
    elif in_zone >= REPORT_MM3:
        z = max(entry['zones'], key=lambda z: per[z['name']])
        cls = '%s (inside the %s)' % (z['class'], z['name'])
    elif entry is not None and v >= REPORT_MM3:
        cls = '%s (within the pair\'s own overlap, %.4g mm3)' % (entry.get('class') or 'intended', row['allowance_mm3'])
    else:
        cls = 'contact (under %g mm3)' % REPORT_MM3
    row['class'] = cls
    return row


def _near(ma, mb, tol):
    """manifold3d's own min_gap when the two boxes come within tol, else None."""
    a, b = ma.bounding_box(), mb.bounding_box()
    if any(a[k] > b[k + 3] + tol or b[k] > a[k + 3] + tol for k in range(3)):
        return None
    g = ma.min_gap(mb, tol)
    return g if g < tol else None


def run(parts, ms, P, entries, zones, fixed=None):
    """Every pair of parts at one pose. `entries`: contacts.by_pair of the intended list;
    `fixed`: a dict kept by the caller for pairs on one body (pose-independent, measured
    once). Returns the pose's block for the report."""
    n = len(parts)
    fixed = {} if fixed is None else fixed
    rows, not_checked, counts, near = [], [], {}, []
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
            if pa.body != pb.body and (row is None or row['volume_mm3'] < REPORT_MM3):
                g = _near(ms.posed(i, P[pa.body]), ms.posed(j, P[pb.body]), MS.TOL)
                if g is not None:
                    near.append({'a': pa.name, 'b': pb.name, 'min_gap_mm': g,
                                 'reads_mm3': row['outside_zone_mm3'] if row else 0.0})
    rows.sort(key=lambda r: -(r['volume_mm3'] or 0.0))
    return {'pairs_total': n * (n - 1) // 2, 'pairs_checked': n * (n - 1) // 2 - len(not_checked),
            'not_checked': not_checked, 'counts': counts, 'rows': rows,
            'near_line': near, 'chord_mm': MS.TOL,
            'engine': engine_text(), 'clash_rule': clash_rule()}
