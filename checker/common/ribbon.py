"""The link ribbon as the builder sweeps it: one W x T section along the dumped centre line.

A link's `centre_line` is a list of segments in world millimetres at home:
  {'type': 'line', 'p0', 'p1', 'n0', 'n1'[, 'roll_rad': [r0, r1]]}
  {'type': 'arc', 'p0', 'pm', 'p1', 'c', 'r', 'n0', 'n1'}
and `section` = {'width': W, 'thickness': T}. n0 / n1 are the PLANNER's own section normals at
each segment end (its model); the builder (BuildArmGen.build_ribbon at gen-v0) sweeps ONE
rectangle from the path start with zero twist, so the section the checker measures is the
first n0 carried along the path (`transported`): constant on a straight, turned with the
tangent on an arc, and turned about the tangent by a recorded roll (gen-v1 on: `roll_rad`
r0 to r1, linearly along that straight). Every rule that needs the ribbon uses these functions,
so all five measure one ribbon.

Ported unchanged from scorer-3 (tools/score_arm.py at df7949b): arc_info, seg_roll,
transported, seg_tangent, bore_skip, ribbon_pieces, section_walk, centre_samples, and the proxy
constants LINE_PIECE_MM and ARC_PIECE_DEG.
"""
import math

from .module import DOC_BORE_R, DOC_MODULE
from .transforms import add, cross, dot, from_cols, mtv, mul, mv, norm, rod, sub, unit

ARC_PIECE_DEG = 3.0           # proxy: a bend is boxes of at most this much turn
LINE_PIECE_MM = 40.0          # proxy: a straight is boxes of at most this length (and a roll
                              # zone one box per degree of roll)


ARC_AGREE_MM = 1e-6           # an arc's declared centre and radius are used (scorer-3's arc, bit for
                              # bit) only when the circle through its three points agrees with
                              # them, and the arc so rebuilt ends at p1, within this


def arc_info(sg):
    """(centre, radius, unit axis, e1 = unit from centre to p0, e2 = axis x e1, swept angle
    theta in rad) of an arc segment; the arc is c + r (e1 cos f + e2 sin f), f in [0, theta].
    The arc is the one through its THREE points p0, pm, p1 (what the builder draws): the
    dumped c and r are used only when they agree with it within ARC_AGREE_MM (`declared_arc`,
    scorer-3's formula, so stored proxies are unchanged); otherwise the arc is rebuilt from the
    points (`arc_from_points`; Codex EXO-651: a declared r of 14 for an arc drawn at 31 failed
    the bend rule). Raises ValueError when neither fixes an arc (check arc_is_degenerate).
    Source: score_arm.arc_info (EXO-653: the three points decide)."""
    declared = declared_arc(sg)
    if declared is not None and declared_agrees(sg, declared):
        return declared
    pts = arc_from_points(sg)
    if pts is not None:
        return pts
    if declared is not None:
        return declared
    raise ValueError('degenerate arc: p0, pm, p1 and c fix no arc')


def declared_arc(sg):
    """The arc as scorer-3 rebuilt it from the dumped c, r, p0 and pm (theta twice the angle
    to pm), or None when c, p0, pm fix no plane."""
    c, r = tuple(sg['c']), float(sg['r'])
    p0, pm = tuple(sg['p0']), tuple(sg['pm'])
    k = cross(sub(p0, c), sub(pm, c))
    if norm(k) <= 1e-12 or norm(sub(p0, c)) <= 1e-12:
        return None
    e1 = unit(sub(p0, c))
    kax = unit(k)
    e2 = cross(kax, e1)
    vm = sub(pm, c)
    theta = 2.0 * math.atan2(dot(vm, e2), dot(vm, e1))
    return c, r, kax, e1, e2, theta


def declared_agrees(sg, arc):
    """Does the declared arc agree with the three points: the circle through them has the
    declared centre and radius, and the declared arc ends at p1, all within ARC_AGREE_MM?"""
    c, r, _k, e1, e2, theta = arc
    p0, pm, p1 = tuple(sg['p0']), tuple(sg['pm']), tuple(sg['p1'])
    circ = circumcircle(p0, pm, p1)
    if circ is None:
        return False
    end = add(c, add(mul(e1, r * math.cos(theta)), mul(e2, r * math.sin(theta))))
    return (norm(sub(circ[0], c)) <= ARC_AGREE_MM and abs(circ[1] - r) <= ARC_AGREE_MM
            and norm(sub(end, p1)) <= ARC_AGREE_MM)


def arc_from_points(sg):
    """The arc through p0, pm and p1, from p0 to p1 by way of pm (centre and radius of their
    circle, theta the angle from p0 to p1 on the side holding pm), or None when they are
    collinear. The dumped c and r are not read."""
    p0, pm, p1 = tuple(sg['p0']), tuple(sg['pm']), tuple(sg['p1'])
    circ = circumcircle(p0, pm, p1)
    if circ is None:
        return None
    c, r = circ
    e1 = unit(sub(p0, c))
    kax = unit(cross(sub(p0, c), sub(pm, c)))
    e2 = cross(kax, e1)

    def angle(p):
        v = sub(p, c)
        return math.atan2(dot(v, e2), dot(v, e1)) % (2.0 * math.pi)
    am, a1 = angle(pm), angle(p1)
    if a1 < am:                                   # pm lies beyond p1 this way: go round the other
        kax, e2 = mul(kax, -1.0), mul(e2, -1.0)
        a1 = 2.0 * math.pi - a1
    return c, r, kax, e1, e2, a1


def seg_roll(sg):
    """The roll (rad) the section turns through along a straight: r1 - r0 of `roll_rad`, 0 when
    the segment records none. Source: score_arm.seg_roll."""
    r = sg.get('roll_rad')
    return (float(r[1]) - float(r[0])) if r else 0.0


def transported(link):
    """Per segment, (n at its start, n at its end) of the swept section: the first segment's
    n0 carried along the path (made square to each straight, turned by any recorded roll,
    turned with the tangent about each arc's axis). Source: score_arm.transported."""
    out = []
    n = None
    for sg in link['centre_line']:
        if n is None:
            n = tuple(sg['n0'])
        if sg['type'] == 'line':
            p0, p1 = tuple(sg['p0']), tuple(sg['p1'])
            if norm(sub(p1, p0)) > 1e-12:
                tt = unit(sub(p1, p0))
                n = unit(sub(n, mul(tt, dot(n, tt))))
                da = seg_roll(sg)
                if da:
                    # a twist zone: the section turns about the tangent along the straight
                    n1 = mv(rod(tt, da), n)
                    out.append((n, n1))
                    n = n1
                    continue
            out.append((n, n))
        else:
            c, r, kax, e1, e2, theta = arc_info(sg)
            n0 = unit(sub(n, mul(e2, dot(n, e2))))
            n1 = mv(rod(kax, theta), n0)
            out.append((n0, n1))
            n = n1
    return out


def seg_tangent(sg, end):
    """Unit tangent of a centre line segment at its start (end 0) or its end (end 1); None for
    a zero-length straight or a degenerate arc. Source: score_arm.seg_tangent."""
    p0, p1 = tuple(sg['p0']), tuple(sg['p1'])
    if sg['type'] == 'line':
        d = sub(p1, p0)
        return unit(d) if norm(d) > 1e-12 else None
    c, pm = tuple(sg['c']), tuple(sg['pm'])
    nrm = cross(sub(p0, c), sub(pm, c))
    if norm(nrm) < 1e-12:
        return None
    nrm = unit(nrm)
    return unit(cross(nrm, sub(p1 if end else p0, c)))


def bore_skip(link, FA):
    """How much (mm) of the first straight lies over the pad's centre bore (r DOC_BORE_R about
    the pad module's axis; FA = that module's frame): the builder cuts that hole through pad,
    top and ribbon, so the proxy ribbon starts where its centre line leaves the bore.
    Source: score_arm.bore_skip. EXO-653: a straight that starts outside the hole's height
    (bore_z_range: the fused top's journal to the pad's face) is not in the hole (Codex
    EXO-645: a ribbon moved 1,000 mm along the axis was still cut away as if in the bore)."""
    if not link['centre_line'] or link['centre_line'][0]['type'] != 'line':
        return 0.0
    sg = link['centre_line'][0]
    p0 = mtv(FA[0], sub(tuple(sg['p0']), FA[1]))
    p1 = mtv(FA[0], sub(tuple(sg['p1']), FA[1]))
    z_lo, z_hi = bore_z_range(link)
    if math.hypot(p0[0], p0[1]) >= DOC_BORE_R or not z_lo <= p0[2] <= z_hi:
        return 0.0
    L = norm(sub(p1, p0))
    if L < 1e-9:
        return 0.0
    d = mul(sub(p1, p0), 1.0 / L)
    a = d[0] ** 2 + d[1] ** 2
    if a < 1e-12:
        return 0.0
    b = 2.0 * (p0[0] * d[0] + p0[1] * d[1])
    c = p0[0] ** 2 + p0[1] ** 2 - DOC_BORE_R ** 2
    s = (-b + math.sqrt(max(0.0, b * b - 4 * a * c))) / (2 * a)
    if d[2] > 1e-12:                                  # it leaves the hole through its top
        s = min(s, (z_hi - p0[2]) / d[2])
    elif d[2] < -1e-12:                               # ... or through its bottom
        s = min(s, (z_lo - p0[2]) / d[2])
    return max(0.0, min(L, s))


def bore_z_range(link):
    """(bottom, top) of the centre hole in the pad module's frame: from the bottom of the
    fused top's journal (DOC_MODULE) to the face of the link's own pad."""
    return (DOC_MODULE['fused_top']['journal_z'][0], max(float(z) for z in link['pad']['z']))


def ribbon_pieces(link, skip_start=0.0):
    """Boxes covering the swept W x T section, each (centre, R with columns (tangent, width
    direction, n), half extents, segment index). Straights: pieces of at most LINE_PIECE_MM
    (one per degree of roll in a twist zone, grown to cover the turned corners); bends: pieces
    of at most ARC_PIECE_DEG, lengthened to close the outer wedge. `skip_start` mm of the first
    straight are left out (the bore). Source: score_arm.ribbon_pieces."""
    W = float(link['section']['width'])
    T = float(link['section']['thickness'])
    out = []
    frames = transported(link)
    for si, sg in enumerate(link['centre_line']):
        n_start = frames[si][0]
        if sg['type'] == 'line':
            p0, p1 = tuple(sg['p0']), tuple(sg['p1'])
            if si == 0 and skip_start > 0.0:
                Lr = norm(sub(p1, p0))
                if skip_start >= Lr - 1e-9:
                    continue
                p0 = add(p0, mul(sub(p1, p0), skip_start / Lr))
            L = norm(sub(p1, p0))
            if L < 1e-9:
                continue
            t = unit(sub(p1, p0))
            da = seg_roll(sg)
            k = max(1, int(math.ceil(L / LINE_PIECE_MM)),
                    int(math.ceil(abs(math.degrees(da)) / 1.0)))
            for j in range(k):
                a = add(p0, mul(sub(p1, p0), j / float(k)))
                b = add(p0, mul(sub(p1, p0), (j + 1) / float(k)))
                n = mv(rod(t, da * (j + 0.5) / k), n_start) if da else n_start
                wd = cross(t, n)
                # a twisting piece: its section turns by da / k; the box at the middle
                # section is grown to cover the corners at both ends
                hd = abs(da) / k / 2.0
                gt = W / 2.0 * math.sin(hd)
                gw = T / 2.0 * math.sin(hd)
                out.append((mul(add(a, b), 0.5), from_cols(t, wd, n),
                            (L / k / 2.0, W / 2.0 + gw, T / 2.0 + gt), si))
        else:
            c, r, kax, e1, e2, theta = arc_info(sg)
            n0 = n_start
            m = max(1, int(math.ceil(math.degrees(theta) / ARC_PIECE_DEG - 1e-9)))
            dlt = theta / m
            for j in range(m):
                fa, fb = j * dlt, (j + 1) * dlt
                fm = (fa + fb) / 2.0
                Pa = add(c, add(mul(e1, r * math.cos(fa)), mul(e2, r * math.sin(fa))))
                Pb = add(c, add(mul(e1, r * math.cos(fb)), mul(e2, r * math.sin(fb))))
                radial = add(mul(e1, math.cos(fm)), mul(e2, math.sin(fm)))
                tan = add(mul(e1, -math.sin(fm)), mul(e2, math.cos(fm)))
                n = mv(rod(kax, fm), n0)
                n = unit(sub(n, mul(tan, dot(n, tan))))
                wd = cross(tan, n)
                sag = r * (1.0 - math.cos(dlt / 2.0))
                h_rad = T / 2.0 * abs(dot(radial, n)) + W / 2.0 * abs(dot(radial, wd))
                ext = h_rad * math.tan(dlt / 2.0)
                chord = norm(sub(Pb, Pa))
                centre = add(mul(add(Pa, Pb), 0.5), mul(radial, sag / 2.0))
                out.append((centre, from_cols(tan, wd, n),
                            (chord / 2.0 + ext, W / 2.0 + sag / 2.0, T / 2.0 + sag / 2.0), si))
    return out


def section_walk(link, step):
    """(point, tangent, n, width direction) of the swept section every `step` mm along the
    path, both ends of each segment included. Source: score_arm.section_walk."""
    out = []
    frames = transported(link)
    for si, sg in enumerate(link['centre_line']):
        n0 = frames[si][0]
        if sg['type'] == 'line':
            p0, p1 = tuple(sg['p0']), tuple(sg['p1'])
            Ln = norm(sub(p1, p0))
            if Ln < 1e-12:
                continue
            tt = unit(sub(p1, p0))
            da = seg_roll(sg)
            k = max(1, int(math.ceil(Ln / step)))
            for j in range(k + 1):
                n = mv(rod(tt, da * j / float(k)), n0) if da else n0
                out.append((add(p0, mul(sub(p1, p0), j / float(k))), tt, n, cross(tt, n)))
        else:
            c, r, kax, e1, e2, theta = arc_info(sg)
            k = max(1, int(math.ceil(r * theta / step)))
            for j in range(k + 1):
                f = theta * j / k
                pt = add(c, add(mul(e1, r * math.cos(f)), mul(e2, r * math.sin(f))))
                tt = add(mul(e1, -math.sin(f)), mul(e2, math.cos(f)))
                n = mv(rod(kax, f), n0)
                out.append((pt, tt, n, cross(tt, n)))
    return out


def centre_samples(L, step):
    """(point, length it stands for) along the centre line, about `step` mm apart (segment
    midpoints of equal pieces). Source: score_arm.centre_samples."""
    out = []
    for sg in L['centre_line']:
        if sg['type'] == 'line':
            p0, p1 = tuple(sg['p0']), tuple(sg['p1'])
            Ln = norm(sub(p1, p0))
            k = max(1, int(math.ceil(Ln / step)))
            for j in range(k):
                out.append((add(p0, mul(sub(p1, p0), (j + 0.5) / k)), Ln / k))
        else:
            c, r, _kax, e1, e2, theta = arc_info(sg)
            k = max(1, int(math.ceil(r * theta / step)))
            for j in range(k):
                f = theta * (j + 0.5) / k
                out.append((add(c, add(mul(e1, r * math.cos(f)), mul(e2, r * math.sin(f)))),
                            r * theta / k))
    return out


# ------------------------------------------------------------------ EXO-653: validation, the core

ARC_DEGENERATE_MM = 1e-9      # an arc whose p0 and pm lie this close to one line through its
                              # centre has no plane: degenerate


def arc_is_degenerate(sg):
    """Do the arc's three points p0, pm, p1 fail to fix a circle (they are collinear or
    repeat)? The builder cannot draw it, whatever its declared c and r."""
    return circumcircle(tuple(sg['p0']), tuple(sg['pm']), tuple(sg['p1'])) is None


def circumcircle(a, b, c):
    """(centre, radius) of the circle through three points, None when they are collinear."""
    ab, ac = sub(b, a), sub(c, a)
    n = cross(ab, ac)
    nn = dot(n, n)
    if nn <= ARC_DEGENERATE_MM ** 2:
        return None
    w = add(mul(cross(n, ab), dot(ac, ac)), mul(cross(ac, n), dot(ab, ab)))
    centre = add(a, mul(w, 1.0 / (2.0 * nn)))
    return centre, norm(sub(a, centre))


def arc_defects(sg):
    """How far an arc's own record disagrees with itself, from ALL THREE defining points (the
    builder draws the arc through p0, pm and p1; scorer-3 rebuilt it from c, r, p0 and pm):
      'end_off_mm'     the arc rebuilt from (c, r, p0, pm) ends this far from the dumped p1;
      'centre_off_mm'  the circle through p0, pm, p1 has its centre this far from c;
      'radius_off_mm'  ... and its radius this far from r;
    or {'degenerate': True} when the three points fix no arc. Measured; no tolerance applied
    here (`arc_info` uses the three points whenever these exceed ARC_AGREE_MM).
    New in the checker (Codex EXO-645: a 17 deg entry kink passed, p1 being ignored)."""
    if arc_is_degenerate(sg):
        return {'degenerate': True}
    p0, pm, p1 = tuple(sg['p0']), tuple(sg['pm']), tuple(sg['p1'])
    circ = circumcircle(p0, pm, p1)
    declared = declared_arc(sg)
    if declared is None:
        return {'degenerate': False, 'end_off_mm': None, 'centre_off_mm': None,
                'radius_off_mm': None, 'declared': 'c, p0 and pm fix no plane'}
    c, r, _k, e1, e2, theta = declared
    end = add(c, add(mul(e1, r * math.cos(theta)), mul(e2, r * math.sin(theta))))
    return {'degenerate': False, 'end_off_mm': norm(sub(end, p1)),
            'centre_off_mm': norm(sub(circ[0], tuple(sg['c']))),
            'radius_off_mm': abs(circ[1] - float(sg['r']))}


def segment_is_degenerate(sg):
    """A zero-length straight, or an arc that fixes no plane: it has no tangent."""
    if sg['type'] == 'line':
        return norm(sub(tuple(sg['p1']), tuple(sg['p0']))) <= 1e-12
    return arc_is_degenerate(sg)


def path_turns_deg(link):
    """[(k, turn deg)]: how much the centre line's tangent turns from the last segment before k
    that has a tangent to segment k, for every segment k that has one (a zero-length straight
    or a degenerate arc between two segments no longer hides the corner they make; Codex
    EXO-645). Arc tangents come from the arc as the proxy sweeps it (c, p0, pm)."""
    out = []
    prev = None
    for k, sg in enumerate(link['centre_line']):
        if segment_is_degenerate(sg):
            continue
        t0 = seg_tangent(sg, 0) if sg['type'] == 'line' else arc_tangent(sg, 0)
        if prev is not None:
            out.append((k, math.degrees(math.acos(max(-1.0, min(1.0, dot(prev, t0)))))))
        prev = seg_tangent(sg, 1) if sg['type'] == 'line' else arc_tangent(sg, 1)
    return out


def arc_tangent(sg, end):
    """Unit tangent of an arc as rebuilt from (c, p0, pm) at its start (end 0) or its end."""
    _c, _r, _k, e1, e2, theta = arc_info(sg)
    f = theta if end else 0.0
    return add(mul(e1, -math.sin(f)), mul(e2, math.cos(f)))


def ribbon_core(link, e, skip_start=0.0):
    """The swept section shrunk by e as ONE solid, for measuring where it shares material: the
    boxes of `ribbon_pieces`, each shrunk by e across the section (width and thickness) and only
    the sweep's two free ends shrunk by e along the path; the seams between boxes are inside
    the solid and are not eroded. So the core does not depend on how a straight is split into
    records (Codex EXO-645: 100 collinear records of 0.355 mm each vanished under per-box
    erosion). Returns (centre, R, half extents) per box of `ribbon_pieces`, in its order, None
    for a box whose core vanishes."""
    pieces = ribbon_pieces(link, skip_start=skip_start)
    out = []
    last = len(pieces) - 1
    for k, (c, R, h, _si) in enumerate(pieces):
        ht, hw, hn = h[0], h[1] - e, h[2] - e
        t = (R[0][0], R[1][0], R[2][0])
        for at_end, sign in ((k == 0, 1.0), (k == last, -1.0)):
            if at_end:
                ht -= e / 2.0
                c = add(c, mul(t, sign * e / 2.0))
        out.append((c, R, (ht, hw, hn)) if min(ht, hw, hn) > 0.0 else None)
    return out
