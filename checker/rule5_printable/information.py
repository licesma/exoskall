"""Information beside rule 5's verdict, never part of it: bed fit, printed mass, part count.

Bed fit (owner, 2026-12-01: information only): each printed part laid on its largest face (the
thinnest of the axis directions of its pad module's frame and, for a link, its plate's frame
taken as up), its footprint the minimum-area rectangle in that plane, and whether it fits each
printer's bed lying straight (along the bed's edges) or turned on the bed (the diagonal).
Proxy extents (fillets and labels left out). Source: score_arm.bed_fit and prim_vertices
(tools/score_arm.py at df7949b); here the fused rotor top is counted (it is printed with the
link, exo-link.md "The fused rotor end"), and the end link is measured too.

Printed mass: each part's volume from its proxies, solid, as score_arm.link_volume estimates a
link (pad, fused top, stop block, the ribbon outside pad and plate, the plate less the
opening); the end link's pad, top, stop and mount block; each module's printed stator and
rotor bottom (checker.common.module.STATOR_CM3, BOTTOM_CM3), the stator with its OWN joint stop
block (checker.common.module.stator_cm3: a per-joint block of another size, EXO-736).
"""
import math

from ..common.geometry2d import point_in_poly, poly_area
from ..common.module import BOTTOM_CM3, DOC_MODULE, stator_cm3
from ..common.ribbon import centre_samples
from ..common.transforms import add, col, cross, dot, mtv, mv, sub
from .screw_heads import blocked_driver_paths, clearance_contacts

UNPRINTED_ROLES = ('rotor_heads', 'insert_heads')   # bought screws, not printed


def prim_vertices(p):
    """Corner points (world mm, home) of a convex proxy; a cylinder by 16 points per end.
    Source: score_arm.prim_vertices."""
    out = []
    if p.kind == 'box':
        for sx in (-1, 1):
            for sy in (-1, 1):
                for sz in (-1, 1):
                    out.append(add(mv(p.R, (sx * p.dims[0], sy * p.dims[1], sz * p.dims[2])),
                                   p.t))
    elif p.kind == 'cyl':
        r, z0, z1 = p.dims
        for k in range(16):
            a = 2 * math.pi * k / 16
            for z in (z0, z1):
                out.append(add(mv(p.R, (r * math.cos(a), r * math.sin(a), z)), p.t))
    elif p.kind == 'prism':
        poly, z0, z1 = p.dims
        for (x, y) in poly:
            for z in (z0, z1):
                out.append(add(mv(p.R, (x, y, z)), p.t))
    elif p.kind == 'hull':
        out.extend(add(mv(p.R, q), p.t) for q in p.dims[0])
    return out


def lying_extent(part, footprint_step_deg):
    """(height, width, length) mm of the part laid on its largest face, footprint the
    smallest-area rectangle found turning it every `footprint_step_deg`."""
    pts = [v for px in part.proxies if px.role not in UNPRINTED_ROLES for p in px.prims
           for v in prim_vertices(p)]
    frames = [part.pad_frame[0]] + ([part.plate.R] if part.plate is not None else [])
    best = None
    for R0 in frames:
        for k in range(3):
            up, e1 = col(R0, k), col(R0, (k + 1) % 3)
            e2 = cross(up, e1)
            hs = [dot(v, up) for v in pts]
            h = max(hs) - min(hs)
            if best is not None and h > best[0] + 1e-9:
                continue
            xy = [(dot(v, e1), dot(v, e2)) for v in pts]
            for s in range(int(round(90.0 / footprint_step_deg))):
                c = math.cos(math.radians(s * footprint_step_deg))
                sn = math.sin(math.radians(s * footprint_step_deg))
                xs = [x * c + y * sn for x, y in xy]
                ys = [-x * sn + y * c for x, y in xy]
                a, b = max(xs) - min(xs), max(ys) - min(ys)
                cand = (h, a * b, max(a, b), min(a, b))
                if best is None or cand[0] < best[0] - 1e-9 or (
                        abs(cand[0] - best[0]) <= 1e-9 and cand[1] < best[1]):
                    best = cand
    h, _area, length, width = best
    return h, width, length


def bed_fit(extent, bed, turn_step_deg):
    """{'straight': bool, 'diagonal': bool} for a part of `extent` (h, w, l) on a bed (x, y,
    z): straight along the bed's edges, or turned on it (every `turn_step_deg`)."""
    h, w, length = extent
    bx, by, bz = bed
    straight = h <= bz and ((length <= bx and w <= by) or (length <= by and w <= bx))
    diagonal = straight
    if h <= bz and not straight:
        for s in range(1, int(round(90.0 / turn_step_deg))):
            th = math.radians(s * turn_step_deg)
            if (length * math.cos(th) + w * math.sin(th) <= bx
                    and length * math.sin(th) + w * math.cos(th) <= by):
                diagonal = True
                break
    return {'straight': straight, 'diagonal': diagonal}


def bed_report(parts, beds, footprint_step_deg, turn_step_deg):
    """Per part its extent and fit on each bed; the longest part; the parts no bed takes."""
    per = {}
    for part in parts:
        ext = lying_extent(part, footprint_step_deg)
        fits = dict((name, bed_fit(ext, bed, turn_step_deg)) for name, bed in sorted(beds.items()))
        per[part.name] = {'extent_mm': [round(v, 1) for v in ext], 'beds': fits}
    if not per:
        return {}
    longest = max(per, key=lambda n: per[n]['extent_mm'][2])
    on_none = sorted(n for n, r in per.items()
                     if not any(f['straight'] or f['diagonal'] for f in r['beds'].values()))
    return {'longest_part': longest, 'longest': per[longest], 'fits_no_printer': on_none,
            'parts': per}


def link_volume_mm3(part):
    """A link's printed volume, solid (score_arm.link_volume): pad, fused top, stop block, the
    ribbon where it is outside the pad and the plate (sampled every 1 mm of centre line), the
    plate less the actuator opening."""
    L = part.record
    W, T = float(L['section']['width']), float(L['section']['thickness'])
    pz0, pz1 = L['pad']['z']
    pad_r = float(L['pad']['r'])
    v = _rotor_side_mm3(L)
    P, plate = L['plate'], part.plate
    poly = plate.outline.polygon
    FA = part.pad_frame
    free = 0.0
    for p, ds in centre_samples(L, 1.0):
        a = mtv(FA[0], sub(p, FA[1]))
        if math.hypot(a[0], a[1]) <= pad_r and pz0 <= a[2] <= pz1:
            continue
        b = mtv(plate.R, sub(p, plate.origin))
        if P['z'][0] <= b[2] <= P['z'][1] and point_in_poly((b[0], b[1]), poly):
            continue
        free += ds
    v += free * W * T
    opening = abs(poly_area(part.model.opening_quad(plate.module_frame, plate.R, plate.origin,
                                                    sum(P['z']) / 2.0)))
    return v + max(0.0, abs(poly_area(poly)) - opening) * (P['z'][1] - P['z'][0])


def end_link_volume_mm3(part):
    """The end link's printed volume, solid: pad, fused top, stop block, mount block."""
    E = part.record
    v = _rotor_side_mm3(E) if part.piece != 'cup' else 0.0     # a cup: its own body (EXO-965)
    mount = E.get('mount') or {}
    if part.mount is not None and part.mount.pieces:
        v += sum(abs(poly_area(pc)) for pc in part.mount.pieces) * (
            max(mount['z']) - min(mount['z']))
    return v


def _rotor_side_mm3(record):
    """Pad disk, fused rotor top and stop block of a link or the end link."""
    pz0, pz1 = record['pad']['z']
    v = math.pi * float(record['pad']['r']) ** 2 * (pz1 - pz0)
    ft = DOC_MODULE['fused_top']
    v += math.pi * ft['disk_r'] ** 2 * (ft['disk_z'][1] - ft['disk_z'][0])
    v += math.pi * ft['journal_r'] ** 2 * (ft['journal_z'][1] - ft['journal_z'][0])
    sb = record.get('stop_block')
    if sb:
        v += math.radians(2 * sb['half_deg']) / 2.0 * (sb['r_out'] ** 2 - sb['r_in'] ** 2) \
            * (sb['z'][1] - sb['z'][0])
    return v


def printed_mass(parts, model, g_per_cm3):
    """Grams of printed plastic, solid (an upper bound): per part, and in all with each
    module's printed stator (with its own joint stop block) and rotor bottom."""
    per = {}
    for part in parts:
        mm3 = end_link_volume_mm3(part) if part.is_end_link else link_volume_mm3(part)
        per[part.name] = round(mm3 / 1000.0 * g_per_cm3, 1)
    modules = sum(stator_cm3(js) + BOTTOM_CM3 for js in model.joint_stops) * g_per_cm3
    return {'parts_g': per, 'modules_g': round(modules, 1),
            'total_g': round(sum(per.values()) + modules, 1)}


def part_count(parts, n_modules):
    """Printed parts (each link and the end link, each module's stator and rotor bottom) and
    M3 screws (four on each rotor pad, three under each plate)."""
    links = sum(1 for p in parts if not p.is_end_link)
    ends = sum(1 for p in parts if p.is_end_link)
    cups = [p for p in parts if p.piece == 'cup']
    return {'printed_parts': links + ends + 2 * n_modules, 'links': links, 'end_links': ends,
            'module_parts': 2 * n_modules,
            'm3_screws': 4 * (links + ends - len(cups)) + 3 * links + sum(
                len(p.cup.screws) for p in cups if p.cup is not None)}


def report(found, poses, beds, footprint_step_deg, turn_step_deg, g_per_cm3, driver_r_mm,
           driver_l_mm, insert_clear_mm, flush_mm):
    """The information block of rule 5's card: per part what its checks measured, the screws
    with a solid in their clearance and the blocked straight driver paths; bed fit, printed
    mass and part count of the placed parts."""
    placed = [part for part, _f in found if part.not_placed is None]
    parts = {}
    for part, findings in found:
        parts[part.name] = {}
        for f in findings:
            parts[part.name].update(f.detail)
        if part in placed:
            parts[part.name]['head_clearance'] = clearance_contacts(part, poses, flush_mm,
                                                                    insert_clear_mm)
            parts[part.name]['driver_path_blocked'] = blocked_driver_paths(
                part, poses, driver_r_mm, driver_l_mm, flush_mm)
    n = poses.model.n
    return {'parts': parts, 'reference_pose_deg': list(poses.reference_deg),
            'bed_fit': bed_report(placed, beds, footprint_step_deg, turn_step_deg),
            'printed_mass': printed_mass(placed, poses.model, g_per_cm3),
            'part_count': part_count(placed, n)}
