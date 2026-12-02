"""The named reasons rule 5 gives, one builder per code: the sentence on the card and the
numbers behind it (part, measured value, threshold). Kept out of check.py so each check reads
as its comparison. The codes and their meaning are check.REASONS."""
from ..common.results import Reason


def no_plan(why):
    return Reason('R5 no plan', 'no plan to measure: %s' % why)


def no_printed_part():
    return Reason('R5 no printed part', 'the plan emits no planned link and no planned end '
                  'link: there is no part to judge')


def urdf_not_verified(why):
    return Reason('R5 URDF not verified', '%s: the reference pose and the joint sweeps are '
                  'this URDF\'s' % why)


def not_on_modules(part):
    return Reason('R5 part not on its modules', '%s: its web, screw rings and screw heads are '
                  'not measured, %s' % (part.name, part.not_placed), {'part': part.name})


def outlines_disagree(part, what, mm, allowed):
    return Reason('R5 outlines disagree', '%s: the %s is dumped twice and its two descriptions '
                  'are %.3f mm apart (allowed %.2f): the solid is not known, its web, rings '
                  'and heads are not measured' % (part.name, what, mm, allowed),
                  {'part': part.name, 'outline': what, 'deviation_mm': mm,
                   'allowed_mm': allowed})


def web_under(part, least, webs, need):
    per_face = '; '.join('%s face %.3f to the outline%s' % (
        face, w['to_outline'], '' if w['to_ribbon'] is None else
        ', %.3f to the ribbon' % w['to_ribbon']) for face, w in sorted(webs.items()))
    return Reason('R5 web under 3.0', '%s: web %.3f mm round the actuator opening (need %.1f; '
                  '%s)' % (part.name, least, need, per_face),
                  {'part': part.name, 'web_mm': least, 'need_mm': need})


def ring_under(part, worst, n_bad, n_all, need):
    return Reason('R5 screw ring under 2.0', '%s: screw ring %.3f mm (need %.1f) at the %s, %s, '
                  'bounded by the %s (%d of %d rings under %.1f)'
                  % (part.name, worst['ring_mm'], need, worst['screw'], worst['face'],
                     worst['bound'], n_bad, n_all, need),
                  {'part': part.name, 'screw': worst['screw'], 'face': worst['face'],
                   'ring_mm': worst['ring_mm'], 'need_mm': need, 'rings_under': n_bad})


def counterbore_wall_under(part, worst, n_bad, need):
    return Reason('R5 counterbore wall under 1.0', '%s: counterbore wall %.3f mm (need %.1f) '
                  'at the %s, to the %s (%d counterbores under %.1f)'
                  % (part.name, worst['ring_mm'], need, worst['screw'], worst['bound'], n_bad,
                     need),
                  {'part': part.name, 'screw': worst['screw'], 'wall_mm': worst['ring_mm'],
                   'need_mm': need, 'walls_under': n_bad})


def section_side_under(part, sides, need):
    return Reason('R5 section side under 3.0', '%s: ribbon section %.2f x %.2f mm, a side '
                  'under %.1f' % (part.name, sides[1], sides[0], need),
                  {'part': part.name, 'thin_mm': sides[0], 'wide_mm': sides[1],
                   'need_mm': need})


def bend_radius(part, b, need_r, need_wall):
    return Reason('R5 bend radius', '%s: bend %d has centre line r %.2f and inside wall r %.2f '
                  '(need %.1f and %.1f)' % (part.name, b['segment'], b['r_mm'],
                                            b['inside_wall_mm'], need_r, need_wall),
                  {'part': part.name, 'segment': b['segment'], 'r_mm': b['r_mm'],
                   'inside_wall_mm': b['inside_wall_mm'], 'need_r_mm': need_r,
                   'need_wall_mm': need_wall})


def stop_root_under(name, root, need):
    return Reason('R5 stop root chord under 3.0', '%s: its %s\'s root is %.3f mm across at r '
                  '%.2f (%.3f deg wide; need %.1f)' % (
                      name, root.block, root.chord_mm, root.r_mm, 2.0 * root.half_deg, need),
                  {'part': name, 'block': root.block, 'chord_mm': root.chord_mm,
                   'root_r_mm': root.r_mm, 'need_mm': need})


def head_covered(part, cover):
    stuck = cover['own_body'] + [n for n, freed in sorted(cover['freed'].items())
                                 if freed is None]
    return Reason('R5 plate or wall on a screw head', '%s: %s under %s (%s)'
                  % (part.name, cover['screw'], ', '.join(cover['under']),
                     'its own rigid body' if cover['own_body'] else
                     'at every sampled angle of the joints between'),
                  {'part': part.name, 'screw': cover['screw'], 'under': cover['under'],
                   'never_free_of': stuck})


def insert_too_shallow(part, row):
    return Reason('R5 insert bore too shallow', '%s: its %s insert bore %s is %.2f mm deep, the '
                  'insert %.1f mm long' % (part.name, row['thread'], row['bore'], row['depth_mm'],
                                           row['length_mm']),
                  {'part': part.name, 'depth_mm': row['depth_mm'],
                   'need_mm': row['length_mm']})


def insert_through(part, row):
    return Reason('R5 insert bore through its part', '%s: its %s insert bore %s is %.2f mm deep '
                  'in %.2f mm of material: it breaks through' % (
                      part.name, row['thread'], row['bore'], row['depth_mm'],
                      row['material_mm']),
                  {'part': part.name, 'depth_mm': row['depth_mm'],
                   'material_mm': row['material_mm']})


def insert_wall_thin(part, row, n):
    return Reason('R5 insert wall too thin', '%s: %d insert bores walled thinner than asked: '
                  'the worst, %s (%s), %.3f mm (need %.2f: the insert maker\'s, the 2 mm rule '
                  'and its record\'s %s)' % (part.name, n, row['bore'], row['thread'],
                                             row['wall_mm'], row['wall_need_mm'],
                                             row['declared_wall_mm']),
                  {'part': part.name, 'wall_mm': row['wall_mm'], 'need_mm': row['wall_need_mm'],
                   'bores': n})


def screw_does_not_hold(part, row, need):
    if row['engage_mm'] is None:
        what = 'has no length or no insert of its thread under it'
    elif row['bottoms']:
        what = 'ends at z %.2f, below its insert\'s bore' % row['tip_z']
    else:
        what = ('reaches %.2f mm into its insert (need %.1f, an ISO 4032 nut\'s height)'
                % (row['engage_mm'], need) if row['engage_mm'] > 0.0 else
                'ends %.2f mm above its pad insert' % -row['engage_mm'])
    return Reason('R5 screw does not hold', '%s: its %s x %s screw at (%.1f, %.1f) %s' % (
        part.name, row['thread'], row['length_mm'], row['x'], row['y'], what),
        {'part': part.name, 'engage_mm': row['engage_mm'], 'need_mm': need})
