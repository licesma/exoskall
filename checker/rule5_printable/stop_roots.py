"""The printed stop blocks' roots (rule 5, EXO-880): each stop block is printed on a part and
carries the joint's stop load through its root, the face where it meets that part's material.

Two blocks meet at every joint stop, and both are printed:
  * the link stop, on the pad of the link (or end link) on the module's rotor (`stop_block`,
    hanging under the pad);
  * the joint stop, on the module's printed stator (its own `joint_stop` record, else the
    documented 15 deg block: checker.common.model `joint_stops`).
The narrowest chord of a block's root is at its inner radius r_in: 2 r_in sin(h), h its half
width (at most 90 deg: past a half turn the root is as wide as the circle), from the drawn
numbers. `PrintedStator` is a module's stator as a printed part of the plan: its name, the
module, the block it carries.

EXO-965 (generator v5's lanes): a block standing out past its part is carried by printed
material, the stator's buttress or the pad's ear (checker.common.module.support_sector,
checker.common.stops.pad_ear); each is part of the stator or the link and meets it on a face
whose narrowest chord is at its inner radius, the same 2 r sin(h) (`support_root`).
"""
import collections
import math

from ..common.stops import pad_ear, stop_block_problem

Root = collections.namedtuple('Root', 'block chord_mm r_mm half_deg')
PrintedStator = collections.namedtuple('PrintedStator', 'name index block source')


def root_chord_mm(half_deg, r_mm):
    """The chord across a block of half width half_deg at radius r_mm."""
    return 2.0 * r_mm * math.sin(math.radians(min(half_deg, 90.0)))


def link_stop_root(record):
    """The Root of a planned link's (or end link's) stop block on its pad ('link stop'), or None
    when it carries no solid block (rules 2 and 3 judge that)."""
    sb = record.get('stop_block') if isinstance(record, dict) else None
    if sb is None or stop_block_problem(sb) is not None:
        return None
    half, r = float(sb['half_deg']), float(sb['r_in'])
    return Root('link stop', root_chord_mm(half, r), r, half)


def joint_stop_root(block):
    """The Root of a module's joint stop on its stator ('joint stop'), from the drawn block
    (checker.common.module._block), or None when it cannot be drawn."""
    if block is None:
        return None
    half, r = block['half_deg'], block['r_in']
    return Root('joint stop', root_chord_mm(half, r), r, half)


def printed_stators(model):
    """Every module's printed stator with the joint stop block it carries (its own record or
    the documented one), named '<module>.stator' after the model's unique module names."""
    return [PrintedStator('%s.stator' % model.mod_names[i], i, model.joint_stops[i],
                          model.joint_stop_sources[i]) for i in range(model.n)]


def support_root(what, sector):
    """The Root of a block's support (a buttress on the stator wall, a pad ear on its pad's rim)
    where it meets its part, or None without one."""
    if not sector:
        return None
    return Root(what, root_chord_mm(sector['half_deg'], sector['r_in']), sector['r_in'],
                sector['half_deg'])


def link_roots(record):
    """The roots a planned link (or the end link) prints: its stop block's on the pad and its
    pad ear's on the pad's rim, those it has."""
    return [r for r in (link_stop_root(record), support_root('pad ear', pad_ear(record)[0]))
            if r is not None]


def stator_roots(block):
    """The roots a module's printed stator carries: its joint stop's and its buttress's."""
    if block is None:
        return []
    return [r for r in (joint_stop_root(block), support_root('buttress', block.get('buttress')))
            if r is not None]
