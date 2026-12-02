"""The plan dump: the neutral JSON one generator version's plan is judged from.

tools/plan_dump.py runs a generator version exported from its git tag and writes this file
(format 'exo-plan-dump/1'). The checker reads ONLY this file, the arm's URDF and its corpus
entry. Units: mm and degrees unless a key says _rad, _m or _s. Frames: `world` is the URDF root
frame at q = 0. Module frame: origin the rotor face centre, z the rotation axis out of the rotor
face, +y the actuator connector side.

WHAT EVERY VERSION WRITES (gen-v0, gen-v1, gen-v2, gen-v3; adapters GenV0Adapter to
GenV3Adapter in tools/plan_dump.py at df7949b):
  format, generated_by, planner {tag, root, adapter}, arm, urdf (repo-relative path),
  urdf_sha256, arm_joints, units, world, status ('complete' | 'partial' | 'crash' | 'no_plan';
  'running' while the planner is still writing), failures [{kind: 'crash' | 'budget' |
  'refusal', where, message}], time_s, cpu_s (not in every gen-v0 dump), module (the module
  record the planner used: compared with the checker's own constants, never used),
  spec, seed {crash_without_seed, events[, note]}, solve {combos_total, combos_tried,
  stopped_by_budget, budget_s, budget_clock, taken, ...};
  modules [{label, joint, axis_sign (+1 / -1), slide, spin, R (3x3 rows, world), t (world mm),
  planner_limits_rad, planner_capped, planner_stop {centre_deg, half_deg}}];
  links [{name, a, b, pad_r, width, status ('planned' | 'refused'), reason (refused only),
  and when planned: solver, attach ('face' | 'edge'), landing, family, frame_a {R, t} (module
  a's frame, world), centre_line [segments, see checker.common.ribbon; gen-v1 on may add
  roll_rad [r0, r1] on a straight], section {width, thickness, convention}, pad {r, z [0, 8],
  outline_xy (the pad chord outline, module a frame) or None, outline (segments) or None,
  frame}, stop_block {centre_deg, half_deg, r_in, r_out, z, frame} or None, plate {R, origin,
  z [-32.5, -24.5], outline_xy, outline (segments), free_face_z, mating_face_z}, end_in_plate,
  collar, planner_reported {...}}];
  end_mount (gen-v0 / gen-v1: None, with end_mount_why).
gen-v1 adds: roll_rad on straights (none of the stored dumps has one), planner_range_gate.
gen-v2 adds: end_link {name, a, joint, status, reason, tip_link, mount_link, frame_a {R, t},
  pad {r, z, frame}, stop_block (the last joint's stop) or None, mount {outline_xy, pieces_xy
  (convex pieces), z [8, face], frame 'module a'}, face_h, tip_local} or None;
  end_mount (the planner's CLAIM of the frame its face holds: R, t, face_normal, carrier,
  joint, link, pattern); planner_modules, planner_coverage, planner_search,
  planner_interference, planner_reference_pose_deg, planner_range_gate; solve gains
  combos_quick, planner_cpu_s, phase_cpu_s, entry_point.
gen-v3 adds (EXO-608, tag 9d0b5b1): the end link's mount gains holes [{x, y, r}] (the tool's
  flange bolt holes), pin {x, y, r} (dowel pin), pattern, clocking_deg, channels; the end link
  gains index {angle_deg, kind} (an index notch: a zero reference without a stop), outward,
  outward_why, planner_rings, planner_tool; the dump gains planner_plan_status,
  planner_refused, planner_joints_without_stop and planner_stop_windows_deg {label: [lo, hi]}
  (the planner's stop windows: reported and compared, never used, checker.common.stops);
  solve gains planner_finished, budget_units,
  work_per_cpu_s, planner_work, phase_work, improved, setback, wedges. Its `status` keeps the
  adapter's meaning (complete = the search finished); the planner's own plan status is
  `planner_plan_status`.

Round 4 (EXO-672, the planner after the 330 deg cap, EXO-736; tools/plan_dump.py carry_stops):
  modules[i] gains joint_stop {centre_deg, arc_deg, lo_deg, hi_deg, r_in, r_out, z, shape,
  frame}: that module's own stator stop block, sized per joint (any arc; a strong stop grows it
  to r 33); links[i].stop_block and end_link.stop_block carry the planner's r_in (a chord root
  past r 20), r_out (r 33 when strong) and shape. A module without joint_stop has the
  documented 15 deg block (every older dump); checker.common.module.module_joint_stop reads
  and checks the record, so the stops and the model draw the same block.

Generator v5 (EXO-916, candidate c069f60; tools/plan_dump.py GenV5Adapter, EXO-965):
  modules[i].joint_stop gains lane_r_out (the lane its blocks stand in, its r_out) and buttress
  {r_in, r_out, arc_deg, z, why} (the stator material under a block's overhang past r 27);
  links[i].stop_block and end_link.stop_block gain pad_ear {r_in, r_out, arc_deg, z, why} (the
  pad grown over the block's arc), both read and drawn by checker.common.module and
  checker.common.stops; links[i] gain index {angle_deg, kind, r_in, r_out, width, z,
  stator_mark, frame} (rule 2b's notch); end_link.mount gains kind ('bore', 'channels', 'cup'),
  bore {x, y, r, z, inner_xy, why} (the inner loop of a bored one-piece mount), register {kind,
  shape, d, r, depth, fit, x, y, stands}, second_body (a cup: R, z, screws, pad_inserts,
  head_pockets, dowel, assembly, other_styles_refused), pin_holes [{x, y, r, depth}], pin_depth,
  holes[i].depth and .wall, and the claims tool_kind, tool_notes, face_frame
  (checker.common.mount reads the mount); the dump gains planner_robot_model.

PLAN versus CLAIM. The checker measures the plan's GEOMETRY (module frames, centre lines,
sections, pads, plates, stop blocks, the end link's pad and mount pieces) with its own
constants and its own code. Everything the planner SAYS about its plan is a claim, recorded and
never trusted for a verdict: CLAIM_FIELDS below (the audits found a scorer that trusted the
failure list, the module record, a declared mount frame and labels; EXO-579, EXO-580).

Not in scorer-3 as such (it read the dict directly); `load_dump` keeps the raw dict, so rule
code ported from scorer-3 reads the same keys.
"""
import gzip
import json

from .validate import DUMP, END_LINK, INVALID, LINK, MISSING, MODULE, Problem

FORMAT = 'exo-plan-dump/1'
GENERATOR_VERSIONS = ('gen-v0', 'gen-v1', 'gen-v2', 'gen-v3')
UNITS = 'mm and deg unless a key says _rad, _m or _s'   # the `units` every adapter writes
                              # (tools/plan_dump.py): the only units the checker reads; a dump
                              # stating any other, or none, is refused (EXO-880: it was never
                              # read, so a plan in inches would have been measured in mm)

# Fields the planner fills with its own account of the plan. Never a verdict's input.
CLAIM_FIELDS = (
    'failures',                 # the planner's own failure list (rule 1 must not need it)
    'module',                   # the module record: compared with checker.common.module only
    'end_mount',                # gen-v2: the frame the planner says its mount face holds
    'planner_modules', 'planner_coverage', 'planner_search', 'planner_interference',
    'planner_reference_pose_deg', 'planner_range_gate',
    'planner_plan_status', 'planner_refused', 'planner_joints_without_stop',   # gen-v3
    'planner_stop_windows_deg',  # gen-v3: picks the branch stop contacts are measured from only
    'planner_stop_strength', 'planner_tool_contacts', 'planner_face_blocked',   # gen-v4
    'planner_ledger', 'planner_robot_model',                                    # gen-v4, v5
    # gen-v5 end link mount: tool_kind, tool_notes, face_frame (the face it says it holds),
    # other_styles_refused and the cup's assembly sentences
    # per module: planner_limits_rad, planner_capped, planner_stop
    # per link: planner_reported, attach, landing, family, solver, end_in_plate, collar (labels:
    # a measurement must not change when one of them changes, Codex EXO-579 xArm6 web)
)
MODULE_CLAIM_FIELDS = ('planner_limits_rad', 'planner_capped', 'planner_stop')
LINK_LABEL_FIELDS = ('attach', 'landing', 'family', 'solver', 'end_in_plate', 'collar',
                     'planner_reported', 'a', 'b')


class DumpError(ValueError):
    """The file is not a plan dump this checker reads."""


def units_problem(dump):
    """None when the dump states the units the checker reads (UNITS), else why it is refused."""
    units = dump.get('units') if isinstance(dump, dict) else None
    if units == UNITS:
        return None
    return ('the dump states its units as %r: the checker reads only %r (millimetres and '
            'degrees)' % (units, UNITS))


def load_dump(path):
    """The dump at `path` (plain, or gzipped when the name ends in .gz) as its raw dict;
    DumpError when it is not JSON of FORMAT, or states units other than UNITS."""
    opener = gzip.open if path.endswith('.gz') else open
    try:
        with opener(path, 'rt') as fh:
            dump = json.load(fh)
    except ValueError as e:
        raise DumpError('%s is not JSON: %s' % (path, e))
    if not isinstance(dump, dict) or dump.get('format') != FORMAT:
        raise DumpError('%s is not a plan dump of format %s (format %r)'
                        % (path, FORMAT, dump.get('format') if isinstance(dump, dict) else None))
    bad = units_problem(dump)
    if bad:
        raise DumpError('%s: %s' % (path, bad))
    return dump


def generator_version(dump):
    """'gen-v0', 'gen-v1', 'gen-v2' (the adapter that wrote it), or the tag as recorded."""
    p = dump.get('planner') or {}
    return p.get('adapter') or p.get('tag')


PLAN_STATUSES = ('complete', 'partial')     # the statuses of a dump that holds a plan


def holds_a_plan(dump):
    """THE definition of "the dump holds a plan", for every rule (EXO-845: rule 1 read the
    status, rules 2 to 5 the geometry, so a dump of status no_plan with its geometry kept failed
    rule 1 and passed the others): status complete or partial, modules, and a link list."""
    return (isinstance(dump, dict) and dump.get('status') in PLAN_STATUSES
            and bool(dump.get('modules')) and isinstance(dump.get('links'), list))


def has_geometry(dump):
    """True when the dump has module frames and a link list to build a model from (what
    scorer-3 required before building one: modules non-empty, links present)."""
    return bool(dump.get('modules')) and dump.get('links') is not None


def planned_links(dump):
    """The link records with status 'planned', in dump order."""
    return [L for L in dump.get('links') or [] if L.get('status') == 'planned']


def refused_links(dump):
    """The link records that are not planned (refused), in dump order."""
    return [L for L in dump.get('links') or [] if L.get('status') != 'planned']


def end_link(dump):
    """The end link record (gen-v2 on) or None (gen-v0 and gen-v1 plan none)."""
    return dump.get('end_link') or None


def segment_roll(sg):
    """(r0, r1) in rad of a straight's recorded roll, or None."""
    r = sg.get('roll_rad')
    return (float(r[0]), float(r[1])) if r else None


def _need(obj, keys, where, out, record=DUMP, name=None, prefix=''):
    for k in keys:
        if not isinstance(obj, dict) or k not in obj:
            out.append(Problem('dump', '%s: no %s' % (where, k), record, name, prefix + k,
                               MISSING))


def schema_records(dump):
    """Fields a judged plan needs and this dump lacks, one checker.common.validate.Problem
    each ([] for a complete record): `where` 'dump', `what` the sentence a reader is shown,
    `record` and `name` the record that lacks it (DUMP for a top-level
    field), `field` the field within that record (dotted when nested: 'section.width',
    'centre_line.0.n1'), `kind` MISSING (INVALID for a roll that is not [r0, r1]). Structure
    only: no value is judged here. A module's `joint_stop` and a stop block's `shape` are
    optional (EXO-736: a module without its own joint stop has the documented one)."""
    out = []
    _need(dump, ('format', 'planner', 'arm', 'urdf', 'urdf_sha256', 'arm_joints', 'status',
                 'module'), 'dump', out)       # `failures` is a claim (CLAIM_FIELDS): never
                                              # needed (EXO-845: its absence stopped rule 4)
    if not has_geometry(dump):
        return out
    for i, m in enumerate(dump['modules']):
        _need(m, ('label', 'joint', 'axis_sign', 'R', 't'), 'module %d' % i, out, MODULE,
              '%d (%s)' % (i + 1, m.get('label') if isinstance(m, dict) else None))
    for L in dump['links']:
        where, name = 'link %s' % L.get('name'), L.get('name')
        _need(L, ('name', 'a', 'b', 'status'), where, out, LINK, name)
        if L.get('status') != 'planned':
            continue
        _need(L, ('frame_a', 'centre_line', 'section', 'pad', 'plate', 'stop_block'), where, out,
              LINK, name)
        _need(L.get('section'), ('width', 'thickness'), where + ' section', out, LINK, name,
              'section.')
        _need(L.get('pad'), ('r', 'z'), where + ' pad', out, LINK, name, 'pad.')
        _need(L.get('plate'), ('R', 'origin', 'z', 'outline_xy'), where + ' plate', out, LINK,
              name, 'plate.')
        if L.get('stop_block') is not None:
            _need(L['stop_block'], ('centre_deg', 'half_deg', 'r_in', 'r_out', 'z'),
                  where + ' stop_block', out, LINK, name, 'stop_block.')
        for k, sg in enumerate(L.get('centre_line') or []):
            need = ('type', 'p0', 'p1', 'n0', 'n1') + (('pm', 'c', 'r') if sg.get('type') == 'arc'
                                                     else ())
            _need(sg, need, '%s segment %d' % (where, k), out, LINK, name,
                  'centre_line.%d.' % k)
            if sg.get('roll_rad') is not None and len(sg['roll_rad']) != 2:
                out.append(Problem('dump', '%s segment %d: roll_rad is not [r0, r1]'
                                   % (where, k), LINK, name, 'centre_line.%d.roll_rad' % k,
                                   INVALID))
    E = dump.get('end_link')
    if E:
        name = E.get('name') if isinstance(E, dict) else None
        _need(E, ('name', 'a', 'status'), 'end_link', out, END_LINK, name)
        if E.get('status') == 'planned':
            _need(E, ('frame_a', 'pad', 'stop_block', 'mount'), 'end_link', out, END_LINK, name)
            _need(E.get('pad'), ('r', 'z'), 'end_link pad', out, END_LINK, name, 'pad.')
            _need(E.get('mount'), ('pieces_xy', 'z'), 'end_link mount', out, END_LINK, name,
                  'mount.')
    return out
