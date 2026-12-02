"""The device as a URDF package (EXO-816): one URDF link per rigid body of the device, one visual
and one collision mesh PER PART (named as the part), joints on the dump's own module frames and
named as the robot's joints, so one configuration drives the robot and the device.

    <out>/<prefix>_urdf/<prefix>.urdf      the URDF
                       /meshes/NNN_<part>.stl   binary STL (trimesh), one per part
                       /manifest.json          hashes, builder commit, part to body map, omissions
                       /contacts.json          the intended contacts (contacts.py), read by clash.py

Ours (no tool reads a plan dump): which part rides which body, the joint lines, the windows.
Standard: the format (URDF, read by urdfdom in pinocchio and by yourdfpy), the STL writer
(trimesh), the checks that it loads (`validate`: yourdfpy and pinocchio).

Conventions
* Units: metres and radians in the URDF and in the meshes. Millimetres and degrees are
  converted HERE only (M_PER_MM, math.radians). No mesh scale attribute.
* Body k's frame (pose.py numbering) is world-aligned at q = 0, its origin on joint k's line at
  module k's origin; body 0's frame is the world (the robot's base frame). Each mesh is its
  part's tessellation expressed in that frame (the inverse of the rest transform); the pose is
  applied only when showing or querying.
* Joint k: axis = axis_sign x module k's z (the dump's signed axis, NOT the robot URDF's),
  origin = module k's origin minus module k-1's, rpy 0. Limits as what bounds the joint
  (build.windows_deg, EXO-876): a device stop (planner_stop_windows_deg, else planner_limits_rad)
  where the rotor's link carries a stop block; the robot's limits where the device has no stop;
  a continuous joint where nothing bounds it. The source is named in a comment and the manifest
  (`limit_is`, `limit_from`); the robot's limits, effort and velocity are recorded beside it.
* Mesh paths are relative to the URDF (yourdfpy resolves them there; pinocchio needs the
  package folder in package_dirs), so the folder can be moved.
"""
import hashlib
import json
import math
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET

import numpy as np

from . import contacts as CT
from . import dump as D
from . import meshes as MS

M_PER_MM = 1e-3
FORMAT = 'exo-device-urdf/1'


def _f(x):
    """A float as URDF text: the shortest repr that reads back to the same double."""
    x = float(x)
    return '0' if x == 0.0 else repr(x)


def _vec(v):
    return ' '.join(_f(x) for x in v)


def safe(name):
    return ''.join(c if c.isalnum() else '_' for c in name).strip('_')


def sha256_file(path):
    with open(path, 'rb') as fh:
        return hashlib.sha256(fh.read()).hexdigest()


def builder_commit():
    """(short commit of the last change to solids/, whether solids/exosolid has changes not in
    it), or (None, None). EXO-876: the commit of solids/, not the repository HEAD (other work
    moves HEAD without changing the builder)."""
    try:
        c = subprocess.check_output(['git', '-C', D.REPO, 'log', '-1', '--format=%h', '--', 'solids'],
                                    stderr=subprocess.DEVNULL).decode().strip() or None
        dirty = subprocess.check_output(['git', '-C', D.REPO, 'status', '--porcelain', '--', 'solids/exosolid'],
                                        stderr=subprocess.DEVNULL).decode().strip()
        return c, bool(dirty)
    except Exception:
        return None, None


def body_frames(d):
    """The body frames at q = 0 (R, t mm): body 0 the world; body k at module k's origin,
    world-aligned."""
    return [(np.eye(3), np.zeros(3))] + [(np.eye(3), np.array(m['t'], float)) for m in d['modules']]


def link_name(k, labels):
    return 'exo_base' if k == 0 else 'exo_%s' % labels[k - 1]


def joint_rows(d, robot, windows):
    """Per module: the device joint (name, parent and child link, axis, origin in mm, window in
    deg and where it comes from) and the robot's joint beside it."""
    labels = [m['label'] for m in d['modules']]
    rows, prev = [], np.zeros(3)
    for k, m in enumerate(d['modules'], start=1):
        R = np.array(m['R'], float)
        z = R[:, 2] / np.linalg.norm(R[:, 2])
        t = np.array(m['t'], float)
        lo, hi, bound, src = windows[m['label']]
        rl = robot.limits_deg(m['joint'])
        eff, vel = robot.effort_velocity(m['joint'])
        rows.append({'name': m['joint'], 'label': m['label'], 'parent': link_name(k - 1, labels),
                     'child': link_name(k, labels), 'axis': (float(m['axis_sign']) * z).tolist(),
                     'origin_mm': (t - prev).tolist(), 'type': 'continuous' if lo is None else 'revolute',
                     'limit_deg': None if lo is None else [lo, hi], 'limit_is': bound, 'limit_from': src,
                     'robot_limits_deg': list(rl) if rl else None,
                     'robot_type': 'continuous' if robot.joint(m['joint']).nq == 2 else 'revolute',
                     'robot_effort': eff, 'robot_velocity': vel})
        prev = t
    return rows


def disconnected(d, inv, parts):
    """Where the chain has no link: [{'missing', 'state', 'between', 'floating_bodies',
    'floating_parts'}]. The modules after a missing link are still drawn at their planned
    frames, with nothing holding them. Body kb (what joint a turns) floats only in part: module
    b's stator side rides it, while module a's rotor side, also on it, stays held by module a
    (EXO-876: SO-101 gen-v2 listed the A4 rotor face as floating)."""
    labels = [m['label'] for m in d['modules']]
    lost = dict((r['part'], r['state']) for r in inv if r['kind'] == 'link' and r['state'] != 'BUILT')
    out = []
    for L in d.get('links') or []:
        if L['name'] not in lost or L.get('b') not in labels:
            continue
        kb = labels.index(L['b'])
        bodies = list(range(kb + 1, len(labels) + 1))
        after = set(labels[kb:])
        out.append({'missing': L['name'], 'state': lost[L['name']], 'between': [L['a'], L['b']],
                    'floating_bodies': bodies,
                    'floating_in_part': {'body': kb, 'parts': 'module %s\'s stator side' % L['b']},
                    'floating_parts': [p.name for p in parts if p.body in bodies or
                                       (p.body == kb and p.meta.get('joint') in after and p.meta.get('side') != 'rotor')]})
    return out


def urdf_text(d, parts, files, joints, inv, gone):
    """The URDF document as text."""
    labels = [m['label'] for m in d['modules']]
    tag = D.tag(d)
    root = ET.Element('robot', name='exo_%s_%s' % (safe(d.get('arm') or 'arm'), safe(tag)))
    root.append(ET.Comment(' EXO-816 device URDF from the plan dump %s (%s %s). Units: m, rad. One link per rigid '
                           'body, one visual and one collision mesh per part; joints on the dump\'s module frames, '
                           'named as the robot\'s joints. See manifest.json. '
                           % (os.path.basename(d['_path']), tag, d.get('arm'))))
    for k in range(len(labels) + 1):
        L = ET.SubElement(root, 'link', name=link_name(k, labels))
        for i, p in enumerate(parts):
            if p.body != k or files[i] is None:
                continue
            for what in ('visual', 'collision'):
                e = ET.SubElement(L, what, name=p.name)
                ET.SubElement(e, 'origin', xyz='0 0 0', rpy='0 0 0')
                g = ET.SubElement(e, 'geometry')
                ET.SubElement(g, 'mesh', filename=files[i])
                if what == 'visual':
                    mat = ET.SubElement(e, 'material', name='exo_%03d' % i)
                    ET.SubElement(mat, 'color', rgba=_vec(list(p.color) + [0.35 if p.kind == 'tool_box' else 1.0]))
    for j in joints:
        root.append(ET.Comment(' module %s: bounded by %s%s (%s); robot %s limits %s; effort and velocity copied from '
                               'the robot ' % (j['label'], j['limit_is'], ', %.6g .. %.6g deg' % tuple(j['limit_deg'])
                                               if j['limit_deg'] else ': a continuous joint', j['limit_from'],
                                               j['robot_type'], '%.6g .. %.6g deg' % tuple(j['robot_limits_deg'])
                                               if j['robot_limits_deg'] else 'none')))
        for g in gone:
            if g['between'][1] == j['label']:
                root.append(ET.Comment(' DISCONNECTED: %s (%s) is not built: the bodies from here on are drawn at '
                                       'their planned frames with no link holding them ' % (g['missing'], g['state'])))
        e = ET.SubElement(root, 'joint', name=j['name'], type=j['type'])
        ET.SubElement(e, 'parent', link=j['parent'])
        ET.SubElement(e, 'child', link=j['child'])
        ET.SubElement(e, 'origin', xyz=_vec([x * M_PER_MM for x in j['origin_mm']]), rpy='0 0 0')
        ET.SubElement(e, 'axis', xyz=_vec(j['axis']))
        lim = {'effort': _f(j['robot_effort']), 'velocity': _f(j['robot_velocity'])}
        if j['limit_deg']:
            lim.update(lower=_f(math.radians(j['limit_deg'][0])), upper=_f(math.radians(j['limit_deg'][1])))
        ET.SubElement(e, 'limit', **lim)
    ET.indent(root, '  ')
    return '<?xml version="1.0"?>\n' + ET.tostring(root, encoding='unicode') + '\n'


def write_package(d, parts, ms, inv, out_dir, prefix, robot, windows, poses, source=None):
    """Write the package; returns its description for the report. `ms`: meshes.MeshSet in the
    body frames of `body_frames(d)`; `windows` {label: (lo, hi, bound, from)} deg (build.windows_deg);
    `poses` the reference and witness poses ({'reference_deg', 'reference_from', 'witnesses'},
    deg by label); `source` the module source the parts were built from (contacts.intended)."""
    import trimesh
    pkg = os.path.join(out_dir, '%s_urdf' % prefix)
    if os.path.isdir(pkg):
        shutil.rmtree(pkg)
    os.makedirs(os.path.join(pkg, 'meshes'))
    labels = [m['label'] for m in d['modules']]
    names = dict((m['label'], m['joint']) for m in d['modules'])
    files, rows = [], []
    for i, p in enumerate(parts):
        V, T = ms.arrays(i)
        if not len(T):
            files.append(None)
            rows.append({'part': p.name, 'kind': p.kind, 'body': p.body, 'link': link_name(p.body, labels),
                         'mesh': None, 'mesh_status': ms.status[i], 'mesh_closed': False})
            continue
        rel = 'meshes/%03d_%s.stl' % (i, safe(p.name))
        trimesh.Trimesh(V * M_PER_MM, T, process=False).export(os.path.join(pkg, rel))
        files.append(rel)
        rows.append({'part': p.name, 'kind': p.kind, 'body': p.body, 'link': link_name(p.body, labels),
                     'mesh': rel, 'mesh_sha256': sha256_file(os.path.join(pkg, rel)), 'triangles': int(len(T)),
                     'mesh_closed': bool(ms.usable[i]), 'mesh_status': ms.status[i],
                     'mesh_volume_mm3': ms.vol[i], 'brep_volume_mm3': ms.brep_vol[i]})
    joints = joint_rows(d, robot, windows)
    gone = disconnected(d, inv, parts)
    urdf_file = '%s.urdf' % prefix
    with open(os.path.join(pkg, urdf_file), 'w') as fh:
        fh.write(urdf_text(d, parts, files, joints, inv, gone))
    contacts = CT.intended(d, parts, source)
    with open(os.path.join(pkg, 'contacts.json'), 'w') as fh:
        json.dump({'format': CT.FORMAT, 'rules': CT.__doc__.split('\n\n')[1].strip(), 'contacts': contacts}, fh, indent=1)
    up, sha_ok = D.urdf_path(d)
    commit, dirty = builder_commit()

    def by_name(q):
        return dict((names[lab], v) for lab, v in q.items() if lab in names)
    man = {
        'format': FORMAT, 'urdf': urdf_file, 'urdf_sha256': sha256_file(os.path.join(pkg, urdf_file)),
        'dump': {'path': D.dump_ref(d['_path']),
                 'sha256': sha256_file(d['_path']), 'status': d.get('status'), 'planner_tag': D.tag(d), 'arm': d.get('arm')},
        'robot_urdf': {'path': os.path.relpath(up, D.REPO) if up.startswith(D.REPO) else os.path.basename(up),
                       'sha256': sha256_file(up), 'sha256_matches_dump': sha_ok},
        'builder': {'name': 'solids/exosolid', 'commit': commit, 'commit_is': 'the last commit that changed solids/',
                    'solids_exosolid_has_uncommitted_changes': dirty},
        'units': 'metres and radians; meshes binary STL in metres, in their link\'s frame (no scale attribute)',
        'frames': 'every link frame is world-aligned at q = 0, its origin on its joint\'s line at the module '
                  'origin (exo_base: the robot\'s base frame); poses apply only when showing or querying',
        'mesh': {'tool': 'OpenCascade BRepMesh, welded by manifold3d Mesh64.merge', 'chord_mm': MS.TOL,
                 'angle_rad': MS.ANG, 'weld_mm': MS.MERGE},
        'links': [{'link': link_name(k, labels), 'body': k,
                   'rides': 'the base: module %s\'s stator side' % labels[0] if k == 0 else
                   'joint %s (%s): module %s\'s rotor side, the link or end link it carries%s' % (
                       names[labels[k - 1]], labels[k - 1], labels[k - 1],
                       ', module %s\'s stator side' % labels[k] if k < len(labels) else ''),
                   'origin_at_q0_m': (body_frames(d)[k][1] * M_PER_MM).tolist()} for k in range(len(labels) + 1)],
        'joints': joints, 'parts': rows,
        'omitted': [dict((k, r[k]) for k in ('part', 'kind', 'state', 'why') if k in r) for r in inv if r['state'] != 'BUILT'],
        'disconnected': gone,
        'intended_contacts': {'file': 'contacts.json', 'pairs': len(contacts), 'rules': CT.describe(contacts)},
        'poses': {'reference_deg': by_name(poses['reference_deg']), 'reference_from': poses['reference_from'],
                  'witnesses': [{'key': w['key'], 'source': w['source'], 'pose_deg': by_name(w['pose_deg'])}
                                for w in poses.get('witnesses') or []]},
        'load': {'yourdfpy': 'yourdfpy.URDF.load("%s")' % urdf_file,
                 'pinocchio': 'pin.buildModelFromUrdf("%s"); pin.buildGeomFromUrdf(model, "%s", '
                              'pin.GeometryType.COLLISION, package_dirs=[<this folder>])' % (urdf_file, urdf_file)},
    }
    with open(os.path.join(pkg, 'manifest.json'), 'w') as fh:
        json.dump(man, fh, indent=1)
    return {'dir': os.path.basename(pkg), 'urdf': urdf_file, 'urdf_sha256': man['urdf_sha256'],
            'meshes': sum(1 for f in files if f), 'bytes': sum(os.path.getsize(os.path.join(dp, f)) for dp, _dn, fs in
                                                               os.walk(pkg) for f in fs),
            'disconnected': gone, 'contacts': contacts, 'path': pkg, 'joints': joints}


def validate(pkg_dir, urdf_file, want_joints, want_geoms):
    """Load the package with the standard readers: yourdfpy (meshes too, and its own
    `validate`) and pinocchio (model, and the collision geometry with this folder as package
    directory). Returns a dict; 'ok' when both load, the joint names are `want_joints` in
    order and each reader finds `want_geoms` collision meshes."""
    import logging
    path = os.path.join(pkg_dir, urdf_file)
    out = {}
    try:
        import yourdfpy
        logging.getLogger('yourdfpy').setLevel(logging.ERROR)
        y = yourdfpy.URDF.load(path, build_scene_graph=True, load_meshes=True, build_collision_scene_graph=True,
                               load_collision_meshes=True, force_collision_mesh=False)
        out['yourdfpy'] = {'loaded': True, 'validate': bool(y.validate()), 'errors': [str(e) for e in y.errors][:5],
                           'actuated_joints': list(y.actuated_joint_names),
                           'visual_meshes': len(y.scene.geometry), 'collision_meshes': len(y.collision_scene.geometry)}
    except Exception as e:
        out['yourdfpy'] = {'loaded': False, 'error': '%s: %s' % (type(e).__name__, e)}
    try:
        import pinocchio as pin
        m = pin.buildModelFromUrdf(path)
        g = pin.buildGeomFromUrdf(m, path, pin.GeometryType.COLLISION, package_dirs=[pkg_dir])
        out['pinocchio'] = {'loaded': True, 'nq': m.nq, 'joints': list(m.names)[1:], 'collision_geometries': g.ngeoms}
    except Exception as e:
        out['pinocchio'] = {'loaded': False, 'error': '%s: %s' % (type(e).__name__, e)}
    y, p = out['yourdfpy'], out['pinocchio']
    why = []
    if not y.get('loaded') or not y.get('validate'):
        why.append('yourdfpy: %s' % (y.get('error') or y.get('errors')))
    elif y['actuated_joints'] != want_joints or y['collision_meshes'] != want_geoms:
        why.append('yourdfpy reads joints %s and %d collision meshes (want %s, %d)'
                   % (y['actuated_joints'], y['collision_meshes'], want_joints, want_geoms))
    if not p.get('loaded'):
        why.append('pinocchio: %s' % p.get('error'))
    elif p['joints'] != want_joints or p['collision_geometries'] != want_geoms:
        why.append('pinocchio reads joints %s and %d collision meshes (want %s, %d)'
                   % (p['joints'], p['collision_geometries'], want_joints, want_geoms))
    out['ok'] = not why
    out['why'] = '; '.join(why) if why else None
    return out
