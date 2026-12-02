"""Helpers for the rules' tests: stored dumps, edited dumps, patched URDFs, fixture patches.

A rule test is either a VALID arm that must pass, or a PLANTED FAULT that must be caught by
name: take a stored dump, change one thing, load it as an arm, check the rule's verdict and
reason code. The stored gen-v0 dumps are committed (scores/gen-v0__criteria-v0/dumps/, plan
dumps of all 29 corpus arms), so tests built on them run anywhere the repository is checked
out. Fixture patches (tests/fixtures/*.json in a rule's directory) record an audit's edited
dump as the few fields it changed on a stored dump (`apply_patch`).

New in the checker; `urdf_with_limits` is tools/test_score_arm.py's `urdf_with`. EXO-653:
`judged_against` replaces `forget_urdf_hash`.
"""
import copy
import gzip
import json
import os
import re
import tempfile

from .arm import DEFAULT_CORPUS, REPO, LoadedArm, corpus_entry, urdf_path_of
from .urdf import Urdf, file_sha256

HERE = os.path.dirname(os.path.abspath(__file__))
STORED_DUMPS = {
    # all 29 corpus arms planned by gen-v0 (committed with the EXO-535 baseline, cd647a8)
    'gen-v0': os.path.join(REPO, 'scores', 'gen-v0__criteria-v0', 'dumps'),
    # YAM, SO-101, Panda planned by gen-v2 (50532db), the only stored plans with an end link:
    # gzipped copies of scores/gen-v2__criteria-v0__scorer-3/dumps (see MANIFEST.json there)
    'gen-v2': os.path.join(HERE, 'tests', 'fixtures', 'dumps_gen_v2'),
    # a real round 4 plan (EXO-736): iiwa 14 by the planner at 1da0e77, each module with its own
    # joint stop (see MANIFEST.json there)
    'round-4': os.path.join(HERE, 'tests', 'fixtures', 'dumps_round4'),
    # real generator v5 plans (EXO-965): UR5e, iiwa 14 (bored mounts, lanes, buttresses, pad
    # ears), Kinova Gen3 (channels, notches), SO-101, ViperX (cups), Z1 (a register boss), YAM
    # (a hex hub): see MANIFEST.json there
    'gen-v5': os.path.join(HERE, 'tests', 'fixtures', 'dumps_gen_v5'),
}
_CACHE = {}


def stored_dump_path(key, gen='gen-v0'):
    """The stored plan dump of arm `key` planned by generator `gen` ('.gz' for gen-v2,
    round-4 and gen-v5)."""
    p = os.path.join(STORED_DUMPS[gen], key + '.plan.json')
    return p if os.path.isfile(p) else p + '.gz'


def stored_dump(key, gen='gen-v0'):
    """A fresh deep copy of a stored plan dump (edit it freely)."""
    p = stored_dump_path(key, gen)
    if p not in _CACHE:
        opener = gzip.open if p.endswith('.gz') else open
        with opener(p, 'rt') as fh:
            _CACHE[p] = json.load(fh)
    return copy.deepcopy(_CACHE[p])


def entry_of(key, corpus_path=DEFAULT_CORPUS):
    """The corpus entry of arm `key`."""
    return corpus_entry(corpus_path, key)


def arm_of(dump, key=None, urdf_path=None, robot_meshes=None, corpus_path=DEFAULT_CORPUS,
           timeout_s=None, returncode=None):
    """A LoadedArm from a dump dict (edited or not); the corpus URDF unless `urdf_path`;
    `timeout_s` and `returncode` as a run record would give them (none by default)."""
    entry = corpus_entry(corpus_path, key or dump.get('arm'))
    up = urdf_path or urdf_path_of(corpus_path, entry)
    return LoadedArm(dump, Urdf(up), entry, urdf_path=up, robot_meshes=robot_meshes,
                     timeout_s=timeout_s, returncode=returncode, corpus_path=corpus_path)


def stored_arm(key, gen='gen-v0', **kw):
    """The stored dump of `key` loaded as an arm."""
    return arm_of(stored_dump(key, gen), key, **kw)


def scalloped(dump, r=4.1, holes=None):
    """The dump with its end link's register boss cut back round its mount face holes (all,
    or `holes` [(x, y)]) by cut-outs of radius r, as generator v5 writes them at c179ffa
    (`register.scallops`, EXO-983: Z1's eight M3 bores, r 4.1); changed in place, returned."""
    mo = dump['end_link']['mount']
    at = holes if holes is not None else [(h['x'], h['y']) for h in mo.get('holes') or []]
    mo['register']['scallops'] = [{'x': x, 'y': y, 'r': r} for x, y in at]
    return dump


def documented_joint_stops(dump):
    """Every module of the dump without its own `joint_stop` record given the documented 15 deg
    block as one (checker.common.module.DOC_JOINT_STOP_BLOCK): a test that gives one module its
    own record must give the others theirs, since once one module carries a record all must
    (checker.common.module.module_joint_stops, EXO-845). Returns the dump."""
    from .module import DOC_JOINT_STOP_BLOCK as B
    for m in dump.get('modules') or []:
        if isinstance(m, dict) and m.get('joint_stop') is None:
            m['joint_stop'] = {'centre_deg': B['centre_deg'], 'arc_deg': B['arc_deg'],
                               'lo_deg': B['lo_deg'], 'hi_deg': B['hi_deg'], 'r_in': B['r_in'],
                               'r_out': B['r_out'], 'z': list(B['z']), 'shape': 'plain'}
    return dump


def urdf_with_limits(limits, base_urdf, name='t.urdf', directory=None):
    """A scratch copy of `base_urdf` with some joints' limits replaced, {joint: (lo, hi)} in
    rad; returns its path. Note: the copy's sha256 differs from the one the dump records, so
    pass the dump through `forget_urdf_hash` first. Source: tools/test_score_arm.urdf_with."""
    with open(base_urdf) as fh:
        t = fh.read()
    for jn, (lo, hi) in limits.items():
        i = t.index('<joint name="%s"' % jn)
        j = t.index('</joint>', i)
        seg = re.sub(r'lower="[^"]*"', 'lower="%r"' % lo, t[i:j])
        seg = re.sub(r'upper="[^"]*"', 'upper="%r"' % hi, seg)
        t = t[:i] + seg + t[j:]
    p = os.path.join(directory or tempfile.mkdtemp(prefix='checker_test_'), name)
    with open(p, 'w') as fh:
        fh.write(t)
    return p


def forget_urdf_hash(dump):
    """Drop the dump's urdf_sha256, so a test may judge it against an edited URDF (scorer-3's
    tests predate the hash check and edited the URDF freely).
    Deprecated (EXO-653): the arm's `urdf_identity` is then URDF_HASH_MISSING, which a rule must
    not pass; use `judged_against` (the dump stamped with the edited file's hash)."""
    dump.pop('urdf_sha256', None)
    return dump


def judged_against(dump, urdf_path):
    """The dump stamped with the sha256 of `urdf_path`, so a test that judges a plan against
    an edited URDF says so and the arm's `urdf_identity` is URDF_MATCHES. Returns the dump."""
    dump['urdf_sha256'] = file_sha256(urdf_path)
    return dump


def _walk(obj, path):
    for k in path[:-1]:
        obj = obj[k]
    return obj, path[-1]


def _scaled(v, k):
    if isinstance(v, bool) or isinstance(v, str) or v is None:
        return v
    if isinstance(v, (int, float)):
        return v * k
    if isinstance(v, list):
        return [_scaled(x, k) for x in v]
    if isinstance(v, dict):
        return dict((key, _scaled(x, k)) for key, x in v.items())
    return v


def apply_patch(dump, patch):
    """Apply a fixture patch to a dump dict in place and return it. Each path is a list of
    keys and list indices from the dump's root. Operations, in this order:
      'set':         [[path, value], ...]
      'append':      [[list path, value], ...]
      'append_copy': [[list path, source path, [[path in the copy, value], ...]], ...]
                     (a deep copy of the element at source path, changed, appended)
      'scale':       [[path, k], ...] every number under path multiplied by k (an outline
                     shrunk about its frame origin: x * k, as the audits wrote it)
      'delete':      [path, ...] run last, from the deepest and highest index first."""
    for path, value in patch.get('set', []):
        o, k = _walk(dump, path)
        o[k] = value
    for path, value in patch.get('append', []):
        o, k = _walk(dump, path + [None])
        o.append(value)
    for path, src, changes in patch.get('append_copy', []):
        o, k = _walk(dump, src)
        item = copy.deepcopy(o[k])
        for cpath, value in changes:
            co, ck = _walk(item, cpath)
            co[ck] = value
        lo, _ = _walk(dump, path + [None])
        lo.append(item)
    for path, k in patch.get('scale', []):
        o, key = _walk(dump, path)
        o[key] = _scaled(o[key], k)
    for path in sorted(patch.get('delete', []), key=lambda p: (len(p), p[-1] if isinstance(
            p[-1], int) else -1), reverse=True):
        o, k = _walk(dump, path)
        del o[k]
    return dump


def load_fixture(rule_dir, name):
    """A rule's fixture file, tests/fixtures/<name> in `rule_dir`, parsed as JSON."""
    with open(os.path.join(rule_dir, 'tests', 'fixtures', name)) as fh:
        return json.load(fh)


def patched_dump(fixture):
    """The dump a patch fixture describes: its base stored dump with the patch applied.
    fixture = {'base': {'gen': 'gen-v0', 'arm': 'piper'}, 'patch': {...}, ...}."""
    d = stored_dump(fixture['base']['arm'], fixture['base'].get('gen', 'gen-v0'))
    return apply_patch(d, fixture['patch'])
