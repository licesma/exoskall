"""One arm, loaded once and handed to every rule: dump, URDF, corpus entry, and what they share.

`load_arm(dump_path, corpus_path, key)` reads the corpus entry, the arm's URDF (the path the
corpus names, relative to the repository the corpus sits in) and the plan dump, then:
  * refuses a dump whose arm_joints are not the corpus entry's (a different arm: ValueError),
    and one whose `units` are not the millimetres and degrees every adapter states
    (checker.common.dump.UNITS: DumpError, a ValueError; EXO-880);
  * compares the dump's urdf_sha256 with the URDF file and states the result in
    `urdf_identity` (URDF_MATCHES, URDF_HASH_MISSING, URDF_HASH_MISMATCH, URDF_NOT_HASHED) with
    its sentence `urdf_identity_why`: only URDF_MATCHES shows the plan was made for the URDF it
    is judged against (EXO-653: a YAM plan without its hash passed against PiPER's URDF, whose
    joint names are YAM's). A rule must turn any other state into NOT CHECKED or a failure of
    its own; it is never a pass, and never "no plan";
  * builds the proxy `model` (checker.common.model.Model) when the dump holds a plan
    (checker.common.dump.holds_a_plan, the one definition: status complete or partial,
    modules, a link list), else None;
    when its modules cannot be read, `model` is None and `model_problem` says why (EXO-653: a
    malformed dump is a named state, never an exception);
    for a mismatched hash the model is None and `urdf_mismatch` holds the sentence (scorer-3's
    decision in `score()`, tools/score_arm.py at df7949b, kept for the rules written against it).

`plan_problems()` lists, by name, everything about the dump a rule must fail or report before
trusting a measurement (EXO-653: missing fields, frames that are no rotation, signs that are
not +1 or -1, unreadable records).

Shared derived data is computed on first use and kept, so two rules never compute it twice or
differently: `stops()` (checker.common.stops.joint_stops) and `robot_collision()`
(checker.common.robot_collision.robot_model: meshes when `robot_meshes` names a directory).

Robot meshes: `load_arm` uses the arm's VENDORED meshes (checker.common.robot_models.mesh_dir:
YAM today, MIT, byte for byte the files of the stored scorer-3 runs) unless told otherwise
(`robot_meshes` a directory, or False for none), so no run depends on a temporary folder. A
LoadedArm built directly (tests: checker.common.testing.arm_of, stored_arm) has meshes only
when given them.

A rule reads what it needs from the LoadedArm and must not change it (the dump included).
"""
import gzip
import json
import os

from .dump import (DumpError, has_geometry, holds_a_plan, load_dump, schema_records,
                   units_problem)
from .model import Model
from .robot_collision import robot_model
from .robot_models import mesh_dir
from .stops import joint_stops
from .urdf import Urdf, file_sha256
from .validate import LINK, MODULE, UNREADABLE, Problem, plan_problems

# What the dump's urdf_sha256 says about the URDF the plan is judged against (`urdf_identity`):
URDF_MATCHES = 'matches'                        # the plan was made for this very file
URDF_HASH_MISSING = 'no hash in the dump'       # nothing shows which URDF the plan was made for
URDF_HASH_MISMATCH = 'made for another URDF'    # the plan was made for a different file
URDF_NOT_HASHED = 'URDF file not hashed'        # no URDF path to hash (a test's in-memory URDF)

REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
DEFAULT_CORPUS = os.path.join(REPO, 'arms', 'corpus.json')


class LoadedArm(object):
    """dump (raw dict), urdf (checker.common.urdf.Urdf), entry (corpus dict), key, paths,
    urdf_sha256, urdf_mismatch (sentence or None), model (Model or None), robot_meshes
    (directory or None), timeout_s (the planner was killed at this wall time, or None:
    tools/run_corpus.py records it in <arm>.run.json), returncode (the planner process's exit
    status from the same record: 0 for a run that ended on its own, another number for one
    that died, None when no run record says: EXO-761, a dead run was seen only through the
    dump's interim state) and run_record (that record as read, or None)."""

    def __init__(self, dump, urdf, entry, dump_path=None, urdf_path=None, robot_meshes=None,
                 timeout_s=None, returncode=None, run_record=None, corpus_path=None):
        names = list(entry['arm_joints'])
        if dump.get('arm_joints') and list(dump['arm_joints']) != names:
            raise ValueError('the dump\'s arm joints %r are not the corpus entry\'s %r'
                             % (dump['arm_joints'], names))
        if units_problem(dump):
            raise DumpError(units_problem(dump))
        dump.setdefault('arm_joints', names)          # scorer-3 does the same
        self.dump, self.urdf, self.entry = dump, urdf, entry
        self.key = entry['key']
        self.dump_path, self.urdf_path = dump_path, urdf_path or getattr(urdf, 'path', None)
        self.robot_meshes, self.timeout_s = robot_meshes, timeout_s
        self.returncode, self.run_record = returncode, run_record
        self.corpus_path = corpus_path            # the corpus the entry came from (provenance)
        self.urdf_sha256 = file_sha256(self.urdf_path) if self.urdf_path else None
        self.urdf_identity, self.urdf_identity_why = urdf_identity(dump, self.urdf_sha256)
        self.urdf_mismatch = None
        self.model, self.model_problem = None, None
        if self.urdf_identity == URDF_HASH_MISMATCH:
            # the plan was made for another file: nothing of it can be judged against this one
            self.urdf_mismatch = self.urdf_identity_why + ': judged as no plan'
        elif holds_a_plan(dump):
            self.model, self.model_problem = build_model(dump, urdf, entry)
        elif has_geometry(dump):        # geometry kept beside a status that is no plan: no plan
            self.model_problem = ('the dump holds no plan (status %r): its geometry is not '
                                  'judged (checker.common.dump.holds_a_plan)' % dump.get('status'))
        self._stops = None
        self._robot = None

    @property
    def urdf_verified(self):
        """Does the dump's urdf_sha256 show the plan was made for this URDF file?"""
        return self.urdf_identity == URDF_MATCHES

    @property
    def has_plan(self):
        """A model could be built: the dump has geometry for this URDF."""
        return self.model is not None

    def plan_problems(self):
        """Every named problem a rule must fail or report before it trusts a measurement of
        this plan, [checker.common.validate.Problem] (each still the pair (where, what), with
        `record`, `name`, `field` and `kind` to select on): fields the dump lacks
        (checker.common.dump.schema_records, kind MISSING), frames that are no proper
        rotation, signs that are not +1 or -1 and module joint stops that are no block
        (checker.common.validate.plan_problems, INVALID), records the model could not read
        (model.problems, UNREADABLE), and modules that could not be read at all
        (model_problem, UNREADABLE). Never raises."""
        out = list(schema_records(self.dump))
        out += plan_problems(self.dump)
        if self.model is not None:
            out += [Problem(p[0], 'malformed: %s' % p[1], getattr(p, 'record', LINK), p[0],
                            None, UNREADABLE) for p in self.model.problems]
        if self.model_problem and holds_a_plan(self.dump):    # no plan: rule 1's step 1 says so
            out.append(Problem('modules', self.model_problem, MODULE, None, None, UNREADABLE))
        return out

    def stops(self):
        """checker.common.stops.joint_stops for this plan (None without a model)."""
        if self.model is None:
            return None
        if self._stops is None:
            self._stops = joint_stops(self.model, self.urdf)
        return self._stops

    def robot_collision(self):
        """(robot collision model, source sentence) or (None, why); see
        checker.common.robot_collision.robot_model."""
        if self._robot is None:
            self._robot = robot_model(self.urdf, self.entry, self.robot_meshes)
        return self._robot


def build_model(dump, urdf, entry):
    """(Model, None), or (None, why) when the dump's modules cannot be read at all (a frame
    or a field that is missing or not numbers): a named state, never an exception. A malformed
    link or end link does not stop the model (checker.common.model: `problems`)."""
    try:
        return Model(dump, urdf, entry), None
    except (KeyError, TypeError, ValueError, IndexError, ZeroDivisionError,
            AttributeError) as e:
        return None, 'the plan\'s modules could not be read (%s: %s)' % (type(e).__name__, e)


def urdf_identity(dump, file_hash):
    """(state, sentence) of the dump's urdf_sha256 against the sha256 of the URDF file judged
    (see URDF_MATCHES and the other states). Trusts nothing but the two hashes."""
    stated = dump.get('urdf_sha256')
    if file_hash is None:
        return URDF_NOT_HASHED, 'the URDF judged against has no file to hash'
    if not stated:
        return URDF_HASH_MISSING, ('the dump records no urdf_sha256: nothing shows the plan was '
                                   'made for this URDF (sha256 %s...)' % file_hash[:12])
    if stated != file_hash:
        return URDF_HASH_MISMATCH, ('the plan was made for a URDF of sha256 %s..., the file '
                                    'checked is %s...' % (str(stated)[:12], file_hash[:12]))
    return URDF_MATCHES, 'the plan was made for this URDF (sha256 %s...)' % file_hash[:12]


def corpus_entry(corpus_path, key):
    """The corpus entry of arm `key` (KeyError when absent)."""
    with open(corpus_path) as fh:
        corpus = json.load(fh)
    for e in corpus['arms']:
        if e['key'] == key:
            return e
    raise KeyError('arm %r is not in %s' % (key, corpus_path))


def urdf_path_of(corpus_path, entry):
    """The URDF the corpus names for this entry (relative to the repository of the corpus)."""
    return os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(corpus_path)), '..',
                                         entry['urdf']))


def run_record_of(dump_path):
    """The `<arm>.run.json` tools/run_corpus.py writes beside `<arm>.plan.json` (the planner
    process's returncode, killed_at_s, wall_s, hard_limit_s, cmd; `.run.json.gz` beside a
    gzipped dump), or None when there is none or it is not a JSON record."""
    for ext, run_ext in (('.plan.json', '.run.json'), ('.plan.json.gz', '.run.json.gz')):
        if not dump_path.endswith(ext):
            continue
        run = dump_path[:-len(ext)] + run_ext
        if not os.path.isfile(run):
            return None
        try:
            with (gzip.open if run_ext.endswith('.gz') else open)(run, 'rt') as fh:
                rec = json.load(fh)
        except (ValueError, OSError):
            return None
        return rec if isinstance(rec, dict) else None
    return None


def returncode_of(record):
    """The run record's returncode as an int, or None (no record, no number)."""
    rc = (record or {}).get('returncode')
    return rc if isinstance(rc, int) and not isinstance(rc, bool) else None


def load_arm(dump_path, corpus_path=DEFAULT_CORPUS, key=None, urdf_path=None,
             robot_meshes=None, timeout_s=None, returncode=None):
    """Load one arm (see the module docstring). `key` defaults to the dump's own `arm`;
    `urdf_path` overrides the corpus URDF (tests only); `robot_meshes` defaults to the arm's
    vendored meshes (checker.common.robot_models.mesh_dir; None when it has none), False means
    none; `timeout_s` and `returncode` default to the `killed_at_s` and `returncode` of the
    `<arm>.run.json` beside the dump (`run_record_of`), as tools/run_corpus.py passes them."""
    dump = load_dump(dump_path)
    entry = corpus_entry(corpus_path, key or dump.get('arm'))
    up = urdf_path or urdf_path_of(corpus_path, entry)
    if robot_meshes is None:
        robot_meshes = mesh_dir(entry['key'])
    elif robot_meshes is False:
        robot_meshes = None
    run = run_record_of(dump_path)
    if timeout_s is None and run is not None:
        timeout_s = run.get('killed_at_s')
    if returncode is None:
        returncode = returncode_of(run)
    return LoadedArm(dump, Urdf(up), entry, dump_path=dump_path, urdf_path=up,
                     robot_meshes=robot_meshes, timeout_s=timeout_s, returncode=returncode,
                     run_record=run, corpus_path=corpus_path)
