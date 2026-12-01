"""One arm, loaded once and handed to every rule: dump, URDF, corpus entry, and what they share.

`load_arm(dump_path, corpus_path, key)` reads the corpus entry, the arm's URDF (the path the
corpus names, relative to the repository the corpus sits in) and the plan dump, then:
  * refuses a dump whose arm_joints are not the corpus entry's (a different arm: ValueError);
  * compares the dump's urdf_sha256 with the URDF file and states the result in
    `urdf_identity` (URDF_MATCHES, URDF_HASH_MISSING, URDF_HASH_MISMATCH, URDF_NOT_HASHED) with
    its sentence `urdf_identity_why`: only URDF_MATCHES shows the plan was made for the URDF it
    is judged against (EXO-653: a YAM plan without its hash passed against PiPER's URDF, whose
    joint names are YAM's). A rule must turn any other state into NOT CHECKED or a failure of
    its own; it is never a pass, and never "no plan";
  * builds the proxy `model` (checker.common.model.Model) when the dump has geometry, else None;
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
import json
import os

from .dump import has_geometry, load_dump, schema_problems
from .model import Model
from .robot_collision import robot_model
from .robot_models import mesh_dir
from .stops import joint_stops
from .urdf import Urdf, file_sha256
from .validate import plan_problems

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
    tools/run_corpus.py records it in <arm>.run.json)."""

    def __init__(self, dump, urdf, entry, dump_path=None, urdf_path=None, robot_meshes=None,
                 timeout_s=None):
        names = list(entry['arm_joints'])
        if dump.get('arm_joints') and list(dump['arm_joints']) != names:
            raise ValueError('the dump\'s arm joints %r are not the corpus entry\'s %r'
                             % (dump['arm_joints'], names))
        dump.setdefault('arm_joints', names)          # scorer-3 does the same
        self.dump, self.urdf, self.entry = dump, urdf, entry
        self.key = entry['key']
        self.dump_path, self.urdf_path = dump_path, urdf_path or getattr(urdf, 'path', None)
        self.robot_meshes, self.timeout_s = robot_meshes, timeout_s
        self.urdf_sha256 = file_sha256(self.urdf_path) if self.urdf_path else None
        self.urdf_identity, self.urdf_identity_why = urdf_identity(dump, self.urdf_sha256)
        self.urdf_mismatch = None
        self.model, self.model_problem = None, None
        if self.urdf_identity == URDF_HASH_MISMATCH:
            # the plan was made for another file: nothing of it can be judged against this one
            self.urdf_mismatch = self.urdf_identity_why + ': judged as no plan'
        elif has_geometry(dump):
            self.model, self.model_problem = build_model(dump, urdf, entry)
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
        this plan, [(where, what)]: fields the dump lacks (checker.common.dump
        .schema_problems), frames that are no proper rotation and signs that are not +1 or -1
        (checker.common.validate.plan_problems, module frames included), records the model
        could not read (model.problems), and modules that could not be read at all
        (model_problem). Never raises."""
        out = [('dump', p) for p in schema_problems(self.dump)]
        out += plan_problems(self.dump)
        if self.model is not None:
            out += [(name, 'malformed: %s' % what) for name, what in self.model.problems]
        if self.model_problem:
            out.append(('modules', self.model_problem))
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


def load_arm(dump_path, corpus_path=DEFAULT_CORPUS, key=None, urdf_path=None,
             robot_meshes=None, timeout_s=None):
    """Load one arm (see the module docstring). `key` defaults to the dump's own `arm`;
    `urdf_path` overrides the corpus URDF (tests only); `robot_meshes` defaults to the arm's
    vendored meshes (checker.common.robot_models.mesh_dir; None when it has none), False means
    none; `timeout_s` defaults to the `killed_at_s` of a `<arm>.run.json` beside the dump, as
    tools/run_corpus.py passes it."""
    dump = load_dump(dump_path)
    entry = corpus_entry(corpus_path, key or dump.get('arm'))
    up = urdf_path or urdf_path_of(corpus_path, entry)
    if robot_meshes is None:
        robot_meshes = mesh_dir(entry['key'])
    elif robot_meshes is False:
        robot_meshes = None
    if timeout_s is None and dump_path.endswith('.plan.json'):
        run = dump_path[:-len('.plan.json')] + '.run.json'
        if os.path.isfile(run):
            with open(run) as fh:
                timeout_s = json.load(fh).get('killed_at_s')
    return LoadedArm(dump, Urdf(up), entry, dump_path=dump_path, urdf_path=up,
                     robot_meshes=robot_meshes, timeout_s=timeout_s)
