"""One arm, loaded once and handed to every rule: dump, URDF, corpus entry, and what they share.

`load_arm(dump_path, corpus_path, key)` reads the corpus entry, the arm's URDF (the path the
corpus names, relative to the repository the corpus sits in) and the plan dump, then:
  * refuses a dump whose arm_joints are not the corpus entry's (a different arm: ValueError);
  * compares the dump's urdf_sha256 with the URDF file: a plan made for another URDF is judged
    as NO PLAN (`urdf_mismatch` holds the sentence; `model` is None);
  * builds the proxy `model` (checker.common.model.Model) when the dump has geometry, else None.
These are scorer-3's own decisions in `score()` (tools/score_arm.py at df7949b), unchanged.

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

from .dump import has_geometry, load_dump
from .model import Model
from .robot_collision import robot_model
from .robot_models import mesh_dir
from .stops import joint_stops
from .urdf import Urdf, file_sha256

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
        self.urdf_mismatch = None
        self.model = None
        if dump.get('urdf_sha256') and self.urdf_sha256 and dump['urdf_sha256'] != \
                self.urdf_sha256:
            # the plan was made for another file: nothing of it can be judged against this one
            self.urdf_mismatch = ('the plan was made for a URDF of sha256 %s..., the file '
                                  'checked is %s...: judged as no plan'
                                  % (dump['urdf_sha256'][:12], self.urdf_sha256[:12]))
        elif has_geometry(dump):
            self.model = Model(dump, urdf, entry)
        self._stops = None
        self._robot = None

    @property
    def has_plan(self):
        """A model could be built: the dump has geometry for this URDF."""
        return self.model is not None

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
