"""DATA, not a test: targeted mutants of rule 4 after the fix round (EXO-639), each run against the tests
meant to catch it: python3 -I mutants.py "NAME". All eight are killed at the fix-round commit."""
import sys, unittest, importlib
sys.path.insert(0, '/Users/esteban/repos/exo')
import checker.rule4_coverage  # noqa
CHK = sys.modules['checker.rule4_coverage.check']
import checker.rule4_coverage.covered as COV, checker.rule4_coverage.reach as REACH
import checker.rule4_coverage.contacts as CT, checker.rule4_coverage.targets as TG
import checker.rule4_coverage.search as SR, checker.rule4_coverage.estimate as ES
import checker.rule4_coverage.intervals as IV
T = 'checker.rule4_coverage.tests.test_check.'

def m06():
    REACH.Roadmap.connect = lambda self, q: (self.nodes.append(q), (True, None))[1]
def m09():
    orig = COV.Covered.__call__
    def call(self, t):
        real = self.contacts
        class NoAt(object):
            at = staticmethod(lambda q: None)
            on_path = real.on_path
        self.contacts = NoAt()
        try:
            return orig(self, t)
        finally:
            self.contacts = real
    COV.Covered.__call__ = call
def m19():
    REACH.shared_box = lambda device, robot: [(iv, iv.nearest(0.0)) for iv in device.stops]
def m20():
    CT.SAG_FACTOR = 0.0
    class M(object):
        def __getattr__(self, k):
            import math
            return (lambda x: 1.0) if k == 'cos' else getattr(math, k)
    CT.math = M()
def m13():
    orig = TG.Robot.__init__
    def init(self, arm):
        orig(self, arm)
        self.draw_box = [(l.lo, l.hi) for l in self.limits]
    TG.Robot.__init__ = init
def m26():
    orig = SR.DeviceSample.__init__
    SR.DeviceSample.__init__ = lambda self, d, box, inl, s: orig(self, d, [IV.Interval.turn() for _ in box], lambda q: True, s)
def strict():
    ES.Tally.passes = lambda self, mark: self.n > 0 and self.share > mark
def toolbox():
    CHK.CHEAP = CHK.CHEAP._replace(tool_box_mm=(1.0, 1.0, 1.0))
    sys.modules['checker.rule4_coverage.tests.test_check'].CHEAP = CHK.CHEAP

MUTANTS = {'M06 roadmap always joins': (m06, ['FixRound.test_FR_01_thin_wall_between_bodies_that_are_not_neighbours', 'PlantedFaults.test_R4_03_strut_behind_a_blockage']),
           'M09 witness contact not checked': (m09, ['Findings.test_R4_30_whole_arm_shapes_are_tested']),
           'M19 home not inside the limits': (m19, ['FixRound.test_FR_05_home_inside_the_urdf_limits']),
           'M20 no sag': (m20, ['FixRound.test_FR_04_the_arc_sag_is_in_the_swept_volume']),
           'M13 targets over the whole range': (m13, ['FixRound.test_FR_06_targets_over_one_turn_and_the_device_sample_inside_the_limits']),
           'M26 device sample outside the limits': (m26, ['FixRound.test_FR_06_targets_over_one_turn_and_the_device_sample_inside_the_limits', 'Findings.test_R4_21_every_witness_is_confirmed_and_inside_the_limits']),
           'strict > at the mark': (strict, ['FixRound.test_FR_13_give_ups_and_a_missing_robot_model_do_not_fail']),
           '1 mm tool box': (toolbox, ['FixRound.test_FR_14_the_tool_box_is_its_stated_size', 'Findings.test_R4_25_tool_box_share_is_information'])}
name = sys.argv[1]
mut, tests = MUTANTS[name]
import checker.rule4_coverage.tests.test_check  # noqa
mut()
suite = unittest.defaultTestLoader.loadTestsFromNames([T + t for t in tests])
r = unittest.TestResult(); suite.run(r)
print('%-40s %s' % (name, 'KILLED' if (r.failures or r.errors) else 'SURVIVED'), [str(t[0]).split()[0] for t in r.failures + r.errors])
