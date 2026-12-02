"""Real generator v5 plans (EXO-916, candidate round of EXO-963; common/tests/fixtures/dumps_gen_v5)
judged by rules 1, 2, 3 and 5 (EXO-965): the verdicts and reasons each plan gets, so a change of
the checker that moves one is seen. Rule 4 is slow and run by the rule's own tests and by
run.py; rule 3's software half is drawn 0 times (3a decides)."""
import unittest

from checker.common.testing import stored_arm
from checker.rule1_builds.check import check as rule1
from checker.rule2_matches_robot.check import check as rule2
from checker.rule3_no_extra_reach.check import check as rule3
from checker.rule5_printable.check import check as rule5

# arm: (rule 1, rule 2, rule 3, rule 5), each (verdict, [codes]); what decides each is said in
# the rules' tests (R1-70 to R1-73, R2-55 to R2-70, R3-54 to R3-56, R5-52 to R5-62)
EXPECTED = {
    'ur5e': (('pass', []), ('pass', []), ('pass', []), ('pass', [])),
    'kuka_iiwa14': (('pass', []), ('pass', []), ('pass', []), ('pass', [])),
    'kinova_gen3': (('pass', []), ('fail', ["R2c face smaller than the robot's"]),
                    ('pass', []), ('pass', [])),
    'so101': (('pass', []), ('fail', ['R2c mount not attached to its pad',
                                      'R2c register not reproduced']),
              ('pass', []), ('fail', ['R5 screw does not hold'] * 4)),
    'vx300s': (('pass', []), ('not checked', ['R2c tool interface part not known']),
               ('pass', []), ('pass', [])),
    'unitree_z1': (('pass', []), ('pass', []), ('pass', []),       # its boss over the M3
                   ('fail', ['R5 screw ring under 2.0', 'R5 insert wall too thin'])),   # bores
    'yam': (('pass', []), ('fail', ['R2c flange pattern not drilled',
                                    'R2c register not reproduced']),
            ('pass', []), ('pass', [])),
}


class GenV5Plans(unittest.TestCase):

    def test_each_plan_as_judged(self):
        for key, want in sorted(EXPECTED.items()):
            arm = stored_arm(key, 'gen-v5')
            got = [rule1(arm), rule2(arm), rule3(arm, r3b_samples=0), rule5(arm)]
            for k, (r, (verdict, codes)) in enumerate(zip(got, want)):
                self.assertEqual((r.verdict, r.codes), (verdict, codes), (key, k))


if __name__ == '__main__':
    unittest.main()
