"""The URDF a plan is judged against is the one it was made for, or it says so (EXO-653 fix 4).

Codex EXO-645: a YAM plan with `arm` set to piper and its urdf_sha256 deleted passed rule 1
against PiPER's URDF (the joint names coincide). Codex EXO-642: a hash of 64 zeroes became
"no plan" where NOT CHECKED was due. Scripts: fixtures/audit_scripts/codex_exo64*/.
"""
import unittest

from checker.common import arm as A
from checker.common.testing import (arm_of, forget_urdf_hash, judged_against, stored_arm,
                                    stored_dump, urdf_with_limits)


class UrdfIdentity(unittest.TestCase):

    def test_stored_plans_match_their_urdf(self):
        for key, gen in (('yam', 'gen-v0'), ('yam', 'gen-v2')):
            arm = stored_arm(key, gen)
            self.assertEqual(arm.urdf_identity, A.URDF_MATCHES)
            self.assertTrue(arm.urdf_verified)

    def test_yam_plan_without_hash_against_piper_is_unverified(self):
        d = stored_dump('yam')
        d['arm'] = 'piper'
        del d['urdf_sha256']
        arm = arm_of(d)
        self.assertEqual(arm.entry['key'], 'piper')
        self.assertEqual(arm.urdf_identity, A.URDF_HASH_MISSING)
        self.assertFalse(arm.urdf_verified)
        self.assertIn('no urdf_sha256', arm.urdf_identity_why)

    def test_zero_hash_is_a_mismatch_not_a_missing_plan(self):
        d = stored_dump('yam', 'gen-v2')
        d['urdf_sha256'] = '0' * 64
        arm = arm_of(d)
        self.assertEqual(arm.urdf_identity, A.URDF_HASH_MISMATCH)
        self.assertIsNone(arm.model)                     # nothing is judged against this file
        self.assertTrue(arm.urdf_mismatch.endswith('judged as no plan'))   # kept for the rules

    def test_an_edited_urdf_is_judged_against_when_the_test_says_so(self):
        d = stored_dump('yam')
        path = urdf_with_limits({'joint1': (-1.0, 1.0)}, stored_arm('yam').urdf_path)
        self.assertEqual(arm_of(judged_against(d, path), urdf_path=path).urdf_identity,
                         A.URDF_MATCHES)
        d = forget_urdf_hash(stored_dump('yam'))
        self.assertEqual(arm_of(d, urdf_path=path).urdf_identity, A.URDF_HASH_MISSING)


if __name__ == '__main__':
    unittest.main()
