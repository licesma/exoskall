# Placeholder limits, frozen (EXO-638, EXO-848)

Rule 3's tests of placeholder URDF limits (CHECKLIST R3-20, R3-39) need arms whose corpus entry
says `limits_placeholder: true` and whose stored plan was made for the URDF judged. The live
corpus is replacing those limits (ARX L5 in 557a573, Koch v1.1 next), so the tests read these
frozen copies instead (loaded with checker.common.arm.LoadedArm; nothing in common changed):

| file | what | sha256 |
|---|---|---|
| corpus.json | the two corpus entries, ARX L5 as of 557a573^ and Koch v1.1 as of 3bf5042, `urdf` pointing here | 9e2e69675259e8d67bf055c472de4a5c429bca9307aa8bc586f33da30455d0d8 |
| arx_l5.urdf | arms/arx_l5/L5.urdf as of 557a573^ (every joint +-10 rad) | a18af62db86ea8a26fc25d5246825adeb9bd6bc4ad9a9cdf1ec31e628483d21f |
| koch_v11.urdf | arms/koch_v11/koch_follower.urdf as of 3bf5042 (every joint +-180 deg) | 83e58190aa40b150ac5c2f05f2c7fdd9427f90bc328b1221efd6682bb53ea7e7 |
| arx_l5.plan.json.gz | scores/gen-v0__criteria-v0/dumps/arx_l5.plan.json as of 3bf5042, gzipped | 258ff3079e52b25420fc4556ea65aeafa7bd837a5c417a5e4e5fd5c1dab4193d |
| koch_v11.plan.json.gz | scores/gen-v0__criteria-v0/dumps/koch_v11.plan.json as of 3bf5042, gzipped | 6e6f436bfe5cd15f90b062454aeecd7d0cf9210200f150ffc082f45965d3d677 |

Each plan's urdf_sha256 is the sha256 of the frozen URDF beside it, so the arm's urdf_identity
is a match. Data only.
