"""The five-rule checker of a planned exoskeleton arm (EXO-613). Read README.md first.

    checker/common/                 code more than one rule needs
    checker/rule1_builds/           1 Builds
    checker/rule2_matches_robot/    2 Matches the robot
    checker/rule3_no_extra_reach/   3 Reaches nothing the robot cannot
    checker/rule4_coverage/         4 Covers the robot's reach
    checker/rule5_printable/        5 Printable and assemblable
    checker/rules.py                the five, in order
    checker/run.py                  one arm or a corpus: a card and a table row per arm
    checker/parity.py               the five rules against the stored scorer-3 cards
"""
