"""Code more than one rule needs, one small module each (standard library only).

    transforms       vectors, rotations, rigid transforms
    urdf             the robot's URDF, parsed
    kinematics       forward kinematics of the robot and of the device
    geometry2d       plate and pad outlines: polygons, distances, clipping, convex pieces
    collision        convex primitives and the GJK overlap test
    module           the module's dimensions (the checker's own constants) and the dump check
    ribbon           the link ribbon as the builder sweeps it
    proxies          convex pieces of stops, pads, plates; the Part
    model            the planned arm as bodies of proxies; device collision queries
    material         where two printed pieces meet (shared material, stacked faces)
    stops            the stops, measured: carrier, solid, attachment, free arc, contacts
    flange           the robot's flange link and tool direction
    joint_ranges     URDF joint classes, swept intervals and reference poses
    robot_collision  the robot's own collision geometry (URDF primitives or meshes)
    sampling         seeded streams, grids, the Wilson interval
    dump             the plan dump: loading, versions, fields, plan versus claims
    arm              one arm loaded for the five rules (LoadedArm)
    results          RuleResult, Reason, the four verdicts, the arm verdict
    testing          helpers for rule tests: stored dumps, edited dumps, patched URDFs

Everything ported from scorer-3 (tools/score_arm.py at df7949b) keeps its name and behaviour;
each docstring names its source. Nothing here imports tools/ or fusion_scripts/.
"""
