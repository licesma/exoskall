"""Code more than one rule needs, one small module each (the standard library and the libraries
pinned in checker/requirements.txt, EXO-885; this file and results.py stay standard library only).

    transforms       vectors, rotations, rigid transforms
    urdf             the robot's URDF, parsed
    kinematics       forward kinematics of the robot and of the device
    geometry2d       plate and pad outlines: polygons, distances, clipping, convex pieces
    collision        convex primitives and the GJK overlap test
    module           the module's dimensions (the checker's own constants), the dump check,
                     each module's own joint stop (module_joint_stop) and its buttress
    validate         numbers, rotations, frames, signs and joint stops the dump must hold
                     before measuring; Problem, a named problem with its fields
    boundary         one boundary per outlined part (plate, pad chord, mount) for every rule
    ribbon           the link ribbon as the builder sweeps it
    proxies          convex pieces of stops, pads, plates; the Part
    model            the planned arm as bodies of proxies (any of the rotor's four positions);
                     device collisions named by their pair; probes by part identity
    material         where printed pieces meet; is a printed part one connected body; the
                     width of its thinnest join
    stops            the stops, measured: carrier, solid, attachment, free arc, contacts;
                     the pad ear carrying a block's overhang (EXO-965)
    mount            the end link's mount: its kind, solid, declared inner loop, register
                     boss and second body (a cup), on Shapely (EXO-965)
    fasteners        heat-set inserts (bore, length, wall) and ISO 4032 nut heights
    flange           the robot's flange link and tool direction
    joint_ranges     URDF joint classes, swept intervals and reference poses
    robot_collision  the robot's own collision geometry (URDF primitives or meshes)
    sampling         seeded streams, grids, the Wilson interval
    dump             the plan dump: loading, versions, fields, plan versus claims
    arm              one arm loaded for the five rules (LoadedArm, with its run record)
    results          RuleResult, Reason, the four verdicts, the arm verdict
    testing          helpers for rule tests: stored dumps, edited dumps, patched URDFs

Everything ported from scorer-3 (tools/score_arm.py at df7949b) keeps its name and, on every
stored plan, its numbers; each docstring names its source and what EXO-653 changed where the
scorer trusted what the dump declares (labels, signs, hints, dimensions) instead of measuring.
Nothing here imports tools/ or fusion_scripts/.
"""
