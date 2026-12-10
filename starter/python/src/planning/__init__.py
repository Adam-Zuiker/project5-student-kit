"""planning — RRT-Connect, the 2-D world, the configuration space, and the
collision checker. Plain functions on plain data, no middleware: everything
here is unit-testable without starting the runtime (`make unit`).

    rigid.py           rigid transforms as (R, p) tuples: the fast path FK uses
    kinematic_tree.py  forward kinematics for a whole configuration (Project 3's
                       FK, precomputed once per description)
    rrt_connect.py     the planner, generic over a PlanningSpace
    space2d.py         /plan_path_2d's world: points, segments, circles
    cspace.py          /plan_motion's configuration space: wrapped coordinates,
                       interpolation, densifying
    collision.py       link boxes and state validity
"""
