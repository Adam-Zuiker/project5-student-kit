"""Example test: a 2-D path around one obstacle.

Copy this file to tests/test_<your name>.py to start a new test, then change
the world, the request and the checks. Run it with `make test` while `make run`
is running in another terminal. See tests/README.md for the rules.
"""

import math

from rosbridge_client import Rosbridge

REQUEST = {"start": [0.0, 0.0], "goal": [4.0, 0.0],
           "boundary": {"min": [-1.0, -2.0], "max": [5.0, 2.0]},
           "obstacles": [{"center": [2.0, 0.0], "radius": 0.5}],
           "step_size": 0.25, "max_iterations": 5000}


def segment_distance(p, a, b):
    """Distance from point p to the segment a-b."""
    ax, ay, bx, by = a[0], a[1], b[0], b[1]
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / length2))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


with Rosbridge() as ros:  # connects to your runtime on 127.0.0.1:9095
    reply = ros.call_service("/plan_path_2d", REQUEST)

# The test passes if it ends normally. A failed assert fails it and shows
# its message, so include what you received.
assert reply["result"] is True and reply["values"]["found"] is True, reply
path = reply["values"]["path"]
assert math.dist(path[0], REQUEST["start"]) <= 1e-6 and math.dist(path[-1], REQUEST["goal"]) <= 1e-6, path
for a, b in zip(path, path[1:]):
    for obstacle in REQUEST["obstacles"]:
        assert segment_distance(obstacle["center"], a, b) > obstacle["radius"], (a, b, obstacle)
