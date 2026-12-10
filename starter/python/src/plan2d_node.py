"""plan2d_node.py — `/plan_path_2d` (spec/MOTION_API.md, "/plan_path_2d").

Needs no robot description. The service runs on its own provider worker
thread (services/provider.py), so a slow plan never blocks the gateway.
"""

from __future__ import annotations

import logging
import random
import time
from typing import Any, Dict, List, Tuple

from broker import Broker
from planning.rrt_connect import rrt_connect
from planning.space2d import Boundary2D, Circle, Space2D, segment_valid
from requests_util import RequestError, number, number_list, obj, positive_int, positive_number, seed_of
from services.provider import InProcessProvider, register as register_provider

log = logging.getLogger("plan2d")

Reply = Tuple[Dict[str, Any], bool, str]

DEFAULT_STEP = 0.25
DEFAULT_MAX_ITERATIONS = 5000
DEFAULT_SEED = 511
# The spec SHOULDs a reply within 5 s; RRT-Connect gives up here so an
# unreachable goal is still answered in time.
PLAN_TIME_BUDGET_S = 4.0


def parse_request(args: Any) -> Tuple[Space2D, Tuple[float, float], Tuple[float, float], float, int, int]:
    args = obj(args, "args")
    start = tuple(number_list(args.get("start"), 2, "start"))
    goal = tuple(number_list(args.get("goal"), 2, "goal"))
    boundary = obj(args.get("boundary"), "boundary")
    (x_min, y_min) = number_list(boundary.get("min"), 2, "boundary.min")
    (x_max, y_max) = number_list(boundary.get("max"), 2, "boundary.max")
    raw_obstacles = args.get("obstacles")
    if not isinstance(raw_obstacles, list):
        raise RequestError("obstacles is required and must be a list")
    obstacles: List[Circle] = []
    for i, o in enumerate(raw_obstacles):
        o = obj(o, f"obstacles[{i}]")
        cx, cy = number_list(o.get("center"), 2, f"obstacles[{i}].center")
        r = number(o.get("radius"), f"obstacles[{i}].radius")
        obstacles.append(Circle(cx, cy, r))
    step = positive_number(args.get("step_size"), DEFAULT_STEP)
    max_it = positive_int(args.get("max_iterations"), DEFAULT_MAX_ITERATIONS, "max_iterations")
    seed = seed_of(args)
    space = Space2D(Boundary2D(x_min, y_min, x_max, y_max), obstacles)
    return space, start, goal, step, max_it, DEFAULT_SEED if seed is None else seed


def plan_path_2d(args: Any) -> Reply:
    try:
        space, start, goal, step, max_it, seed = parse_request(args)
    except RequestError as exc:
        return {}, False, str(exc)

    if not space.valid(start):
        return {"found": False}, True, "start is not a valid point (outside the boundary or inside an obstacle)"
    if not space.valid(goal):
        return {"found": False}, True, "goal is not a valid point (outside the boundary or inside an obstacle)"

    t0 = time.monotonic()
    result = rrt_connect(space, start, goal, step, max_it, random.Random(seed),
                         deadline=t0 + PLAN_TIME_BUDGET_S)
    elapsed = time.monotonic() - t0
    log.info("plan_path_2d: %s after %d iterations, trees %s, %.2f s",
             result.reason, result.iterations, result.tree_sizes, elapsed)

    if result.path is None:
        return {"found": False, "iterations": result.iterations}, True, \
            f"no path found ({result.reason}, {result.iterations} iterations)"

    path = [list(map(float, p)) for p in result.path]
    # Belt and braces: never answer found:true with a path that breaks the contract.
    ok = (len(path) >= 2 and tuple(path[0]) == tuple(start) and tuple(path[-1]) == tuple(goal)
          and all(segment_valid(a, b, space.boundary, space.obstacles) for a, b in zip(path, path[1:])))
    if not ok:
        log.error("planner returned a path that fails its own check: %r", path)
        return {"found": False}, True, "internal error: planned path failed validation"
    return {"found": True, "path": path, "iterations": result.iterations}, True, ""


def register(broker: Broker) -> List[InProcessProvider]:
    return [register_provider(broker, "/plan_path_2d", plan_path_2d)]
