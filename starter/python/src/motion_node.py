"""motion_node.py — `/plan_motion` and the optional (ungraded)
`/check_state_validity` (spec/MOTION_API.md).

Each service has its own provider worker thread (services/provider.py), so a
plan in progress never blocks the gateway or the other services. The
`RobotCache` is the only state they share, and it is locked.

Every reply, success or error, carries `values.description_version`.
"""

from __future__ import annotations

import logging
import math
import random
import time
from typing import Any, Callable, Dict, List, Tuple

from broker import Broker
from node_client import ServiceClient
from planning.collision import RobotGeometry, Scene, Sphere
from planning.cspace import BASE_NAMES, BASE_X, BASE_Y, BASE_YAW, MAX_PATH_STEP, Coordinate, CSpace
from planning.rrt_connect import rrt_connect
from requests_util import (RequestError, is_number, number, number_list, obj, positive_int,
                           positive_number, seed_of)
from robot_cache import RobotCache
from services.provider import InProcessProvider, register as register_provider

log = logging.getLogger("motion")

Reply = Tuple[Dict[str, Any], bool, str]

DEFAULT_MAX_ITERATIONS = 2000
DEFAULT_SEED = 511
# The spec says problems are solvable "extending by a step of 0.1 to 0.3 (the
# largest change of any one coordinate)". A request's step_size overrides it.
DEFAULT_STEP = 0.2
# The spec SHOULDs a reply within 10 s.
PLAN_TIME_BUDGET_S = 8.0


# ---------------------------------------------------------------------------
# Request parsing
# ---------------------------------------------------------------------------


def parse_configuration(cfg: Any, geom: RobotGeometry, what: str) -> Dict[str, float]:
    """`{"name": [...], "position": [...]}` -> {coordinate: value} for the
    robot's movable joints and the base coordinates. Unknown names (and
    fixed joints) are ignored; nothing is clamped or wrapped."""
    if not isinstance(cfg, dict):
        raise RequestError(f"{what} must be a configuration object with name and position")
    names, positions = cfg.get("name"), cfg.get("position")
    if not isinstance(names, list) or not isinstance(positions, list):
        raise RequestError(f"{what}.name and {what}.position must be lists")
    if len(names) != len(positions):
        raise RequestError(f"{what}.name has {len(names)} entries but {what}.position has {len(positions)}")
    wanted = {n for n, _ in geom.movable} | set(BASE_NAMES)
    out: Dict[str, float] = {}
    for name, value in zip(names, positions):
        if name not in wanted:
            continue
        if not is_number(value):
            raise RequestError(f"{what} position for {name!r} is not a number: {value!r}")
        out[name] = float(value)
    return out


def parse_scene(raw: Any) -> Scene:
    scene = obj(raw, "scene")
    boundary = obj(scene.get("boundary"), "scene.boundary")
    x_min, y_min, _ = number_list(boundary.get("min"), 3, "scene.boundary.min")
    x_max, y_max, _ = number_list(boundary.get("max"), 3, "scene.boundary.max")
    raw_spheres = scene.get("spheres")
    if not isinstance(raw_spheres, list):
        raise RequestError("scene.spheres is required and must be a list")
    spheres = []
    for i, s in enumerate(raw_spheres):
        s = obj(s, f"scene.spheres[{i}]")
        c = number_list(s.get("center"), 3, f"scene.spheres[{i}].center")
        r = number(s.get("radius"), f"scene.spheres[{i}].radius")
        spheres.append(Sphere((c[0], c[1], c[2]), r))
    return Scene(x_min, y_min, x_max, y_max, tuple(spheres))


def build_cspace(geom: RobotGeometry, scene: Scene, base_dofs: bool) -> CSpace:
    """The planned coordinates: every movable joint (document order), then
    the base coordinates when `base_dofs` is true."""
    coords: List[Coordinate] = []
    limits = {name: (lo, hi) for name, lo, hi in geom.limits}
    for name, jtype in geom.movable:
        if jtype == "continuous":
            coords.append(Coordinate(name, circular=True, lo=-math.pi, hi=math.pi, bounded=False))
        else:
            lo, hi = limits[name]
            coords.append(Coordinate(name, circular=False, lo=lo, hi=hi, bounded=False))
    if base_dofs:
        coords.append(Coordinate(BASE_X, circular=False, lo=scene.x_min, hi=scene.x_max, bounded=True))
        coords.append(Coordinate(BASE_Y, circular=False, lo=scene.y_min, hi=scene.y_max, bounded=True))
        coords.append(Coordinate(BASE_YAW, circular=True, lo=-math.pi, hi=math.pi, bounded=False))
    return CSpace(coords, lambda named: geom.check(named, scene))


# ---------------------------------------------------------------------------
# Handlers
# ---------------------------------------------------------------------------


class MotionNode:
    def __init__(self, broker: Broker) -> None:
        self._robots = RobotCache(ServiceClient(broker, "motion_node"))

    def _run(self, args: Any, body: Callable[[RobotGeometry, Dict[str, Any]], Reply]) -> Reply:
        """Shared envelope: load the robot, run `body`, and make sure EVERY
        reply (success or error) carries `description_version`."""
        loaded = self._robots.current()
        try:
            if loaded.geometry is None:
                raise RequestError(loaded.error)
            values, ok, status = body(loaded.geometry, obj(args, "args"))
        except RequestError as exc:
            values, ok, status = {}, False, str(exc) or "bad request"
        except Exception as exc:  # noqa: BLE001 - a bug must still produce a well-formed reply
            log.exception("handler failed")
            values, ok, status = {}, False, f"internal error: {exc!r}"
        values["description_version"] = loaded.version
        return values, ok, status

    # -- /check_state_validity (optional, ungraded) --------------------------

    def check_state_validity(self, args: Any) -> Reply:
        return self._run(args, self._check_body)

    @staticmethod
    def _check_body(geom: RobotGeometry, args: Dict[str, Any]) -> Reply:
        named = parse_configuration(args.get("configuration"), geom, "configuration")
        scene = parse_scene(args.get("scene"))
        valid, reason = geom.check(named, scene)
        return {"valid": valid, "reason": reason}, True, ""

    # -- /plan_motion ----------------------------------------------------------

    def plan_motion(self, args: Any) -> Reply:
        return self._run(args, self._plan_body)

    @staticmethod
    def _plan_body(geom: RobotGeometry, args: Dict[str, Any]) -> Reply:
        start_named = parse_configuration(args.get("start"), geom, "start")
        goal_named = parse_configuration(args.get("goal"), geom, "goal")
        scene = parse_scene(args.get("scene"))
        base_dofs = args.get("base_dofs", False)
        if not isinstance(base_dofs, bool):
            raise RequestError(f"base_dofs must be true or false, got {base_dofs!r}")
        max_it = positive_int(args.get("max_iterations"), DEFAULT_MAX_ITERATIONS, "max_iterations")
        step = positive_number(args.get("step_size"), DEFAULT_STEP)
        seed = seed_of(args)

        space = build_cspace(geom, scene, base_dofs)
        start, goal = space.from_named(start_named), space.from_named(goal_named)
        for label, q in (("start", start), ("goal", goal)):
            ok, reason = space.check(q)
            if not ok:
                return {"found": False, "reason": reason}, True, f"{label} configuration is invalid: {reason}"

        t0 = time.monotonic()
        result = rrt_connect(space, start, goal, step, max_it,
                             random.Random(DEFAULT_SEED if seed is None else seed),
                             deadline=t0 + PLAN_TIME_BUDGET_S)
        log.info("plan_motion (%d coords): %s after %d iterations, trees %s, %d checks, %.2f s",
                 len(space.coords), result.reason, result.iterations, result.tree_sizes,
                 space.checks, time.monotonic() - t0)
        if result.path is None:
            return {"found": False, "iterations": result.iterations}, True, \
                f"no path found ({result.reason}, {result.iterations} iterations)"

        dense = space.densify(result.path)
        problem = verify_path(space, dense, start, goal)
        if problem:
            # Never answer found:true with a path that breaks the contract.
            log.error("planned path failed verification: %s", problem)
            return {"found": False}, True, f"internal error: planned path failed verification ({problem})"
        return {
            "found": True,
            "trajectory": {
                "joint_names": list(space.names),
                "points": [{"positions": [float(v) for v in q]} for q in dense],
            },
            "iterations": result.iterations,
        }, True, ""


def verify_path(space: CSpace, path: List[Tuple[float, ...]], start, goal) -> str:
    """Re-check the contract on the path about to be returned. '' if fine."""
    if len(path) < 1:
        return "empty path"
    if space.max_step(path[0], start) > 1e-6 or space.max_step(path[-1], goal) > 1e-6:
        return "endpoints do not match start/goal"
    for i, (a, b) in enumerate(zip(path, path[1:])):
        if space.max_step(a, b) > MAX_PATH_STEP:
            return f"points {i}->{i + 1} differ by {space.max_step(a, b):.4f} > {MAX_PATH_STEP}"
    for i, q in enumerate(path):
        ok, reason = space.check(q)
        if not ok:
            return f"point {i} is invalid ({reason})"
    return ""


def register(broker: Broker) -> List[InProcessProvider]:
    node = MotionNode(broker)
    return [
        register_provider(broker, "/plan_motion", node.plan_motion),
        register_provider(broker, "/check_state_validity", node.check_state_validity),
    ]
