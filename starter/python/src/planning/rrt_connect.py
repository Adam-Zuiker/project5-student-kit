"""planning/rrt_connect.py — RRT-Connect (Kuffner & LaValle, ICRA 2000),
written once and used for BOTH planners.

The planner never looks inside a configuration. Everything it needs to know
about the space comes from a `PlanningSpace`:

    space2d.Space2D   a point in the plane (`/plan_path_2d`)
    cspace.CSpace     a robot's joints + optional base (`/plan_motion`)

so the same `rrt_connect` solves both problems.

Handout pseudocode (docs/PROJECT5_MOTION_PLANNING.md, "RRT-Connect"):

    T_a ← tree rooted at start;  T_b ← tree rooted at goal
    repeat max_iterations times:
        q_rand ← a random sample of the space
        if EXTEND(T_a, q_rand) did not get trapped, with q_new its new vertex:
            if CONNECT(T_b, q_new) reached q_new:
                return the path start → … → q_new → … → goal
        swap T_a and T_b
    return "no path"

    EXTEND(T, q):   q_near ← the vertex of T nearest q
                    q_new  ← q_near moved one step (step_size) toward q, or q itself if closer
                    if the motion q_near → q_new is valid: add q_new to T (parent q_near); advanced
                    else: trapped
    CONNECT(T, q):  repeat EXTEND(T, q) until it reaches q or is trapped
"""

from __future__ import annotations

import random
import time
from dataclasses import dataclass, field
from typing import List, Optional, Protocol, Tuple

Config = Tuple[float, ...]

# What EXTEND / CONNECT report.
ADVANCED = "advanced"   # added a new vertex, but it is not the target yet
REACHED = "reached"     # added a new vertex that IS the target (q_new == q)
TRAPPED = "trapped"     # the step from q_near was not valid; nothing added


class PlanningSpace(Protocol):
    """What RRT-Connect needs from a space. Both implementations guarantee:

    - `steer(a, b, step)` returns `b` ITSELF (the very same tuple, so `==`
      holds exactly) when b is within one step of a; otherwise a new
      configuration one step from a toward b.
    - `motion_valid(a, b)` assumes `a` is already known valid and tests
      everything else on the straight motion a → b, including b.
    """

    def sample(self, rng: random.Random) -> Config: ...
    def distance(self, a: Config, b: Config) -> float: ...
    def steer(self, a: Config, b: Config, step: float) -> Config: ...
    def motion_valid(self, a: Config, b: Config) -> bool: ...


class Tree:
    """Vertices plus parent pointers. Vertex 0 is the root (parent -1)."""

    def __init__(self, root: Config) -> None:
        self.nodes: List[Config] = [root]
        self.parents: List[int] = [-1]

    def __len__(self) -> int:
        return len(self.nodes)

    def add(self, q: Config, parent: int) -> int:
        """Add `q` as a child of vertex `parent`; return the new vertex's index."""
        self.nodes.append(q)
        self.parents.append(parent)
        return len(self.nodes) - 1

    def nearest(self, space: PlanningSpace, q: Config) -> int:
        """Index of the vertex nearest `q` (linear scan: fast enough here)."""
        dist = space.distance
        nodes = self.nodes
        return min(range(len(nodes)), key=lambda i: dist(nodes[i], q))

    def path_from_root(self, index: int) -> List[Config]:
        """Vertices from the root down to `index`, root first."""
        path = []
        while index != -1:
            path.append(self.nodes[index])
            index = self.parents[index]
        path.reverse()
        return path


@dataclass
class PlanResult:
    path: Optional[List[Config]]          # start → goal (tree vertices, NOT densified), or None
    iterations: int = 0                   # samples drawn
    reason: str = ""                      # why it stopped: "found", "budget", "deadline", ...
    tree_sizes: Tuple[int, int] = field(default=(0, 0))  # (start tree, goal tree), for debugging


# ---------------------------------------------------------------------------
# Your RRT-Connect. tests/test_unit_rrt.py exercises these offline.
# ---------------------------------------------------------------------------


def extend(space: PlanningSpace, tree: Tree, q: Config, step: float) -> Tuple[str, int]:
    """EXTEND(T, q): one step of `tree` toward `q`.

    Returns `(status, index)`:
      - `(REACHED, i)`  a vertex equal to `q` was added at index i
      - `(ADVANCED, i)` a vertex one step toward `q` was added at index i
      - `(TRAPPED, -1)` the motion from the nearest vertex was invalid

    Use `tree.nearest`, `space.steer`, `space.motion_valid`, `tree.add`.
    """
    nearest_idx = tree.nearest(space, q)
    new_node = space.steer(tree.nodes[nearest_idx], q, step)
    if not space.motion_valid(tree.nodes[nearest_idx], new_node):
            return (TRAPPED, -1)
    new_idx = tree.add(new_node, nearest_idx)
    if new_node == q:
        return(REACHED, new_idx)
    return(ADVANCED, new_idx)


def connect(space: PlanningSpace, tree: Tree, q: Config, step: float) -> Tuple[str, int]:
    """CONNECT(T, q): EXTEND repeatedly until it reaches `q` or is trapped.

    Returns the final `(status, index)`: `(REACHED, i)` with i the vertex
    equal to `q`, or `(TRAPPED, ...)`. (A trapped CONNECT that advanced a few
    times first still leaves those vertices in the tree: that is normal.)
    """
    status = (ADVANCED, 0)
    while status[0] == ADVANCED:
        status = extend(space, tree, q, step)
    return status

def rrt_connect(space: PlanningSpace, start: Config, goal: Config, step: float,
                max_iterations: int, rng: random.Random,
                deadline: Optional[float] = None) -> PlanResult:
    """Plan from `start` to `goal`. Both endpoints are already known valid
    (the service checks them first and answers `found: false` itself).

    - Grow one tree from `start` and one from `goal`, alternating roles.
    - Stop after `max_iterations` samples (`reason="budget"`), or once
      `time.monotonic() > deadline` if a deadline is given
      (`reason="deadline"`): an unreachable goal must still be answered in
      time.
    - On success return the path start → goal: the start tree's half from
      its root, then the goal tree's half from the meeting vertex back to
      ITS root. Remember the trees swap roles every iteration, so check
      which one is which when they meet.
    """
    iteration = 0
    tree_start = Tree(start)
    tree_goal = Tree(goal)
    while iteration < max_iterations:
        if deadline is not None and time.monotonic() > deadline:
            return PlanResult(None, iteration, 'deadline', (len(tree_start.nodes), len(tree_goal.nodes)))
        q_rand = space.sample(rng=rng)
        if iteration % 2 == 0:
            extend_status = extend(space, tree_start, q_rand, step)
            if extend_status[1] == -1:
                iteration += 1
                continue
            connect_status = connect(space, tree_goal, tree_start.nodes[extend_status[1]], step)
            if connect_status[0] == REACHED:
                start_tree_path = tree_start.path_from_root(extend_status[1])
                end_tree_path = tree_goal.path_from_root(connect_status[1])
                end_tree_path.reverse()
                start_tree_path.extend(end_tree_path[1:])
                return PlanResult(path=start_tree_path, iterations=iteration, reason='found', tree_sizes=(len(tree_start.nodes), len(tree_goal.nodes)))
        else:
            extend_status = extend(space, tree_goal, q_rand, step)
            if extend_status[1] == -1:
                iteration += 1
                continue
            connect_status = connect(space, tree_start, tree_goal.nodes[extend_status[1]], step)
            if connect_status[0] == REACHED:
                start_tree_path = tree_start.path_from_root(connect_status[1])
                end_tree_path = tree_goal.path_from_root(extend_status[1])
                end_tree_path.reverse()
                start_tree_path.extend(end_tree_path[1:])
                #path = create_path(tree_start, tree_goal, connect_status[1], extend_status[1])
                return PlanResult(path=start_tree_path, iterations=iteration, reason='found', tree_sizes=(len(tree_start.nodes), len(tree_goal.nodes)))
        iteration += 1
    return PlanResult(None, iterations=iteration, reason='budget', tree_sizes=(len(tree_start.nodes), len(tree_goal.nodes)))
            

# def create_path(tree_start: Tree, tree_goal: Tree, start_idx: int, end_idx: int) -> List[Config]:
#     start_tree_path = [tree_start.nodes[start_idx]]
#     end_tree_path = [tree_goal.nodes[end_idx]]
#     while tree_start.parents[start_idx] != -1:
#         start_tree_path.append(tree_start.nodes[start_idx])
#         start_idx = tree_start.parents[start_idx]
#     start_tree_path.append(tree_start.nodes[start_idx])
#     while tree_start.parents[end_idx] != -1:
#         end_tree_path.append(tree_goal.nodes[end_idx])
#         end_idx = tree_goal.parents[end_idx]
#     end_tree_path.append(tree_goal.nodes[end_idx])
#     start_tree_path.reverse()
#     start_tree_path.append(end_tree_path)
#     return start_tree_path
        



