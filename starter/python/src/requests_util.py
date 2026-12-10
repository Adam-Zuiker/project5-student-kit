"""requests_util.py — Shared request validation for the planning services.

"Rejected" in the spec means `result: false` with a non-empty status; a
handler raises `RequestError(status)` and the node turns it into that reply.
"""

from __future__ import annotations

import math
from typing import Any, List, Optional


class RequestError(ValueError):
    """A bad request: `str(exc)` becomes the reply's `status`."""


def is_number(x: Any) -> bool:
    """JSON number: int or float, never bool (`isinstance(True, int)` is True)."""
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def number(x: Any, what: str) -> float:
    if not is_number(x):
        raise RequestError(f"{what} must be a number, got {x!r}")
    return float(x)


def number_list(x: Any, n: int, what: str) -> List[float]:
    if not isinstance(x, list) or len(x) != n:
        raise RequestError(f"{what} must be a list of exactly {n} numbers, got {x!r}")
    return [number(v, f"{what}[{i}]") for i, v in enumerate(x)]


def obj(x: Any, what: str) -> dict:
    if not isinstance(x, dict):
        raise RequestError(f"{what} must be an object, got {type(x).__name__}")
    return x


def positive_int(x: Any, default: int, what: str) -> int:
    """`max_iterations`: an integer >= 1 (missing is UNSPECIFIED: use `default`)."""
    if x is None:
        return default
    if isinstance(x, float) and x.is_integer():
        x = int(x)
    if not isinstance(x, int) or isinstance(x, bool) or x < 1:
        raise RequestError(f"{what} must be an integer >= 1, got {x!r}")
    return x


def positive_number(x: Any, default: float) -> float:
    """An optional tuning number (`step_size`): fall back to `default` when absent or odd."""
    return float(x) if is_number(x) and x > 0 else default


def seed_of(args: dict) -> Optional[int]:
    s = args.get("seed")
    return s if isinstance(s, int) and not isinstance(s, bool) else None
