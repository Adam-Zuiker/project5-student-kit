"""robot_cache.py — The current `robot_description`, parsed once per version.

Adapted from Project 4's ik_node.RobotCache. Every request calls
`/param_server/get_param` (in-process, so cheap) and the URDF is only parsed
and turned into a `RobotGeometry` when the version changes. That meets the
2-second pickup bound by construction: each reply is computed for exactly
the version it echoes.

Invalid-description policy (the spec allows either): while the newest
`robot_description` is invalid, every request is rejected with
`description_version` = that invalid version.
"""

from __future__ import annotations

import logging
import threading
from dataclasses import dataclass
from typing import Any, Optional

from fk import urdf
from node_client import ServiceClient
from planning.collision import RobotGeometry

log = logging.getLogger("robot_cache")


@dataclass
class LoadedRobot:
    version: int                       # 0 = never set
    geometry: Optional[RobotGeometry]  # None if never set or invalid
    error: str                         # why there is no robot, if geometry is None


class RobotCache:
    def __init__(self, client: ServiceClient) -> None:
        self._client = client
        self._lock = threading.Lock()
        self._current = LoadedRobot(version=0, geometry=None, error="no robot_description has been set")

    def current(self) -> LoadedRobot:
        values, ok, status = self._client.call("/param_server/get_param", {"name": "robot_description"})
        if not ok or not isinstance(values, dict):
            if status == "timeout":
                return self._current  # keep answering for what we have
            return LoadedRobot(version=0, geometry=None, error="no robot_description has been set")
        version = values.get("version")
        if not isinstance(version, int) or isinstance(version, bool):
            return self._current
        with self._lock:
            if version != self._current.version:
                self._current = self._load(version, values.get("value"))
            return self._current

    @staticmethod
    def _load(version: int, value: Any) -> LoadedRobot:
        try:
            model = urdf.parse_robot_description(value)
        except urdf.DescriptionError as exc:
            log.info("rejected robot_description v%d: %s", version, exc)
            return LoadedRobot(version, None, f"robot_description v{version} is invalid: {exc}")
        except Exception as exc:  # noqa: BLE001 - a parser bug must reject, not crash
            log.exception("unexpected error parsing robot_description v%d", version)
            return LoadedRobot(version, None, f"internal error parsing robot_description: {exc!r}")
        try:
            geometry = RobotGeometry(model)
        except Exception as exc:  # noqa: BLE001 - e.g. shape_box not written yet
            log.exception("could not build collision geometry for v%d", version)
            return LoadedRobot(version, None, f"internal error building link boxes: {exc!r}")
        log.info("loaded robot %r v%d: %d links (%d with boxes, %d base), %d movable joints, root %r",
                 model.name, version, len(model.links), len(geometry.boxes),
                 len(geometry.base_links), len(geometry.movable), model.root)
        return LoadedRobot(version, geometry, "")
