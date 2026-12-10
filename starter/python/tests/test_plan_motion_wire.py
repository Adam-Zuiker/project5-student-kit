"""Wire: /plan_motion on a planar 2-link arm. Start `make run` first.

Every returned point is re-checked here with a small planar FK written by
hand for THIS robot, independent of the runtime's collision checker.
"""

import math

from rosbridge_client import Rosbridge

ARM = """<?xml version="1.0"?>
<robot name="planar2">
  <link name="base"><collision><geometry><box size="0.2 0.2 0.1"/></geometry></collision></link>
  <joint name="shoulder" type="revolute"><parent link="base"/><child link="upper"/>
    <origin xyz="0 0 0.1"/><axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
  <link name="upper"><collision><origin xyz="UPPER_HALF 0 0"/><geometry><box size="UPPER_LEN 0.06 0.06"/></geometry></collision></link>
  <joint name="elbow" type="revolute"><parent link="upper"/><child link="fore"/>
    <origin xyz="UPPER_LEN 0 0"/><axis xyz="0 0 1"/><limit lower="-2.5" upper="2.5"/></joint>
  <link name="fore"><visual><origin xyz="0.2 0 0"/><geometry><box size="0.4 0.06 0.06"/></geometry></visual></link>
</robot>"""


def arm(upper_len):
    return (ARM.replace("UPPER_HALF", repr(upper_len / 2)).replace("UPPER_LEN", repr(upper_len)))


SPHERE = {"center": [0.65, 0.0, 0.1], "radius": 0.1}
SCENE = {"boundary": {"min": [-2, -2, -1], "max": [2, 2, 2]}, "spheres": [SPHERE]}


def hand_valid(q1, q2, upper_len, spheres):
    """Planar FK by hand: both moving links are boxes along their own +x."""
    if not (-3 <= q1 <= 3 and -2.5 <= q2 <= 2.5):
        return False
    links = [((0.0, 0.0), q1, upper_len),
             ((upper_len * math.cos(q1), upper_len * math.sin(q1)), q1 + q2, 0.4)]
    for s in spheres:
        cx, cy, cz = s["center"]
        r = s["radius"]
        for (px, py), th, length in links:
            dx, dy = cx - px, cy - py
            lx = math.cos(th) * dx + math.sin(th) * dy     # Rz(-th) · (c - p)
            ly = -math.sin(th) * dx + math.cos(th) * dy
            lz = cz - 0.1
            if -r <= lx <= length + r and -0.03 - r <= ly <= 0.03 + r and -0.03 - r <= lz <= 0.03 + r:
                return False
        if abs(cx) <= 0.1 + r and abs(cy) <= 0.1 + r and abs(cz) <= 0.05 + r:  # base box
            return False
    return True


def config(q1, q2):
    return {"name": ["shoulder", "elbow"], "position": [q1, q2]}


def test_arm_swings_past_a_sphere():
    with Rosbridge() as ros:
        v = ros.call_service("/param_server/set_param", {"name": "robot_description", "value": arm(0.5)})
        version = v["values"]["version"]
        reply = ros.call_service("/plan_motion", {
            "start": config(-1.5, 0.0), "goal": config(1.5, 0.0), "scene": SCENE,
            "base_dofs": False, "max_iterations": 2000}, timeout=25)
    vals = reply["values"]
    assert reply["result"] is True and vals.get("found") is True, reply
    assert vals["description_version"] >= version, vals
    names = vals["trajectory"]["joint_names"]
    assert sorted(names) == ["elbow", "shoulder"], names
    pts = [dict(zip(names, p["positions"])) for p in vals["trajectory"]["points"]]
    assert abs(pts[0]["shoulder"] + 1.5) <= 1e-6 and abs(pts[0]["elbow"]) <= 1e-6, pts[0]
    assert abs(pts[-1]["shoulder"] - 1.5) <= 1e-6 and abs(pts[-1]["elbow"]) <= 1e-6, pts[-1]
    for i, p in enumerate(pts):
        assert hand_valid(p["shoulder"], p["elbow"], 0.5, [SPHERE]), (i, p)
    for a, b in zip(pts, pts[1:]):
        assert max(abs(a[n] - b[n]) for n in names) <= 0.05 + 1e-9, (a, b)


def test_blocked_one_joint_swing_reports_no_path():
    one = """<robot name="one"><link name="base"/>
      <joint name="j" type="revolute"><parent link="base"/><child link="rod"/>
        <axis xyz="0 0 1"/><limit lower="-2" upper="2"/></joint>
      <link name="rod"><collision><origin xyz="0.5 0 0"/><geometry><box size="1 0.05 0.05"/></geometry></collision></link>
    </robot>"""
    with Rosbridge() as ros:
        ros.call_service("/param_server/set_param", {"name": "robot_description", "value": one})
        reply = ros.call_service("/plan_motion", {
            "start": {"name": ["j"], "position": [-1.0]}, "goal": {"name": ["j"], "position": [1.0]},
            "scene": {"boundary": {"min": [-2, -2, -1], "max": [2, 2, 1]},
                      "spheres": [{"center": [0.7, 0.0, 0.0], "radius": 0.1}]},
            "base_dofs": False, "max_iterations": 2000}, timeout=25)
    assert reply["values"].get("found") is not True, reply


def test_reload_changes_the_answer_and_bad_requests_are_rejected():
    with Rosbridge() as ros:
        ros.call_service("/param_server/set_param", {"name": "robot_description", "value": arm(0.5)})
        # A longer upper arm (0.6) at shoulder 0 now reaches the sphere: the start is invalid.
        v2 = ros.call_service("/param_server/set_param", {"name": "robot_description", "value": arm(0.6)})
        version = v2["values"]["version"]
        reply = ros.call_service("/plan_motion", {
            "start": config(0.0, 0.0), "goal": config(1.5, 0.0), "scene": SCENE,
            "base_dofs": False, "max_iterations": 2000}, timeout=25)
        assert reply["values"].get("found") is not True, reply
        assert reply["values"]["description_version"] >= version, reply
        bad = ros.call_service("/plan_motion", {
            "start": config(0.0, 0.0), "goal": config(1.5, 0.0), "scene": SCENE,
            "base_dofs": "yes", "max_iterations": 2000})
        assert bad["result"] is False and bad["status"], bad
        assert "description_version" in bad["values"], bad
