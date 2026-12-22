"""Ground truth stays out of the estimation path unless asked for — and evaluation copes.

Operator constraint (2026-12-07): tank and sea runs are coming, so ground truth
may be used for evaluation only. For `odom_type: lignav` that means the
world_ned anchor of 김민종's run is privileged and opt-in
(`lignav_gt_anchor_topic`, default ''), and with it off /lig_nav is used as it is:
no ground-truth subscription, no frame skipped waiting for one.
Evaluation then removes the frame offset by aligning the first pose
(`traj_2d_error_accumulator` `align_first_pose`).

slam.py and the accumulator import rclpy at module top, so slam.py is checked by
AST and the accumulator's pure alignment helpers are loaded with ROS stubs.
"""
import ast
import math
import sys
import types
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]
REPO = PKG.parent


def _yaml(name):
    yaml = pytest.importorskip("yaml")
    with open(REPO / "config" / name) as fh:
        return yaml.safe_load(fh)["/**"]["ros__parameters"]


def _slam_func(name):
    tree = ast.parse((PKG / "core" / "slam.py").read_text(encoding="utf-8"))
    return tree, next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == name)


def test_anchor_is_off_by_default_and_in_the_v27_profile():
    tree, _ = _slam_func("__init__")
    defaults = {n.args[0].value: n.args[1].value for n in ast.walk(tree)
                if isinstance(n, ast.Call) and getattr(n.func, "attr", None) == "declare_parameter"
                and n.args and isinstance(n.args[0], ast.Constant)
                and len(n.args) > 1 and isinstance(n.args[1], ast.Constant)}
    assert defaults["lignav_gt_anchor_topic"] == ""
    assert _yaml("slam.yaml")["lignav_gt_anchor_topic"] == ""
    assert not _yaml("v2_7_scenario_overrides.yaml").get("lignav_gt_anchor_topic"), \
        "the v2.7 profile must not put ground truth in the estimation path"


def test_v27_profile_pins_the_sonar_tilt_of_the_v27_data():
    """The v2.7 FLS is 10 deg down (bluerov2.scn rpy 1.39626, 김민종's slam.py default, fls2 onset data)."""
    assert _yaml("v2_7_scenario_overrides.yaml")["sonar.sonar_tilt_deg"] == 10.0
    assert _yaml("slam.yaml")["sonar"]["sonar_tilt_deg"] == 30.0, "slam.yaml keeps the tilt30 default"


def test_ground_truth_is_subscribed_only_when_the_anchor_is_asked_for():
    _, func = _slam_func("_init_subscribers_and_publishers")
    gate = next(n for n in ast.walk(func) if isinstance(n, ast.If)
                and isinstance(n.test, ast.Name) and n.test.id == "anchor_topic")
    inside = ast.dump(ast.Module(body=gate.body, type_ignores=[]))
    assert "LIGnavAnchor" in inside and "_lignav_anchor_callback" in inside
    anchor_refs = [n for n in ast.walk(func) if isinstance(n, ast.Attribute)
                   and n.attr == "_lignav_anchor_callback"]
    assert all(any(r is m for m in ast.walk(ast.Module(body=gate.body, type_ignores=[])))
               for r in anchor_refs), "ground-truth subscription outside the opt-in branch"
    assert "None" in ast.dump(ast.Module(body=gate.orelse, type_ignores=[])), \
        "anchor off must leave self.lignav_anchor = None"


def test_no_frame_is_skipped_when_the_anchor_is_off():
    _, func = _slam_func("_lignav_to_world_odom")
    gate = next(n for n in func.body if isinstance(n, ast.If)
                and "lignav_anchor" in ast.dump(n.test) and isinstance(n.test, ast.Compare))
    returns_none = [n for n in ast.walk(func) if isinstance(n, ast.Return)
                    and isinstance(n.value, ast.Constant) and n.value.value is None]
    orelse = ast.Module(body=gate.orelse, type_ignores=[])
    assert returns_none and all(any(r is m for m in ast.walk(orelse)) for r in returns_none), \
        "a frame can be dropped while the anchor is off"


# ---- evaluation: first-pose alignment ----------------------------------------------

@pytest.fixture
def accumulator(load_module):
    preexisting = set(sys.modules)
    stubs = {
        "rclpy": {}, "rclpy.node": {"Node": object},
        "rclpy.qos": {"HistoryPolicy": object, "QoSProfile": object, "ReliabilityPolicy": object},
        "geometry_msgs": {}, "geometry_msgs.msg": {"PoseWithCovarianceStamped": object},
        "nav_msgs": {}, "nav_msgs.msg": {"Odometry": object},
    }
    for name, attrs in stubs.items():
        if name not in sys.modules:
            mod = types.ModuleType(name)
            for k, v in attrs.items():
                setattr(mod, k, v)
            sys.modules[name] = mod
    try:
        yield load_module("stonefish_slam/core/traj_2d_error_accumulator.py", "traj_acc_align")
    finally:
        for name in set(sys.modules) - preexisting:
            del sys.modules[name]


def test_yaw_from_quaternion(accumulator):
    for yaw in (0.0, 0.7, -2.5, math.pi / 2):
        q = types.SimpleNamespace(w=math.cos(yaw / 2), x=0.0, y=0.0, z=math.sin(yaw / 2))
        assert accumulator.yaw_from_quaternion(q) == pytest.approx(yaw)


def test_alignment_maps_a_local_frame_trajectory_onto_ground_truth(accumulator):
    """A trajectory expressed in a frame rotated by 1.1 rad and shifted lands on GT exactly."""
    gt = [(100.0 + 2.0 * k, -40.0 + 0.5 * k * k, 0.3 + 0.05 * k) for k in range(6)]
    rot, shift = 1.1, (-7.0, 13.0)

    def to_local(x, y, yaw):     # the inverse of the frame offset SLAM would carry
        c, s = math.cos(-rot), math.sin(-rot)
        x, y = x - shift[0], y - shift[1]
        return c * x - s * y, s * x + c * y, yaw - rot

    slam = [to_local(*p) for p in gt]
    a = accumulator.first_pose_alignment(gt[0], slam[0])
    for (gx, gy, _), (sx, sy, _) in zip(gt, slam):
        assert accumulator.apply_alignment(a, sx, sy) == pytest.approx((gx, gy), abs=1e-9)
