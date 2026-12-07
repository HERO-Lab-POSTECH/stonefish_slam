"""`mapping.pose_source: odom` — the maps read dead reckoning, everything else stays SLAM.

`DeadReckoningPoseView` is how that switch reaches the mappers: they read
``kf.pose``/``kf.pose3`` (and duck-type the rest), so the view answers those two
with the dead-reckoning pose and forwards every other attribute. If it leaked the
SLAM pose, or swallowed an attribute the mappers probe with ``hasattr``, the
``odom`` maps would silently be the ``slam`` maps (or lose keyframes).

The second half pins the wiring in slam.py by AST (the module cannot be
path-loaded — CONVENTIONS §2.8): both map consumers, the map tick and the
semantic re-projection, must go through `mapping_keyframes`, or the 3D map and
its labels would be placed with different poses.
"""
import ast
import sys
from pathlib import Path

import numpy as np
import pytest

gtsam = pytest.importorskip("gtsam")

SLAM_PY = Path(__file__).resolve().parents[1] / "core" / "slam.py"


@pytest.fixture
def types_mod(load_factor_graph):
    # load_factor_graph path-loads core/types.py under its real name (ROS stubs
    # in place) on the way to factor_graph.py; that module is what we need.
    return sys.modules["stonefish_slam.core.types"]


@pytest.fixture
def keyframe(types_mod):
    dr3 = gtsam.Pose3(gtsam.Rot3.Ypr(0.3, 0.0, 0.0), gtsam.Point3(10.0, -4.0, 6.5))
    kf = types_mod.Keyframe(True, "t0", dr3)
    kf.update(gtsam.Pose2(12.0, -3.0, 0.5))   # the factor graph moved it away from DR
    kf.image = np.zeros((4, 4), np.uint8)
    kf.sonar_time = "sonar-stamp"
    kf.key = 7
    return kf


def test_pose_and_pose3_are_the_dead_reckoning_ones(types_mod, keyframe):
    view = types_mod.DeadReckoningPoseView(keyframe)
    assert view.pose.equals(keyframe.dr_pose, 1e-12)
    assert view.pose3.equals(keyframe.dr_pose3, 1e-12)
    assert not view.pose.equals(keyframe.pose, 1e-6), "test premise: SLAM pose differs from DR"


def test_every_other_attribute_is_the_keyframes(types_mod, keyframe):
    view = types_mod.DeadReckoningPoseView(keyframe)
    assert view.image is keyframe.image
    assert view.sonar_time == "sonar-stamp"
    assert view.time == "t0"
    assert view.key == 7
    assert hasattr(view, "image")
    assert not hasattr(view, "no_such_attribute"), \
        "a missing attribute must stay missing, as the mappers probe with hasattr"


def test_the_view_is_read_only_and_leaves_the_keyframe_alone(types_mod, keyframe):
    slam_pose = keyframe.pose
    view = types_mod.DeadReckoningPoseView(keyframe)
    with pytest.raises(AttributeError):
        view.image = None
    assert keyframe.pose is slam_pose, "wrapping must not touch the SLAM estimate"


def _calls_mapping_keyframes(node):
    return (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
            and node.func.attr == "mapping_keyframes")


def test_both_map_consumers_go_through_mapping_keyframes():
    tree = ast.parse(SLAM_PY.read_text(encoding="utf-8"))

    tick = [n for n in ast.walk(tree) if isinstance(n, ast.Assign)
            and any(isinstance(t, ast.Name) and t.id == "new_keyframes" for t in n.targets)]
    assert tick, "map tick no longer assigns new_keyframes — update this test"
    assert all(_calls_mapping_keyframes(n.value) for n in tick), \
        "the map tick hands keyframes to the mappers without mapping_keyframes()"

    relabel = next((n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef)
                    and n.name == "_label_and_publish_cloud_3d"), None)
    assert relabel is not None
    assert any(_calls_mapping_keyframes(n) for n in ast.walk(relabel)), \
        "semantic re-projection uses a different pose than the map it labels"
