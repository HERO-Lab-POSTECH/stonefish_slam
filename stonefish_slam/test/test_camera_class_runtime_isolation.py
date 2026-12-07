"""T4 of tracks/cam-a.md — the camera-class runtime path uses images only.

The offline label tools (tools/camera_class_offline/) read ground-truth odometry
and the scene mesh. Nothing on the runtime path may import them, subscribe to a
ground-truth topic, or open a scene / mesh file. Checked statically on the AST,
so it runs without ROS.
"""
import ast
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
RUNTIME = [
    "stonefish_slam/core/camera_class.py",
    "stonefish_slam/core/camera_class_input.py",
    "stonefish_slam/core/camera_semantic.py",
    "stonefish_slam/nodes/camera_semantic_node.py",
]
FORBIDDEN_MODULES = ("tools", "camera_class_offline", "scene_gt", "make_dataset",
                     "open3d", "rosbags", "trimesh")
# ground-truth / scene strings: the sim GT odometry topic and scene / mesh files
FORBIDDEN_TEXT = ("/odometry", ".scn", ".obj", "ground_truth", "groundtruth")


@pytest.mark.parametrize("rel", RUNTIME)
def test_runtime_module_imports_no_offline_tool(rel):
    tree = ast.parse((ROOT / rel).read_text())
    for node in ast.walk(tree):
        names = []
        if isinstance(node, ast.Import):
            names = [a.name for a in node.names]
        elif isinstance(node, ast.ImportFrom):
            names = [node.module or ""]
        for n in names:
            assert not any(part in FORBIDDEN_MODULES for part in n.split(".")), f"{rel}: import {n}"


@pytest.mark.parametrize("rel", RUNTIME)
def test_runtime_module_names_no_ground_truth_source(rel):
    tree = ast.parse((ROOT / rel).read_text())
    docstrings = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.FunctionDef, ast.ClassDef)) and node.body \
                and isinstance(node.body[0], ast.Expr) and isinstance(node.body[0].value, ast.Constant):
            docstrings.add(id(node.body[0].value))   # prose may cite the .scn it came from
    for node in ast.walk(tree):
        if isinstance(node, ast.Constant) and isinstance(node.value, str) and id(node) not in docstrings:
            for bad in FORBIDDEN_TEXT:
                assert bad not in node.value.lower(), f"{rel}: string {node.value!r}"


def test_slam_node_wires_camera_class_without_odometry_subscription():
    """camera_class_input subscribes to Image and CameraInfo only."""
    tree = ast.parse((ROOT / "stonefish_slam/core/camera_class_input.py").read_text())
    subscribed = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and getattr(node.func, "attr", "") == "create_subscription":
            subscribed.add(ast.unparse(node.args[0]))
    assert subscribed == {"CameraInfo", "Image"}
