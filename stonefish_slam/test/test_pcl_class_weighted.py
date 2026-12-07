"""Class-weighted ICP (T1, T2 of tracks/cam-a.md) — fallback and C++.

T1: with class probabilities that carry no information (every point the same
    distribution) `compute_weighted` returns what `compute` returns.
T2: a cluster of class-1 points with no class-1 counterpart in the target
    (a detection the target frame did not see) pulls the unweighted estimate;
    weighting correspondences by P(same class) removes most of that pull.
"""
import importlib
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("sklearn")  # pcl.py module-top import (same guard as test_pcl.py)

REL = "stonefish_slam/cpp/pcl.py"
ICP_YAML = Path(__file__).resolve().parents[2] / "config" / "icp.yaml"
BG = np.array([0.95, 0.05])
OBJ = np.array([0.05, 0.95])


# Mechanism test chain: distance gate only and a tight convergence check, so the
# only thing that differs between the two calls is the class weight. (The shipped
# icp.yaml also trims to the closest 40 %, which hides a far spurious cluster by
# itself — T1 runs on the shipped file.)
MECHANISM_YAML = """readingDataPointsFilters:
referenceDataPointsFilters:
matcher:
  KDTreeMatcher:
    knn: 1
    epsilon: 0
    maxDist: 10.0
outlierFilters:
  - MaxDistOutlierFilter:
      maxDist: 3.0
errorMinimizer:
  PointToPointErrorMinimizer
transformationCheckers:
  - CounterTransformationChecker:
      maxIterationCount: 200
  - DifferentialTransformationChecker:
      minDiffRotErr: 0.00001
      minDiffTransErr: 0.00001
      smoothLength: 4
inspector:
  NullInspector
"""


def _fallback(load_module, tight=False):
    icp = load_module(REL, "pcl_weighted_under_test").ICP()
    if tight:
        icp.tolerance, icp.max_iterations = 1e-7, 200
    return icp


def _cpp(yaml_path=ICP_YAML):
    try:
        pcl = importlib.import_module("stonefish_slam.pcl")
    except ImportError:
        pytest.skip("pcl extension not staged (see test_cpp_extensions.py)")
    if not hasattr(pcl.ICP, "compute_weighted"):
        pytest.skip("staged pcl extension predates compute_weighted")
    icp = pcl.ICP()
    icp.loadFromYaml(str(yaml_path))
    return icp


def _se2(x, y, th):
    c, s = np.cos(th), np.sin(th)
    return np.array([[c, -s, x], [s, c, y], [0, 0, 1.0]])


def _apply(T, P):
    return P @ T[:2, :2].T + T[:2, 2]


def _scene():
    """Scattered background returns + a class-1 blob; returns target points/probs."""
    rng = np.random.default_rng(0)
    bg = rng.uniform([0.0, 0.0], [8.0, 6.0], (300, 2))
    obj = np.array([5.0, 3.0]) + rng.normal(0.0, 0.3, (60, 2))
    pts = np.r_[bg, obj]
    probs = np.r_[np.tile(BG, (len(bg), 1)), np.tile(OBJ, (len(obj), 1))]
    return pts, probs


def _case():
    tgt, tgt_p = _scene()
    T_true = _se2(0.15, -0.10, np.radians(2.0))
    src = _apply(np.linalg.inv(T_true), tgt)
    # spurious class-1 detection: an echo of 60 background returns 0.6 m away
    # (+y), absent from the target, so every one of its matches pulls the same way
    spur = src[:60] + [0.0, 0.6]
    src = np.r_[src, spur]
    src_p = np.r_[tgt_p, np.tile(OBJ, (len(spur), 1))]
    return src, src_p, tgt, tgt_p, T_true


def _err(T, T_true):
    return float(np.linalg.norm(T[:2, 2] - T_true[:2, 2]))


@pytest.mark.parametrize("which", ["fallback", "cpp"])
def test_uninformative_classes_reproduce_unweighted(which, load_module):
    icp = _fallback(load_module) if which == "fallback" else _cpp()
    tgt, _ = _scene()
    src = _apply(np.linalg.inv(_se2(0.2, 0.1, np.radians(3.0))), tgt)
    p_s = np.tile([0.6, 0.4], (len(src), 1))
    p_t = np.tile([0.6, 0.4], (len(tgt), 1))
    st0, T0 = icp.compute(np.float32(src), np.float32(tgt), np.eye(3, dtype=np.float32))
    st1, T1 = icp.compute_weighted(np.float32(src), np.float32(tgt), np.eye(3, dtype=np.float32),
                                   np.float32(p_s), np.float32(p_t))
    assert st0 == st1 == "success"
    np.testing.assert_allclose(T1, T0, atol=1e-5)


@pytest.mark.parametrize("which", ["fallback", "cpp"])
def test_class_weights_remove_the_pull_of_an_unmatched_detection(which, load_module, tmp_path):
    if which == "fallback":
        icp = _fallback(load_module, tight=True)
    else:
        (tmp_path / "icp.yaml").write_text(MECHANISM_YAML)
        icp = _cpp(tmp_path / "icp.yaml")
    src, src_p, tgt, tgt_p, T_true = _case()
    guess = np.eye(3, dtype=np.float32)
    _, T_u = icp.compute(np.float32(src), np.float32(tgt), guess)
    _, T_w = icp.compute_weighted(np.float32(src), np.float32(tgt), guess,
                                  np.float32(src_p), np.float32(tgt_p))
    e_u, e_w = _err(T_u, T_true), _err(T_w, T_true)
    assert e_w < e_u, (e_u, e_w)
    assert e_w < 0.05, (e_u, e_w)


def test_fallback_rejects_misaligned_probabilities(load_module):
    icp = _fallback(load_module)
    tgt, tgt_p = _scene()
    with pytest.raises(ValueError):
        icp.compute_weighted(tgt, tgt, np.eye(3), tgt_p[:-1], tgt_p)
