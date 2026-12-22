"""ssm.sequential — how a keyframe pair enters the graph (krit tracks/sonar-main-code.md, 2026-12-19).

sonar_main (the default) is the operator's sequential matching (09-11 slam.py 1817-1840): a keyframe pair
whose ICP match passes the checks gets the ICP factor alone (slam_icp_noise) and the new pose starts at the
match; a pair whose match fails gets the navigation factor alone (slam_odom_noise). fused keeps both factors
on a matched pair (2026-12-08 .. 12-18). The absolute-heading factor (odom_heading_sigma) is off by default
and, when turned on, works in either mode.

slam.py imports rclpy at module top, so add_sequential_scan_matching and the methods it calls are lifted
from the source (AST) and run on a real FactorGraph with a stand-in Localization, as in
test_keyframe_choice.py. Expected values are the inputs themselves (the measurement, the sigmas), not
outputs of the code under test.
"""
import ast
import contextlib
import importlib.util
import sys
import types
from pathlib import Path

import numpy as np
import pytest

gtsam = pytest.importorskip("gtsam")
yaml = pytest.importorskip("yaml")

PKG = Path(__file__).resolve().parents[1]
SLAM = PKG / "core" / "slam.py"
ICP_NOISE = [0.1, 0.1, 0.01]       # slam_icp_noise (config/slam.yaml)
ODOM_NOISE = [0.2, 0.2, 0.02]      # slam_odom_noise
HEADING = 4.36e-3                  # the value that turns the heading factor on (TRAX2 0.25 deg)
NAV = gtsam.Pose2(1.0, 0.0, 0.0)   # navigation increment keyframe 0 -> 1
ICP = gtsam.Pose2(1.05, 0.02, 0.01)


def _lift(names, namespace):
    tree = ast.parse(SLAM.read_text(encoding="utf-8"))
    funcs = [n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name in names]
    assert {f.name for f in funcs} == set(names)
    module = ast.fix_missing_locations(ast.Module(body=funcs, type_ignores=[]))
    exec(compile(module, str(SLAM), "exec"), namespace)
    return {n: namespace[n] for n in names}


def _by_path(rel, name):
    spec = importlib.util.spec_from_file_location(name, str(PKG / rel))
    mod = sys.modules[name] = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class _Localization:
    """What add_sequential_scan_matching reads from core/localization.py: ssm_params, the SSM
    initialisation of the newest pair, ICP (`icp` None = not converged), the move gate (off), the overlap."""

    def __init__(self, fg, types_mod, icp):
        self.fg, self.types, self.icp = fg, types_mod, icp
        self.ssm_params = types.SimpleNamespace(cov_samples=0, initialization=False, max_icp_move=0.0,
                                                max_translation=3.0, max_rotation=0.5236, min_points=50)

    def initialize_sequential_scan_matching(self, keyframe):
        ret = self.types.InitializationResult()
        ret.status = self.types.STATUS.SUCCESS
        ret.source_key, ret.target_key = self.fg.current_key, self.fg.current_key - 1
        ret.source_pose, ret.target_pose = keyframe.pose, self.fg.current_keyframe.pose
        ret.source_points = ret.target_points = np.zeros((100, 2))
        return ret

    def compute_icp(self, source, target, init):
        return ("success", self.icp) if self.icp is not None else ("not converged", None)

    def gate_icp_move(self, init, est, max_move):
        return est, float(np.linalg.norm(init.between(est).translation())), False

    def get_overlap(self, source, target, transform):
        return 100


def _stamp(sec):
    return types.SimpleNamespace(sec=sec, nanosec=0)


def _run(load_factor_graph, sequential, icp, heading=0.0):
    """Keyframe 0 (prior, pushed), then keyframe 1 through add_sequential_scan_matching. Returns the
    factor graph with keyframe 1's factors and initial value still pending, and keyframe 1."""
    fg_mod = load_factor_graph
    types_mod = sys.modules["stonefish_slam.core.types"]
    smc = _by_path("core/scan_match_covariance.py", "scan_match_covariance_for_sequential")
    nav_cov = _by_path("core/nav_covariance.py", "nav_covariance_for_sequential")
    fg = fg_mod.FactorGraph()
    D = gtsam.noiseModel.Diagonal.Sigmas
    fg.set_noise_models(D(np.array([0.1, 0.1, 0.01])), D(np.array(ODOM_NOISE)), D(np.array(ICP_NOISE)))
    kf0 = fg_mod.Keyframe(True, _stamp(0), gtsam.Pose3())
    fg.add_prior_factor(kf0)
    fg.update_graph(kf0)
    kf1 = fg_mod.Keyframe(True, _stamp(1), gtsam.Pose3(gtsam.Rot3(), gtsam.Point3(NAV.x(), NAV.y(), 0.0)))

    hess = dict(cov=np.diag([1e-4, 1e-4, 1e-6]), n=100, sigma=0.05)
    ns = dict(np=np, Keyframe=fg_mod.Keyframe, ICPResult=types_mod.ICPResult, STATUS=types_mod.STATUS,
              CodeTimer=lambda *a, **k: contextlib.nullcontext(),
              icp_hessian_covariance=lambda *a: hess, icp_point_to_line_covariance=lambda *a: hess,
              random_walk_covariance=smc.random_walk_covariance,
              position_only_precisions=smc.position_only_precisions,
              increment_position_covariance=nav_cov.increment_position_covariance,
              _stamp_to_ns=lambda s: int(s.sec) * 1_000_000_000 + int(s.nanosec))
    methods = _lift(["add_sequential_scan_matching", "_odometry_noise_model", "_navigation_increment_cov",
                     "_add_heading_factor"], ns)
    logger = types.SimpleNamespace(info=lambda *a, **k: None, warn=lambda *a, **k: None)
    node = types.SimpleNamespace(
        fg=fg, localization=_Localization(fg, types_mod, icp), ssm_sequential=sequential,
        odom_sigmas=list(ODOM_NOISE), icp_odom_sigmas=list(ICP_NOISE), odom_heading_sigma=heading,
        odom_noise_density=[1.12e-3, 1.0e-3, 6.17e-3], ssm_icp_covariance_scale=970.7, ssm_icp_robust_c=2.3849,
        fft_enable=False, icp_outlier_params=(float("inf"), 1.0),
        instr=__import__("collections").Counter(), get_logger=lambda: logger,
        _log_keyframe_record=lambda *a: None, _log_instrumentation=lambda: None)
    for name, fn in methods.items():
        setattr(node, name, types.MethodType(fn, node))
    node.add_sequential_scan_matching(kf1)
    return fg, kf1, node


def _pending(fg):
    """(kind, keys, measurement, information) of every factor waiting for the next ISAM2 update.

    information is None for a robust (Cauchy) model — the python wrapper does not expose its base model;
    only the fused pair has one, and its test reads measurements, not weights."""
    out = []
    for n in range(fg.graph.size()):
        f = fg.graph.at(n)
        m = f.measured() if hasattr(f, "measured") else f.prior()
        keys = [gtsam.Symbol(k).index() for k in f.keys()]
        nm = f.noiseModel()
        info = np.asarray(nm.information()) if hasattr(nm, "information") else None
        out.append((type(f).__name__, keys, m, info))
    return out


def _between(fg):
    return [p for p in _pending(fg) if p[0] == "BetweenFactorPose2"]


def test_icp_success_pair_has_the_icp_factor_alone(load_factor_graph):
    """(a) sonar_main, ICP converged and passed the checks: one factor on the pair, the ICP match with
    slam_icp_noise; no navigation factor; the new pose starts at keyframe 0 composed with the match."""
    fg, kf1, node = _run(load_factor_graph, "sonar_main", ICP)
    between = _between(fg)
    assert len(between) == 1, between
    kind, keys, z, info = between[0]
    assert keys == [0, 1] and z.equals(ICP, 1e-12)
    assert np.allclose(info, np.diag(1.0 / np.square(ICP_NOISE)))
    assert not [p for p in _pending(fg) if p[0] == "PriorFactorPose2"]        # heading factor off by default
    X1 = gtsam.symbol("x", 1)
    assert fg.values.atPose2(X1).equals(fg.keyframes[0].pose.compose(ICP), 1e-12)
    assert node.instr["icp_factor_added"] == 1 and node.instr["odom_factor_fallback"] == 0
    fg.update_graph(kf1)          # the only factor: the solution is the match
    assert fg.keyframes[1].pose.equals(ICP, 1e-9)


def test_icp_failure_pair_has_the_navigation_factor_alone(load_factor_graph):
    """(b) sonar_main, ICP did not converge: one factor on the pair, the navigation increment with
    slam_odom_noise; the new pose starts at the navigation prediction."""
    fg, kf1, node = _run(load_factor_graph, "sonar_main", None)
    between = _between(fg)
    assert len(between) == 1, between
    kind, keys, z, info = between[0]
    assert keys == [0, 1] and z.equals(NAV, 1e-12)
    assert np.allclose(info, np.diag(1.0 / np.square(ODOM_NOISE)))
    assert not [p for p in _pending(fg) if p[0] == "PriorFactorPose2"]
    assert fg.values.atPose2(gtsam.symbol("x", 1)).equals(kf1.pose, 1e-12)
    assert node.instr["icp_factor_added"] == 0 and node.instr["odom_factor_fallback"] == 1


def test_fused_keeps_both_factors_on_a_matched_pair(load_factor_graph):
    """(b') fused, the same matched pair: the ICP factor and the navigation factor, the new pose at the
    navigation prediction (2026-12-08 .. 12-18 behaviour, sim_eval_fusion.yaml)."""
    fg, kf1, _ = _run(load_factor_graph, "fused", ICP, heading=HEADING)
    between = _between(fg)
    assert len(between) == 2 and all(p[1] == [0, 1] for p in between), between
    assert sum(p[2].equals(ICP, 1e-12) for p in between) == 1
    assert sum(p[2].equals(NAV, 1e-12) for p in between) == 1
    assert fg.values.atPose2(gtsam.symbol("x", 1)).equals(kf1.pose, 1e-12)


@pytest.mark.parametrize("icp", [ICP, None], ids=["matched", "failed"])
def test_heading_factor_turned_on_in_sonar_main(load_factor_graph, icp):
    """(b'') odom_heading_sigma > 0 in sonar_main: a unary heading factor on the new keyframe; a navigation
    factor (failed pair) then carries position only — the heading is not counted twice; the ICP factor
    keeps x, y and theta."""
    fg, _, _ = _run(load_factor_graph, "sonar_main", icp, heading=HEADING)
    priors = [p for p in _pending(fg) if p[0] == "PriorFactorPose2"]
    assert len(priors) == 1 and priors[0][1] == [1]
    assert np.allclose(priors[0][3], np.diag([0.0, 0.0, 1.0 / HEADING ** 2]))
    (kind, keys, z, info), = _between(fg)
    if icp is not None:
        assert z.equals(ICP, 1e-12) and np.allclose(info, np.diag(1.0 / np.square(ICP_NOISE)))
    else:
        assert z.equals(NAV, 1e-12)
        assert np.allclose(info, np.diag([1.0 / ODOM_NOISE[0] ** 2, 1.0 / ODOM_NOISE[1] ** 2, 0.0]))


def test_fft_gate_sees_the_navigation_model_of_the_mode(load_factor_graph):
    """The FFT seed gate and the navigation factor read one function (_navigation_increment_cov): in
    sonar_main it is slam_odom_noise for the pair, whatever the interval."""
    fg, kf1, node = _run(load_factor_graph, "sonar_main", None)
    assert np.allclose(node._navigation_increment_cov(kf1), np.diag(np.square(ODOM_NOISE)))
    node.ssm_sequential = "fused"
    assert node._navigation_increment_cov(kf1)[0, 0] < 1e-4      # the q random walk: mm over 1 s


def test_sonar_main_is_the_default_and_an_unknown_mode_stops_the_node():
    """Code default = slam.yaml (sonar_main), and the node refuses a value it does not know."""
    with open(PKG.parent / "config" / "slam.yaml") as fh:
        p = yaml.safe_load(fh)["/**"]["ros__parameters"]
    assert p["ssm"]["sequential"] == "sonar_main"
    assert p["slam_icp_noise"] == ICP_NOISE and p["slam_odom_noise"] == ODOM_NOISE
    assert p["odom_heading_sigma"] == 0.0
    src = SLAM.read_text(encoding="utf-8")
    assert "self.declare_parameter('ssm.sequential', 'sonar_main')" in src
    assert "must be 'sonar_main' or 'fused'" in src
