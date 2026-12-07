"""sonar + odometry pairing wiring: LIGnav is interpolated, the default path keeps the synchronizer.

`odom_type: lignav` pairs through core/lignav.py `SonarNavPairer`, which interpolates
the LIGnav pose at the sonar stamp (behaviour tested in test_lignav.py). The greedy
`message_filters.ApproximateTimeSynchronizer` paired with the first message inside its
slop, so a keyframe's dead reckoning was up to `slop` old (v2.7 real replay: abs_mean
0.04 s at slop 0.05). `odom_type: odometry` — the default and the simulator — keeps
the synchronizer: interpolating there was tried and dropped or held most frames when
the node ran slower than real time (tracks/review-port.md, worker report).

slam.py cannot be imported without rclpy, so this file pins the wiring by AST.
"""
import ast
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]
REPO = PKG.parent


def _slam_tree():
    return ast.parse((PKG / "core" / "slam.py").read_text(encoding="utf-8"))


def _func(tree, name):
    return next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == name)


def _lignav_gate():
    func = _func(_slam_tree(), "_init_subscribers_and_publishers")
    return next(n for n in ast.walk(func) if isinstance(n, ast.If)
                and "odom_type" in ast.dump(n.test) and "lignav" in ast.dump(n.test)
                and any("SonarNavPairer" in ast.dump(b) for b in n.body))


def test_lignav_pairs_by_interpolation_from_the_two_parameters_and_both_streams():
    gate = _lignav_gate()
    body = ast.Module(body=gate.body, type_ignores=[])
    pairer = next(n for n in ast.walk(body) if isinstance(n, ast.Call)
                  and getattr(n.func, "id", None) == "SonarNavPairer")
    args = ast.dump(ast.Module(body=[ast.Expr(a) for a in pairer.args], type_ignores=[]))
    assert "feature_odom_sync_max_delay" in args and "sync_queue_size" in args
    registered = {(n.func.value.attr, n.args[0].attr) for n in ast.walk(body)
                  if isinstance(n, ast.Call) and getattr(n.func, "attr", None) == "registerCallback"
                  and isinstance(n.func.value, ast.Attribute)}
    assert registered == {("sonar_sub", "_sonar_callback"), ("odom_sub", "_nav_callback")}
    assert "ApproximateTimeSynchronizer" not in ast.dump(body)


def test_the_default_odometry_path_keeps_the_synchronizer_with_the_queue_parameter():
    gate = _lignav_gate()
    orelse = ast.Module(body=gate.orelse, type_ignores=[])
    calls = [n for n in ast.walk(orelse) if isinstance(n, ast.Call)
             and getattr(n.func, "id", None) == "ApproximateTimeSynchronizer"]
    assert len(calls) == 1
    assert not isinstance(calls[0].args[1], ast.Constant), "queue size is hard-coded again"
    assert "sync_queue_size" in ast.dump(calls[0].args[1])
    assert "slam_callback_integrated" in ast.dump(orelse)


def test_every_pair_is_measured_and_logged_on_its_own_line():
    tree = _slam_tree()
    cb = _func(tree, "slam_callback_integrated")
    first = cb.body[1] if isinstance(cb.body[0], ast.Expr) and isinstance(
        cb.body[0].value, ast.Constant) else cb.body[0]
    assert "_note_sync_offset" in ast.dump(first), \
        "the offset must be taken before anything can return early"
    lines = [n.value for n in ast.walk(tree) if isinstance(n, ast.Constant)
             and isinstance(n.value, str) and n.value.startswith("[INSTR] sync")]
    assert lines, "no [INSTR] sync line"


def test_odometry_history_holds_a_full_sync_queue():
    """The odometry subscription keeps at least sync_queue_size messages.

    A keyframe blocks the executor for a while; with the shared depth 20 the DDS
    history of 100 Hz odometry drops the partners of the sonar frames that wait
    meanwhile (fake-bag run: 8 pairs in 20 s, 40 with the deeper history).
    """
    tree = _slam_tree()
    assign = next(n for n in ast.walk(tree) if isinstance(n, ast.Assign)
                  and any(getattr(t, "id", None) == "odom_qos_profile" for t in n.targets))
    depth = next(k.value for k in assign.value.keywords if k.arg == "depth")
    assert "sync_queue_size" in ast.dump(depth)
    sub = next(n for n in ast.walk(tree) if isinstance(n, ast.Assign)
               and any(getattr(t, "attr", None) == "odom_sub" for t in n.targets))
    assert "odom_qos_profile" in ast.dump(sub.value)


def test_the_v27_profile_keeps_the_values_the_pairer_needs():
    yaml = pytest.importorskip("yaml")
    with open(REPO / "config" / "v2_7_scenario_overrides.yaml") as fh:
        p = yaml.safe_load(fh)["/**"]["ros__parameters"]
    assert p["sync_queue_size"] >= 100, "two players: either stream can lead by seconds (9 Hz sonar)"
    assert p.get("sync_max_delay", 0.5) >= 0.2, \
        "the replayed /lig_nav is lossy (gaps up to 0.21 s in 120 s): a tighter limit drops most frames"
