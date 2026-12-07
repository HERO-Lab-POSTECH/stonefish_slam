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
import types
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


def _lift(name, namespace):
    """Execute a method of slam.py (its real source) in `namespace`; return it."""
    module = ast.fix_missing_locations(ast.Module(body=[_func(_slam_tree(), name)], type_ignores=[]))
    exec(compile(module, "slam.py", "exec"), namespace)
    return namespace[name]


def test_nav_callback_hands_the_stamp_pose_and_message_to_the_pairer_in_order():
    calls = []
    node = types.SimpleNamespace(nav_pairer=types.SimpleNamespace(add_nav=lambda *a: calls.append(a)))
    msg = types.SimpleNamespace(header=types.SimpleNamespace(stamp="STAMP"))
    _lift("_nav_callback", {"_stamp_to_ns": lambda s: f"ns({s})",
                            "lignav_local_pose3": lambda m: ("pose", m)})(node, msg)
    assert calls == [("ns(STAMP)", ("pose", msg), msg)], "(stamp, pose, message): the pairer's add_nav order"


def test_sonar_callback_hands_the_stamp_and_frame_to_the_pairer():
    calls = []
    node = types.SimpleNamespace(nav_pairer=types.SimpleNamespace(add_sonar=lambda *a: calls.append(a)))
    frame = types.SimpleNamespace(header=types.SimpleNamespace(stamp="STAMP"))
    _lift("_sonar_callback", {"_stamp_to_ns": lambda s: f"ns({s})"})(node, frame)
    assert calls == [("ns(STAMP)", frame)]


def test_paired_converts_with_the_sonar_stamp_and_the_nearer_message_then_runs_slam():
    seen = []
    odom = object()
    node = types.SimpleNamespace(
        _lignav_to_world_odom=lambda pose, stamp, nav: seen.append(("convert", pose, stamp, nav)) or odom,
        slam_callback_integrated=lambda sonar, o: seen.append(("slam", sonar, o)))
    sonar = types.SimpleNamespace(header=types.SimpleNamespace(stamp="SONAR_STAMP"))
    _lift("_paired", {})(node, sonar, "POSE", "NAV")
    assert seen == [("convert", "POSE", "SONAR_STAMP", "NAV"), ("slam", sonar, odom)]

    seen.clear()                                                     # the anchor may skip a frame
    node._lignav_to_world_odom = lambda *a: None
    _lift("_paired", {})(node, sonar, "POSE", "NAV")
    assert seen == [], "a frame the anchor skips must not reach the SLAM callback"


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


def test_odometry_history_keeps_every_message():
    """The navigation subscription is KEEP_ALL, with no depth; sonar stays bounded.

    A keyframe blocks the single-threaded executor for a while; any bounded depth
    drops navigation meanwhile (depth 20: 8 pairs in 20 s on a fake bag, 40 with
    1000; a v2.7 replay slower than real time still lost 77 % of the sonar frames
    into holes at 1000; evaluation recordings with 5 Hz dead reckoning: 77-207 frames
    a run dropped for navigation gaps the recorded stream does not have).
    """
    tree = _slam_tree()
    assign = next(n for n in ast.walk(tree) if isinstance(n, ast.Assign)
                  and any(getattr(t, "id", None) == "odom_qos_profile" for t in n.targets))
    keywords = {k.arg: k.value for k in assign.value.keywords}
    assert ast.unparse(keywords["history"]) == "HistoryPolicy.KEEP_ALL"
    assert "depth" not in keywords, "a depth is ignored under KEEP_ALL and invites a bound again"
    sonar = next(n for n in ast.walk(tree) if isinstance(n, ast.Assign)
                 and any(getattr(t, "id", None) == "qos_sub_profile" for t in n.targets))
    assert "KEEP_LAST" in ast.dump(sonar.value)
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
