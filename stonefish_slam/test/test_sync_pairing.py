"""sonar + odometry pairing: every frame gets the odometry pose at its own stamp.

slam.py used `message_filters.ApproximateTimeSynchronizer`, which pairs greedily
on arrival with the first message inside `slop`: when the sonar arrives first the
pair sits at the slop edge, so the dead reckoning of a keyframe was up to `slop`
old (v2.7 real replay: abs_mean 0.04 s at slop 0.05; the default slop 0.5 is ten
times that). Both odometry types now go through core/lignav.py `SonarNavPairer`,
which interpolates the odometry at the sonar stamp — its behaviour (exactness,
either stream first, dropouts, bounds) is tested in test_lignav.py.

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


def test_the_greedy_synchronizer_is_gone():
    tree = _slam_tree()
    names = {n.id for n in ast.walk(tree) if isinstance(n, ast.Name)} | \
            {n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute)} | \
            {a.name for n in ast.walk(tree) if isinstance(n, ast.ImportFrom) for a in n.names}
    assert "ApproximateTimeSynchronizer" not in names


def test_pairer_is_built_from_the_two_parameters_and_fed_by_both_streams():
    func = _func(_slam_tree(), "_init_subscribers_and_publishers")
    pairer = next(n for n in ast.walk(func) if isinstance(n, ast.Call)
                  and getattr(n.func, "id", None) == "SonarNavPairer")
    args = ast.dump(ast.Module(body=[ast.Expr(a) for a in pairer.args], type_ignores=[]))
    assert "feature_odom_sync_max_delay" in args and "sync_queue_size" in args, \
        "the widest sample spacing and the pending-frame bound must come from the parameters"
    registered = {(n.func.value.attr, n.args[0].attr) for n in ast.walk(func)
                  if isinstance(n, ast.Call) and getattr(n.func, "attr", None) == "registerCallback"
                  and isinstance(n.func.value, ast.Attribute)}
    assert registered == {("sonar_sub", "_sonar_callback"), ("odom_sub", "_nav_callback")}


def test_both_odometry_types_reach_the_pairer():
    """_nav_callback reads LIGnav and Odometry poses; _paired builds the Odometry for both."""
    nav = ast.dump(_func(_slam_tree(), "_nav_callback"))
    assert "lignav_local_pose3" in nav and "r2g" in nav
    paired = ast.dump(_func(_slam_tree(), "_paired"))
    assert "_lignav_to_world_odom" in paired and "slam_callback_integrated" in paired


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
    """The odometry subscription keeps at least sync_queue_size messages -- it keeps all.

    A keyframe blocks the executor for a while; with the shared depth 20 the DDS
    history of 100 Hz odometry drops the partners of the sonar frames that wait
    meanwhile (fake-bag run: 8 pairs in 20 s, 40 with the deeper history). A depth of
    sync_queue_size still lost samples over longer stalls (evaluation recordings, 5 Hz
    dead reckoning: 77-207 frames a run dropped for navigation gaps the recorded stream
    does not have), so the history is KEEP_ALL; sonar stays bounded.
    """
    tree = _slam_tree()
    assign = next(n for n in ast.walk(tree) if isinstance(n, ast.Assign)
                  and any(getattr(t, "id", None) == "odom_qos_profile" for t in n.targets))
    history = next(k.value for k in assign.value.keywords if k.arg == "history")
    assert ast.unparse(history) == "HistoryPolicy.KEEP_ALL"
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
