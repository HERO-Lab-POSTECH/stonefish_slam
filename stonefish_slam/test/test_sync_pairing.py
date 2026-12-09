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
import importlib.util
import sys
import types
from pathlib import Path

import pytest


def _by_path(rel, name):
    """A pure core module by file path, as conftest's load_module does: stonefish_slam.core's __init__
    imports rclpy (mapping_2d), which the CI runner does not have."""
    spec = importlib.util.spec_from_file_location(name, str(Path(__file__).resolve().parents[2] / rel))
    mod = sys.modules[name] = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


_lignav = _by_path('stonefish_slam/core/lignav.py', 'lignav_under_test')
NavInbox, SonarNavPairer = _lignav.NavInbox, _lignav.SonarNavPairer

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
    assert "feature_odom_sync_max_delay" in args, "the widest sample spacing must come from the parameter"
    assert len(pairer.args) == 2 and not pairer.keywords, \
        "no count bound on waiting frames: which frames it dropped depended on thread timing (tracks/spread.md)"
    registered = {(n.func.value.attr, n.args[0].attr) for n in ast.walk(func)
                  if isinstance(n, ast.Call) and getattr(n.func, "attr", None) == "registerCallback"
                  and isinstance(n.func.value, ast.Attribute)}
    assert registered == {("sonar_sub", "_sonar_callback"), ("odom_sub", "_nav_callback")}


def test_both_odometry_types_reach_the_pairer():
    """_nav_callback reads LIGnav and Odometry poses; _paired builds the Odometry for both."""
    nav = ast.dump(_func(_slam_tree(), "_nav_callback"))
    assert "lignav_local_pose3" in nav and "r2g" in nav
    paired = ast.dump(_func(_slam_tree(), "_paired"))
    assert "_lignav_to_world_odom" in paired and "_release_paired_frames" in paired
    assert "slam_callback_integrated" in ast.dump(_func(_slam_tree(), "_release_paired_frames"))


def _lift(name, namespace):
    """Execute a method of slam.py (its real source) in `namespace`; return it."""
    module = ast.fix_missing_locations(ast.Module(body=[_func(_slam_tree(), name)], type_ignores=[]))
    exec(compile(module, "slam.py", "exec"), namespace)
    return namespace[name]


def _nav_node(odom_type):
    """A node whose navigation callback queues for the pairer and publishes (both recorded)."""
    published = []
    node = types.SimpleNamespace(odom_type=odom_type, _nav_inbox=NavInbox(10 ** 18),
                                 _input_gc=types.SimpleNamespace(trigger=lambda: published.append("wake")),
                                 _publish_nav_rate_pose=lambda *a: published.append(a))
    return node, published


def test_nav_callback_queues_the_stamp_pose_and_message_for_the_pairer_in_order():
    node, published = _nav_node("lignav")
    msg = types.SimpleNamespace(header=types.SimpleNamespace(stamp=7))
    _lift("_nav_callback", {"_stamp_to_ns": lambda s: s,
                            "lignav_local_pose3": lambda m: ("pose", m)})(node, msg)
    assert list(node._nav_inbox) == [(7, ("pose", msg), msg)], \
        "(stamp, pose, message): the pairer's add_nav order"
    assert published == ["wake", (msg, ("pose", msg))], \
        "the pairing is woken, and the same pose goes to the navigation-rate output"


def test_nav_callback_gives_the_pairer_the_odometry_pose_for_odom_type_odometry():
    node, published = _nav_node("odometry")
    msg = types.SimpleNamespace(header=types.SimpleNamespace(stamp=7),
                                pose=types.SimpleNamespace(pose="POSE_MSG"))
    _lift("_nav_callback", {"_stamp_to_ns": lambda s: s,
                            "lignav_local_pose3": None,
                            "r2g": lambda p: ("g", p)})(node, msg)
    assert list(node._nav_inbox) == [(7, ("g", "POSE_MSG"), msg)]
    assert published == ["wake", (msg, ("g", "POSE_MSG"))]


def test_navigation_and_altimeter_messages_wake_the_pairing_without_a_sonar_frame():
    """What comes after the last sonar frame (end of a recording, a sonar dropout) must still pair
    and release the frames waiting for it: a guard condition in the sonar's group (the default),
    fired by both readers, does what the sonar callback does without a new frame."""
    tree = _slam_tree()
    init = ast.unparse(_func(tree, "_init_subscribers_and_publishers"))
    assert "self._input_gc = self.create_guard_condition(self._input_arrived)" in init, \
        "in the default group, with the sonar callback"
    assert "self._input_gc.trigger()" in ast.unparse(_func(tree, "_altitude_callback"))
    calls = []
    pairer = types.SimpleNamespace(add_nav=lambda *a: calls.append(("nav",) + a))
    node = types.SimpleNamespace(nav_pairer=pairer, _nav_inbox=NavInbox(10 ** 18),
                                 _release_paired_frames=lambda: calls.append(("release",)))
    node._nav_inbox.push(1, "p1", "m1")
    node._nav_inbox.push(2, "p2", "m2")
    _lift("_input_arrived", {})(node)
    assert calls == [("nav", 1, "p1", "m1"), ("nav", 2, "p2", "m2"), ("release",)]
    assert not node._nav_inbox


def test_sonar_callback_feeds_the_queued_navigation_first_then_the_frame():
    calls = []
    pairer = types.SimpleNamespace(add_nav=lambda *a: calls.append(("nav",) + a),
                                   add_sonar=lambda *a: calls.append(("sonar",) + a))
    node = types.SimpleNamespace(nav_pairer=pairer, _nav_inbox=NavInbox(10 ** 18),
                                 _release_paired_frames=lambda: calls.append(("release",)))
    node._nav_inbox.push(1, "p1", "m1")
    node._nav_inbox.push(2, "p2", "m2")
    frame = types.SimpleNamespace(header=types.SimpleNamespace(stamp="STAMP"))
    _lift("_sonar_callback", {"_stamp_to_ns": lambda s: f"ns({s})"})(node, frame)
    assert calls == [("nav", 1, "p1", "m1"), ("nav", 2, "p2", "m2"), ("sonar", "ns(STAMP)", frame),
                     ("release",)], "frames waiting for the altimeter are released on every sonar frame"
    assert not node._nav_inbox


def test_paired_converts_with_the_sonar_stamp_and_the_nearer_message_then_waits_for_the_altimeter():
    seen = []
    odom = object()
    node = types.SimpleNamespace(
        odom_type="lignav", _frames_waiting_altitude=[],
        _lignav_to_world_odom=lambda pose, stamp, nav: seen.append(("convert", pose, stamp, nav)) or odom,
        _release_paired_frames=lambda: seen.append(("release",)))
    sonar = types.SimpleNamespace(header=types.SimpleNamespace(stamp="SONAR_STAMP"))
    _lift("_paired", {})(node, sonar, "POSE", "NAV")
    assert seen == [("convert", "POSE", "SONAR_STAMP", "NAV"), ("release",)]
    assert node._frames_waiting_altitude == [(sonar, odom)], "the pair waits for the altimeter, in order"

    seen.clear()                                                     # the anchor may skip a frame
    node._frames_waiting_altitude.clear()
    node._lignav_to_world_odom = lambda *a: None
    _lift("_paired", {})(node, sonar, "POSE", "NAV")
    assert seen == [] and node._frames_waiting_altitude == [], \
        "a frame the anchor skips must not reach the SLAM callback"


def test_the_navigation_inbox_keeps_navigations_data_time_after_draining():
    inbox = NavInbox(10 ** 18)
    assert inbox.newest_ns is None
    inbox.push(5, "p", "m")
    inbox.push(3, "p", "m")                                         # out of order: data time stays 5
    inbox.drain()
    assert inbox.newest_ns == 5


def test_the_navigation_inbox_follows_time_going_back():
    """A bag played again: navigation's data time must come back with it, or the altimeter wait
    compares the new run's altimeter with the old run's navigation (rev-spread, 12-09)."""
    sec = 10 ** 9
    inbox = NavInbox(30 * sec)
    for k in range(400):                                            # 100-140 s
        inbox.push(100 * sec + k * sec // 10, "p", "m")
    assert inbox.first_ns == 100 * sec
    inbox.push(100 * sec, "p", "m")                                 # one stray old stamp: ignored
    assert inbox.newest_ns == 100 * sec + 399 * sec // 10
    inbox.push(100 * sec + sec // 10, "p", "m")                     # a second one: time went back
    assert inbox.newest_ns == inbox.first_ns == 100 * sec + sec // 10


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
    """The navigation, sonar and altimeter subscriptions are KEEP_ALL with no depth, and RELIABLE.

    A keyframe blocks the single-threaded executor for a while; any bounded depth
    drops navigation meanwhile (depth 20: 8 pairs in 20 s on a fake bag, 40 with
    1000; a v2.7 replay slower than real time still lost 77 % of the sonar frames
    into holes at 1000; evaluation recordings with 5 Hz dead reckoning: 77-207 frames
    a run dropped for navigation gaps the recorded stream does not have). Sonar at depth 20
    lost 270-1040 frames a live replay, a different set each run, and with them the keyframes
    and the loops changed (tracks/spread.md); keyframe processing no longer runs in its callback.
    """
    tree = _slam_tree()

    def profile_of(attr):
        sub = next(n for n in ast.walk(tree) if isinstance(n, ast.Assign)
                   and any(getattr(t, "attr", None) == attr for t in n.targets))
        named = {k.arg: ast.unparse(k.value) for k in sub.value.keywords}.get("qos_profile")
        return named or ast.unparse(sub.value.args[3])          # create_subscription(type, topic, cb, qos)

    for attr in ("odom_sub", "sonar_sub", "altitude_sub"):
        name = profile_of(attr)
        assign = next(n for n in ast.walk(tree) if isinstance(n, ast.Assign)
                      and any(getattr(t, "id", None) == name for t in n.targets))
        keywords = {k.arg: ast.unparse(k.value) for k in assign.value.keywords}
        assert keywords.get("history") == "HistoryPolicy.KEEP_ALL", attr
        assert "depth" not in keywords, "a depth is ignored under KEEP_ALL and invites a bound again"
        # an idle BEST_EFFORT reader missed 3-5 of 2593 sonar frames at load 4, a RELIABLE one none
        assert keywords.get("reliability") == "ReliabilityPolicy.RELIABLE", attr


def test_the_v27_profile_keeps_the_values_the_pairer_needs():
    yaml = pytest.importorskip("yaml")
    with open(REPO / "config" / "v2_7_scenario_overrides.yaml") as fh:
        p = yaml.safe_load(fh)["/**"]["ros__parameters"]
    assert "sync_queue_size" not in p, "gone: frames wait by stamp (the pairer's 30 s history), not by count"
    assert p.get("sync_max_delay", 0.5) >= 0.2, \
        "the replayed /lig_nav is lossy (gaps up to 0.21 s in 120 s): a tighter limit drops most frames"


def test_inbox_stays_within_the_pairers_horizon_when_no_sonar_arrives():
    """No sonar callback drains it: a minute and a half of 100 Hz navigation leaves the pairer's history."""
    pairer = SonarNavPairer(lambda *a: None, 0.5, 20)
    inbox = NavInbox(pairer.horizon_ns)
    step = 10 * 10 ** 6
    for i in range(9000):
        inbox.push(i * step, None)
    stamps = [s for s, _, _ in inbox]
    newest = 8999 * step
    assert stamps[-1] == newest and stamps[0] >= newest - pairer.horizon_ns
    assert len(stamps) == pairer.horizon_ns // step + 1
    assert [s for s, _, _ in inbox.drain()] == stamps and len(inbox) == 0


def test_input_publishers_are_logged_with_those_this_reader_can_connect_to():
    """A source with another reliability connects silently to nothing (rev-spread, 12-09): the
    nodes log, once, how many publishers each input has and how many this reader takes."""
    topics = _by_path('stonefish_slam/utils/topics.py', 'topics_under_test')

    def qos(reliability, durability="VOLATILE"):
        return types.SimpleNamespace(reliability=types.SimpleNamespace(name=reliability),
                                     durability=types.SimpleNamespace(name=durability))

    graph = {"/a": [types.SimpleNamespace(qos_profile=qos("RELIABLE")),
                    types.SimpleNamespace(qos_profile=qos("BEST_EFFORT"))],
             "/b": [types.SimpleNamespace(qos_profile=qos("BEST_EFFORT"))], "/c": []}
    node = types.SimpleNamespace(get_publishers_info_by_topic=lambda topic: graph[topic])
    line = topics.publisher_counts(node, [("sonar", "/a", qos("RELIABLE")), ("pressure", "/b", qos("BEST_EFFORT")),
                                          ("altitude", "/c", qos("RELIABLE"))])
    assert line == "sonar=/a pubs=2 matched=1 pressure=/b pubs=1 matched=1 altitude=/c pubs=0 matched=0"
    assert "publisher_counts(self, self._input_topics)" in ast.unparse(_func(_slam_tree(), "_process_keyframe"))
    dr = ast.parse((PKG / "core" / "dead_reckoning.py").read_text(encoding="utf-8"))
    assert "publisher_counts(self, self._input_topics)" in ast.unparse(_func(dr, "_dvl_with_attitude"))
