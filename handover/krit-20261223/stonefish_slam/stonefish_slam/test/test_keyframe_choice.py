"""Keyframes depend on the input, not on scheduling (tracks/spread.md, 2026-12-08).

Two live replays of the same bag at the same low load chose different keyframes from the first
one on (39 of 377 stamps in common) and inserted 18 and 8 loops. Three things in the node let
thread timing choose: features were extracted on "every 5th frame received" (`filter.skip`), so a
frame lost before the callback shifted every later candidate; keyframe processing ran in the sonar
callback, so frames were lost while it ran (270-1040 a replay at depth 20); and the altitude a
frame was projected with was whichever sample had been handled last. Pinned here:

1. A frame's features do not depend on how many frames were extracted before it.
2. The choice of keyframes reads only the frames, the last keyframe chosen and the altitude at
   the frame's stamp: frames missing between keyframes, or keyframes not yet processed, do not
   change it. The sonar path never reaches keyframe processing, which runs in a callback group of
   its own; main() spins a thread per group. mapping-only mode makes the same choice (it has no
   Localization; without the motion test it took every 18 Hz frame).
3. A frame is projected with the newest altitude sample stamped at or before it; samples that
   arrive later do not change it. Keyframe processing reads the altitude its keyframe carries.
4. A paired frame waits until no altitude sample at or before its stamp can still arrive (12-09: a
   1-CPU replay projected a keyframe with a sample 0.5 s old, because the right one had not
   arrived yet; a cut-off by the altimeter's usual lag plus its period still let 0.46-2.27 s old
   samples in; the newest stamp plus the shortest interval seen let jittered stamps choose by
   timing). The altimeter's newest message, valid or not, settles frames up to its stamp — from the
   first frame on: at start-up frames wait for its first message too; a silent altimeter holds
   them until it speaks again or for navigation's whole history (30 s) since its last message, or
   since navigation's first sample when none has come. Time going back (a bag played again)
   restarts the altimeter's history, and frames waiting from before navigation's jump are dropped.

slam.py imports rclpy at module top, so its methods are lifted from the source (AST) and run with
stand-ins, as in test_nav_rate_output.py.
"""
import ast
import collections
import sys
import threading
import types
import typing
from pathlib import Path

import numpy as np
import pytest

gtsam = pytest.importorskip("gtsam")

PKG = Path(__file__).resolve().parents[1]
SEC = 1_000_000_000


def _by_path(rel, name):
    """A pure core module by file path (stonefish_slam.core's __init__ imports rclpy)."""
    import importlib.util
    spec = importlib.util.spec_from_file_location(name, str(PKG / rel))
    mod = sys.modules[name] = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


_lignav = _by_path("core/lignav.py", "lignav_for_keyframe_choice")
_keyframe_source = _by_path("core/keyframe_source.py", "keyframe_source_for_keyframe_choice")


def _tree(rel):
    return ast.parse((PKG / rel).read_text(encoding="utf-8"))


def _func(tree, name):
    return next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == name)


def _lift(rel, name, namespace):
    """Execute a method (its real source) in `namespace`; return it."""
    module = ast.fix_missing_locations(ast.Module(body=[_func(_tree(rel), name)], type_ignores=[]))
    exec(compile(module, rel, "exec"), namespace)
    return namespace[name]


def _self_calls(func):
    return {n.func.attr for n in ast.walk(func) if isinstance(n, ast.Call)
            and isinstance(n.func, ast.Attribute) and isinstance(n.func.value, ast.Name)
            and n.func.value.id == "self"}


def _self_attrs(func):
    return {n.attr for n in ast.walk(func) if isinstance(n, ast.Attribute)
            and isinstance(n.value, ast.Name) and n.value.id == "self"}


def _reachable(tree, roots):
    """slam.py methods reachable from `roots` through self.<method>(...) calls."""
    methods = {n.name: n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef)}
    seen, todo = set(), list(roots)
    while todo:
        name = todo.pop()
        if name in seen or name not in methods:
            continue
        seen.add(name)
        todo.extend(_self_calls(methods[name]))
    return {name: methods[name] for name in seen}


# ---- 1. features of a frame -------------------------------------------------------------

class _Param:
    def __init__(self, v):
        self.integer_value = self.double_value = self.string_value = v


class _Node:
    """What FeatureExtraction.__init__ reads from its parent node: slam.yaml's values."""
    PARAMS = {'vehicle_name': 'bluerov2', 'CFAR.Ntc': 20, 'CFAR.Ngc': 10, 'CFAR.Pfa': 0.01,
              'CFAR.rank': 10, 'CFAR.alg': 'SOCA', 'filter.threshold': 0, 'filter.resolution': 0.5,
              'filter.radius': 1.0, 'filter.min_points': 5,
              'filter.skip': 5,     # the old slam.yaml value; code that no longer reads it ignores it
              'visualization.coordinates': 'cartesian', 'visualization.radius': 2.0,
              'visualization.color': 'green', 'sonar.horizontal_fov': 130.0, 'sonar.vertical_fov': 20.0,
              'sonar.num_beams': 512, 'sonar.num_bins': 256, 'sonar.range_min': 0.5,
              'sonar.range_max': 30.0, 'sonar.sonar_tilt_deg': 30.0, 'sonar.projection': 'altitude'}
    altitude_m = 6.4

    def get_parameter(self, name):
        return types.SimpleNamespace(get_parameter_value=lambda: _Param(self.PARAMS[name]))

    def get_logger(self):
        return types.SimpleNamespace(info=lambda *a, **k: None, debug=lambda *a, **k: None)


@pytest.fixture
def feature_extraction(load_module):
    stubs = {"cv2": {}, "cv_bridge": {"CvBridge": object}, "stonefish_slam": {},
             "stonefish_slam.core": {}, "stonefish_slam.core.cfar": {"CFAR": lambda *a: None},
             "sensor_msgs": {}, "sensor_msgs.msg": {"CompressedImage": type("CompressedImage", (), {})}}
    preexisting = set(sys.modules)
    for name, attrs in stubs.items():
        if name not in sys.modules:
            mod = types.ModuleType(name)
            for k, v in attrs.items():
                setattr(mod, k, v)
            sys.modules[name] = mod
    try:
        yield load_module("stonefish_slam/core/feature_extraction.py", "feature_extraction_choice")
    finally:
        for name in set(sys.modules) - preexisting:
            del sys.modules[name]


def test_features_of_a_frame_do_not_depend_on_how_many_frames_came_before(feature_extraction):
    """Built the way the node builds it (slam.yaml values, the old filter.skip 5 included)."""
    fe = feature_extraction.FeatureExtraction(_Node())
    polar = np.zeros((256, 512), dtype=np.uint8)
    polar[[60, 90, 120], [140, 256, 400]] = 255
    fe.BridgeInstance = types.SimpleNamespace(imgmsg_to_cv2=lambda msg, desired_encoding=None: polar)
    fe.detector = types.SimpleNamespace(detect=lambda img, alg: img > 0)
    results = [fe.extract_features_with_pixels(object())[0] for _ in range(6)]
    assert all(len(r) == 3 for r in results), \
        f"points per call {[len(r) for r in results]}: the frame's features depend on the call count"
    assert all(np.array_equal(r, results[0]) for r in results)


# ---- 2. the choice of keyframes ---------------------------------------------------------

class _Pose:
    """Stand-in for the gtsam.Pose3 that r2g gives; Keyframe below turns it into a Pose2."""

    def __init__(self, x, y, yaw):
        self.x, self.y, self.yaw = x, y, yaw


class _Keyframe:
    def __init__(self, status, time, dr_pose3):
        self.status, self.time = status, time
        self.dr_pose = gtsam.Pose2(dr_pose3.x, dr_pose3.y, dr_pose3.yaw)


def _stamp(ns):
    return types.SimpleNamespace(sec=ns // SEC, nanosec=ns % SEC)


def _odom(ns, x, y, yaw):
    return types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=_stamp(ns)),
        pose=types.SimpleNamespace(pose=_Pose(x, y, yaw), covariance=[0.0] * 36),
        twist=types.SimpleNamespace(twist=types.SimpleNamespace(angular=types.SimpleNamespace(z=0.0))))


def _chooser(no_features=(), mapping_only=False):
    """The node's sonar-side keyframe choice (real source) with stand-ins around it.

    Returns (choose(frame_ns), chosen stamps, the node). Frames whose stamp is in `no_features`
    have no features. is_keyframe is the real one (localization.py), with slam.yaml's thresholds;
    `mapping_only`: the node has no Localization.
    """
    loc = types.SimpleNamespace(keyframe_max_angular_vel=0.0,
                                keyframe_duration=types.SimpleNamespace(nanoseconds=SEC),
                                keyframe_duration_max=None, keyframe_translation=1.0,
                                keyframe_rotation=0.174533)
    is_keyframe = _lift("core/localization.py", "is_keyframe",
                        {"np": np, "Optional": typing.Optional, "Keyframe": object})
    loc.is_keyframe = lambda frame, last: is_keyframe(loc, frame, last)
    chosen = []

    def extract(msg):
        if msg.ns in no_features:
            return np.zeros((0, 2), np.float32)
        return np.ones((5, 2), np.float32)

    node = types.SimpleNamespace(
        localization=None if mapping_only else loc, keyframe_criteria=loc,
        semantic_enable=False, _last_chosen=None, altitude_m=None, floor_drop=None,
        instr={'feat_frames': 0, 'feat_points_sum': 0}, _keyframes_waiting=[],
        _note_sync_offset=lambda *a: None, _sync_line=lambda: "[INSTR] sync",
        _altitude_at=lambda ns: 5.0, feature_extractor=types.SimpleNamespace(extract_features=extract),
        _keyframe_gc=types.SimpleNamespace(trigger=lambda: chosen.append(node._keyframes_waiting[-1][1].ns)),
        get_logger=lambda: types.SimpleNamespace(error=lambda *a: None))
    names = {"Keyframe": _Keyframe, "r2g": lambda p: p, "np": np, "_stamp_to_ns": lambda s: s.sec * SEC + s.nanosec,
             "time": types.SimpleNamespace(monotonic=lambda: 0.0), "Odometry": None}
    cb = _lift("core/slam.py", "slam_callback_integrated", names)
    # the choice is the node's own rule (core/keyframe_source.py OwnRule), the default source
    node.keyframe_source = _keyframe_source.OwnRule(lambda frame, last: is_keyframe(loc, frame, last))
    take = _lift("core/slam.py", "_take_keyframe", names)
    node._take_keyframe = lambda *a: take(node, *a)

    def choose(ns):
        t = ns / SEC
        sonar = types.SimpleNamespace(header=types.SimpleNamespace(stamp=_stamp(ns)), ns=ns)
        cb(node, sonar, _odom(ns, 0.5 * t, 0.1 * np.sin(t), 0.02 * t))   # 0.5 m/s, a slow weave
    return choose, chosen, node


FRAMES = [10 * SEC + k * 55_000_000 for k in range(1200)]           # 18 Hz for 66 s


def test_keyframes_do_not_change_when_frames_between_them_are_missing():
    choose, ref, _ = _chooser()
    for ns in FRAMES:
        choose(ns)
    assert 25 < len(ref) < 40, "about one keyframe per 2 s at 0.5 m/s and 1 m"
    rng = np.random.default_rng(0)
    keyframes = set(ref)
    others = [ns for ns in FRAMES if ns not in keyframes]
    lost = set(rng.choice(others, size=len(others) // 5, replace=False).tolist())
    choose, got, _ = _chooser()
    for ns in FRAMES:
        if ns not in lost:
            choose(ns)
    assert got == ref


def test_mapping_only_mode_chooses_the_same_keyframes():
    """mapping-only mode has no Localization; it took every frame with features as a keyframe
    (rev-spread, 12-09: 18 Hz, about five times the frames it used before)."""
    choose, ref, _ = _chooser()
    for ns in FRAMES:
        choose(ns)
    choose, got, _ = _chooser(mapping_only=True)
    for ns in FRAMES:
        choose(ns)
    assert got == ref


def test_a_frame_without_features_is_not_a_keyframe_and_the_next_one_is_tried():
    choose, ref, _ = _chooser()
    for ns in FRAMES:
        choose(ns)
    choose, got, _ = _chooser(no_features={ref[3]})
    for ns in FRAMES:
        choose(ns)
    nxt = FRAMES[FRAMES.index(ref[3]) + 1]
    assert got[:3] == ref[:3] and got[3] == nxt


def test_choosing_never_reads_the_factor_graph_or_processing_state():
    """The choice must not wait for, or depend on, keyframes still being processed."""
    reach = _reachable(_tree("core/slam.py"), ["_sonar_callback", "_paired"])
    assert "slam_callback_integrated" in reach
    forbidden = {"fg", "loop_closure", "add_sequential_scan_matching", "_process_keyframe",
                 "_process_next_keyframe", "publish_all", "keyframe_altitude"}
    touched = {name: _self_attrs(f) & forbidden for name, f in reach.items()}
    assert not any(touched.values()), touched
    assert "self.fg" not in ast.unparse(_func(_tree("core/localization.py"), "is_keyframe"))


def test_keyframe_processing_runs_in_a_callback_group_of_its_own():
    tree = _tree("core/slam.py")
    init = ast.unparse(_func(tree, "_init_subscribers_and_publishers"))
    assert "self.keyframe_group = MutuallyExclusiveCallbackGroup()" in init
    assert "create_guard_condition(self._process_next_keyframe, callback_group=self.keyframe_group)" in init
    # everything else that touches the graph is serialized with it
    assert "callback_group=self.keyframe_group" in ast.unparse(_func(tree, "_init_semantic"))
    assert "CameraVOInput(self, odom_topic, qos_sub_profile, callback_group=self.keyframe_group)" in init
    process = ast.unparse(_func(tree, "_process_next_keyframe"))
    assert "popleft()" in process and "_process_keyframe(" in process


def test_a_guard_condition_fired_while_keyframes_wait_processes_them_all_in_order():
    """One per call, re-triggered while more wait (triggers during a call coalesce)."""
    done, triggers = [], []
    node = types.SimpleNamespace(
        _keyframes_waiting=collections.deque((f"kf{i}", "msg", "pts", None, 0.0) for i in range(4)),
        _process_keyframe=lambda frame, *a: done.append(frame),
        _keyframe_gc=types.SimpleNamespace(trigger=lambda: triggers.append(1)))
    process = _lift("core/slam.py", "_process_next_keyframe",
                    {"time": types.SimpleNamespace(monotonic=lambda: 0.0)})
    process(node)                       # the executor runs it once per (coalesced) trigger
    while triggers:
        triggers.pop()
        process(node)
    assert done == ["kf0", "kf1", "kf2", "kf3"]


# ---- 3. the altitude at the frame's stamp -----------------------------------------------

def _clock(horizon_ns):
    """The altimeter's StreamClock (None for the code before it, which kept the stamps itself)."""
    clock = getattr(_lignav, "StreamClock", None)
    return clock(horizon_ns, "altimeter") if clock else None


def _altitude_node():
    node = types.SimpleNamespace(_altitude_history=collections.deque(),
                                 _altitude_lock=threading.Lock(), _altitude_clock=_clock(30 * SEC),
                                 _input_gc=types.SimpleNamespace(trigger=lambda: None),
                                 _altitude_seen_ns=None, _altitude_interval_min_ns=None,   # 42d61eb
                                 _nav_inbox=types.SimpleNamespace(newest_ns=None),
                                 nav_pairer=types.SimpleNamespace(horizon_ns=30 * SEC))
    ns = {"np": np, "Range": None, "_stamp_to_ns": lambda s: s}
    callback = _lift("core/slam.py", "_altitude_callback", dict(ns))
    at = _lift("core/slam.py", "_altitude_at", dict(ns))
    feed = lambda t_ns, metres: callback(node, types.SimpleNamespace(  # noqa: E731
        range=metres, header=types.SimpleNamespace(stamp=t_ns)))
    return node, feed, at


def test_a_frame_gets_the_altitude_at_its_stamp_whatever_arrived_since():
    node, feed, at = _altitude_node()
    feed(10 * SEC, 5.0)
    feed(10 * SEC + SEC // 4, 5.1)
    frame = 10 * SEC + SEC * 3 // 10
    assert at(node, frame) == 5.1
    feed(10 * SEC + SEC // 2, 5.2)                       # arrives before the frame is handled
    feed(10 * SEC + SEC * 3 // 4, float("nan"))          # invalid: ignored
    assert at(node, frame) == 5.1
    assert at(node, 9 * SEC) is None                    # nothing at or before it
    assert at(node, 11 * SEC) == 5.2


def test_old_altitude_samples_go_after_the_navigation_history():
    node, feed, at = _altitude_node()
    for k in range(200):                                 # 4 Hz for 50 s
        feed(10 * SEC + k * SEC // 4, 5.0 + 0.001 * k)
    assert node._altitude_history[0][0] >= node._altitude_history[-1][0] - 30 * SEC
    assert len(node._altitude_history) == 121


def test_the_altimeter_jumping_back_in_time_starts_its_history_again():
    """A simulator reset (another run, 3 m higher) without restarting the node: 42d61eb dropped
    every message stamped at or before the newest seen, so the new run's frames got the previous
    run's altitude (rev-spread probe p2 case 5: 546 of 546)."""
    node, feed, at = _altitude_node()
    for k in range(200):                                 # 5 Hz, 10-50 s: more than the history
        feed(10 * SEC + k * SEC // 5, 5.0 + 0.001 * k)
    for k in range(10):                                  # the new run, from 10 s again
        feed(10 * SEC + k * SEC // 5, 8.0 + 0.001 * k)
    assert at(node, 10 * SEC + SEC // 2) == 8.002, "the new run's sample at the stamp"
    assert at(node, 30 * SEC) == 8.009, "nothing of the previous run is left"


def test_keyframe_processing_reads_the_altitude_its_keyframe_carries():
    tree = _tree("core/slam.py")
    reach = _reachable(tree, ["_process_next_keyframe", "semantic_detection_callback"])
    assert "_process_keyframe" in reach and "add_sequential_scan_matching" in reach
    readers = sorted(name for name, f in reach.items() if "altitude_m" in _self_attrs(f))
    assert readers == [], f"keyframe processing reads the live altitude in {readers}"
    process = ast.unparse(_func(tree, "_process_keyframe"))
    assert "frame.altitude" in process and "oculus.altitude_m = frame.altitude" in process
    # the camera loop source scales its image with the same altitude (PR #34 passed the live value)
    cam = [n for n in ast.walk(_func(tree, "_process_keyframe")) if isinstance(n, ast.Call)
           and ast.unparse(n.func) == "self.camera_loop.keyframe"]
    assert [ast.unparse(c.args[2]) for c in cam] == ["frame.altitude"]
    select = ast.unparse(_func(tree, "_take_keyframe"))
    assert "self.altitude_m = self._altitude_at(" in select and "frame.altitude = self.altitude_m" in select


# ---- 4. waiting for the altimeter -------------------------------------------------------

def _lift_if(rel, name, namespace):
    """_lift, or None when the source has no such function (the code before the wait)."""
    return _lift(rel, name, namespace) if any(
        isinstance(n, ast.FunctionDef) and n.name == name for n in ast.walk(_tree(rel))) else None




def _wait_node(horizon_ns=30 * SEC):
    """A node with the real pairing-to-SLAM path: _paired, _release_paired_frames,
    _altitude_settled, _altitude_callback, _altitude_at; the navigation inbox and the altimeter's
    clock are the real ones (core/lignav.py). `node.got` collects
    [(frame stamp, altitude the SLAM callback saw, navigation's data time then)]."""
    node = types.SimpleNamespace(
        _altitude_history=collections.deque(), _altitude_lock=threading.Lock(),
        _altitude_clock=_clock(horizon_ns),
        _altitude_seen_ns=None, _altitude_interval_min_ns=None,      # what 42d61eb kept instead
        _altitude_interval_ns=None, _altitude_lag_max_ns=None,       # what 321b14b kept instead
        _frames_waiting_altitude=collections.deque(),
        altitude_wait_stats={'stalled': 0, 'stall_wait_max_s': 0.0, 'dropped_timeback': 0},
        nav_pairer=types.SimpleNamespace(horizon_ns=horizon_ns),
        _nav_inbox=_lignav.NavInbox(horizon_ns),
        odom_type="lignav", _lignav_to_world_odom=lambda pose, stamp, nav: "ODOM")
    ns = {"np": np, "Range": None, "_stamp_to_ns": lambda s: s}
    for name in ("_altitude_callback", "_altitude_at", "_paired", "_release_paired_frames",
                 "_altitude_settled"):
        f = _lift_if("core/slam.py", name, dict(ns))
        if f is not None:
            setattr(node, name, types.MethodType(f, node))
    # the guard condition the altimeter fires: its callback (_input_arrived) releases in the sonar's
    # group; navigation here reaches the frames directly (_replay), so releasing is all it does
    node._input_gc = types.SimpleNamespace(trigger=lambda: node._release_paired_frames())
    node.got = []
    node.slam_callback_integrated = lambda sonar, odom: node.got.append(
        (sonar.header.stamp, node._altitude_at(sonar.header.stamp), node._nav_inbox.newest_ns))
    return node


def _frame(stamp):
    return types.SimpleNamespace(header=types.SimpleNamespace(stamp=stamp))


def _altimeter(node, stamp, metres):
    node._altitude_callback(types.SimpleNamespace(range=metres, header=types.SimpleNamespace(stamp=stamp)))


def _replay(altitude, arrive_late_ns, end_ns=20 * SEC, horizon_ns=30 * SEC):
    """Navigation 50 Hz, sonar 18 Hz and the altimeter messages `altitude` (stamp_ns, metres; nan =
    an invalid reading) through _wait_node. Navigation and sonar arrive at their stamps (a frame is
    paired once navigation reaches it, as SonarNavPairer does); an altimeter message arrives
    `arrive_late_ns(stamp)` after its stamp, in stamp order. Returns node.got, the node, the frames."""
    node = _wait_node(horizon_ns)
    frames = list(range(10 * SEC + 13_000_000, end_ns, 55_000_000))
    events = [(t, 0, "nav", t) for t in range(10 * SEC, end_ns + horizon_ns + SEC, 20_000_000)]
    events += [(t, 1, "sonar", t) for t in frames]
    arrive, last = {}, -1
    for t, _ in altitude:                                 # one reliable writer: stamp order kept
        last = arrive[t] = max(last, t + arrive_late_ns(t))
    events += [(arrive[t], 2, "alt", (t, m)) for t, m in altitude]
    paired = 0
    for _, _, kind, x in sorted(events):
        if kind == "nav":
            node._nav_inbox.push(x, gtsam.Pose3(), None)
            while paired < len(frames) and frames[paired] <= x:
                node._paired(_frame(frames[paired]), "POSE", "NAV")
                paired += 1
            if hasattr(node, "_release_paired_frames"):   # navigation wakes the release (_input_arrived)
                node._release_paired_frames()
        elif kind == "alt":
            _altimeter(node, *x)
        elif hasattr(node, "_release_paired_frames"):      # the sonar callback releases too
            node._release_paired_frames()
    return node.got, node, frames


def _truth(altitude, stamp):
    """The newest valid sample at or before `stamp` — what a frame gets when every message is in."""
    before = [m for t, m in altitude if t <= stamp and np.isfinite(m)]
    return before[-1] if before else None


# 5 Hz, 10-20 s: the last message (20.0 s) is after the last frame (19.97 s), so the end of the
# recording does not stall the frames before it (42d61eb's interval clause settled them).
ALTITUDE = [(10 * SEC + k * 200_000_000, 5.0 + 0.01 * k) for k in range(51)]
STEP = 20_000_000                                                                 # one navigation sample


def test_a_frame_waits_for_an_altimeter_sample_still_on_its_way():
    """The altimeter arrives 0.5 s after its stamps (a busy node): every frame still gets the sample
    at its stamp, as it would if the samples had come at once."""
    got, _, _ = _replay(ALTITUDE, lambda t: 505_000_000)
    late = [(t, alt) for t, alt, _ in got if t >= 12 * SEC and alt != _truth(ALTITUDE, t)]
    assert not late, f"{len(late)} frames projected with an older altitude sample, first {late[:3]}"
    assert len(got) > 100


def test_an_altimeter_later_than_it_has_ever_been_still_gives_the_sample_at_the_stamp():
    """Usually 5 ms behind, then held back for 1 s (the samples stamped 14-15 s all arrive at
    15.005 s, in order) — later than any lag seen before. 321b14b took that for a stopped altimeter
    and projected frames with older samples (12-09 fx4a-r2 · fx1a-r2: 0.46-2.27 s old)."""
    got, node, _ = _replay(ALTITUDE, lambda t: 15 * SEC + 5_000_000 - t if 14 * SEC <= t <= 15 * SEC else 5_000_000)
    late = [(t, alt) for t, alt, _ in got if t >= 11 * SEC and alt != _truth(ALTITUDE, t)]
    assert not late, f"{len(late)} frames projected with an older altitude sample, first {late[:3]}"
    assert node.altitude_wait_stats['stalled'] == 0


def test_an_invalid_altitude_message_settles_frames_and_they_keep_the_last_valid_value():
    """DVL outage with a driver that keeps sending (no bottom lock: nan) from 15 to 18 s: frames go
    on without waiting and are projected with the last valid altitude."""
    alt = [(t, float("nan") if 15 * SEC < t < 18 * SEC else m) for t, m in ALTITUDE]
    got, node, frames = _replay(alt, lambda t: 5_000_000)
    assert [t for t, _, _ in got] == frames, "every frame goes on, in order"
    wrong = [(t, a) for t, a, _ in got if t >= 11 * SEC and a != _truth(alt, t)]
    assert not wrong, wrong[:3]
    outage = [nav - t for t, _, nav in got if 15 * SEC < t < 18 * SEC]
    assert outage and max(outage) <= 200_000_000 + STEP, \
        "a frame in the outage waited longer than the altimeter's next message"
    assert node.altitude_wait_stats['stalled'] == 0


def test_a_silent_altimeter_holds_frames_until_it_speaks_again_and_none_is_lost():
    """The cost of waiting (tracks/spread.md §4.12): an altimeter that sends nothing from 15 to 18 s
    holds the frames of that gap until it resumes. They then go on, in order, each with the sample
    at its stamp (the last before the gap)."""
    alt = [(t, m) for t, m in ALTITUDE if not 15 * SEC < t < 18 * SEC]
    got, node, frames = _replay(alt, lambda t: 5_000_000)
    assert [t for t, _, _ in got] == frames, "every frame goes on, in order"
    wrong = [(t, a) for t, a, _ in got if t >= 11 * SEC and a != _truth(alt, t)]
    assert not wrong, wrong[:3]
    gap = [(t, nav) for t, _, nav in got if 15 * SEC + 200_000_000 < t < 18 * SEC]
    assert all(nav >= 18 * SEC for _, nav in gap), "a frame in the gap went on before the altimeter resumed"
    assert node.altitude_wait_stats['stalled'] == 0


def test_an_altimeter_silent_for_the_navigation_history_lets_frames_go_with_the_last_sample():
    """Silent from 13 s to the end: a frame goes once navigation is a whole history (here 2 s) past
    the altimeter's last message — not later, not earlier — with the last valid sample."""
    alt = [(t, m) for t, m in ALTITUDE if t <= 13 * SEC]
    got, node, frames = _replay(alt, lambda t: 5_000_000, horizon_ns=2 * SEC)
    assert [t for t, _, _ in got] == frames, "every frame goes on, in order"
    assert all(a == _truth(alt, t) for t, a, _ in got if t >= 11 * SEC)
    held = [(t, nav) for t, _, nav in got if t > 13 * SEC + 200_000_000]
    assert all(nav - 13 * SEC > 2 * SEC for _, nav in held), "a frame went on before the history was silent"
    assert all(nav - max(t, 15 * SEC) <= STEP for t, nav in held), "a frame waited past the history"
    assert node.altitude_wait_stats['stalled'] > 0


def test_frames_at_start_up_wait_for_the_altimeters_first_message():
    """The altimeter's first messages reach the node 0.3 s after their stamps: the first frames
    wait for them, as later frames do (42d61eb let a frame go when no message had come yet, so
    which start-up frames had an altitude depended on thread timing: rev-spread probe p2 case 2)."""
    got, node, frames = _replay(ALTITUDE, lambda t: 300_000_000)
    assert [t for t, _, _ in got] == frames
    wrong = [(t, a) for t, a, _ in got if a != _truth(ALTITUDE, t)]
    assert not wrong, f"{len(wrong)} frames from start-up on without the sample at their stamp, first {wrong[:3]}"
    assert node.altitude_wait_stats['stalled'] == 0


def test_jittered_altimeter_stamps_give_every_frame_the_sample_at_its_stamp_whatever_the_lag():
    """A driver that stamps on receipt (+-30 ms on 200 ms). 42d61eb also let a frame go when the
    newest stamp plus the shortest interval seen so far passed it; that interval kept shrinking
    and is no bound on the next stamp, so the sample depended on the lag (rev-spread p2 case 1, p3)."""
    rng = np.random.default_rng(1)
    alt = [(10 * SEC + k * 200_000_000 + int(rng.uniform(-30e6, 30e6)), round(5.0 + 0.01 * k, 3))
           for k in range(150)]
    lags =np.random.default_rng(2).uniform(5e6, 150e6, size=len(alt)).astype(int)
    lag_of = {t: int(lag) for (t, _), lag in zip(alt, lags)}
    a, _, _ = _replay(alt, lambda t: 5_000_000, end_ns=40 * SEC)
    b, _, _ = _replay(alt, lambda t: lag_of[t], end_ns=40 * SEC)
    assert [x[:2] for x in a] == [x[:2] for x in b], "the altitude depended on the lag"
    wrong = [(t, x) for t, x, _ in b if x != _truth(alt, t)]
    assert not wrong, f"{len(wrong)} frames without the sample at their stamp, first {wrong[:3]}"


def test_without_an_altimeter_frames_wait_for_navigations_history_once_then_go():
    """No altimeter message at all (none configured on that topic, or none yet): the frames wait
    as for a silent one, until navigation is a whole history (here 2 s) past its first sample,
    then go without an altitude; later frames do not wait."""
    got, node, frames = _replay([], lambda t: 0, horizon_ns=2 * SEC)
    assert [t for t, _, _ in got] == frames and all(a is None for _, a, _ in got)
    first_nav = 10 * SEC
    assert all(nav - first_nav > 2 * SEC for _, _, nav in got), "a frame went on before the history was silent"
    late = [(t, nav) for t, _, nav in got if t > first_nav + 2 * SEC + STEP]
    assert late and all(nav - t < STEP for t, nav in late), "a frame waited after the history was silent"
    assert node.altitude_wait_stats['stalled'] == len(frames)


def test_frames_waiting_for_the_altimeter_when_navigation_jumps_back_are_dropped():
    """The same recording played again without restarting the node, horizon 2 s. A frame of the
    first pass waits for the altimeter when navigation jumps back: it is dropped, not projected
    with the second pass's altitude, and the second pass's frames get the second pass's
    altitudes (42d61eb: the frame waited for ever and held every frame behind it)."""
    node = _wait_node(2 * SEC)
    for k in range(250):                                 # first pass: navigation 10-15 s
        node._nav_inbox.push(10 * SEC + k * STEP, gtsam.Pose3(), None)
    for k in range(25):                                  # altimeter 10-14.8 s
        _altimeter(node, 10 * SEC + k * SEC // 5, 5.0)
    node._paired(_frame(14 * SEC + 900_000_000), "POSE", "NAV")         # waits: altimeter at 14.8 s
    assert len(node._frames_waiting_altitude) == 1 and node.got == []
    node._nav_inbox.push(10 * SEC, gtsam.Pose3(), None)                # navigation jumps back
    node._nav_inbox.push(10 * SEC + STEP, gtsam.Pose3(), None)
    _altimeter(node, 10 * SEC, 8.0)                                     # so does the altimeter
    _altimeter(node, 10 * SEC + SEC // 5, 8.0)
    for k in range(2, 16):                                              # the second pass: to 10.3 s
        node._nav_inbox.push(10 * SEC + k * STEP, gtsam.Pose3(), None)
    node._paired(_frame(10 * SEC + 250_000_000), "POSE", "NAV")         # waits: altimeter at 10.2 s
    assert node.altitude_wait_stats['dropped_timeback'] == 1 and node.got == []
    _altimeter(node, 10 * SEC + 2 * SEC // 5, 8.1)
    node._release_paired_frames()
    # (the first message after the jump, 10.0 s, is the stray PoseBuffer's rule ignores)
    assert node.got == [(10 * SEC + 250_000_000, 8.0, 10 * SEC + 15 * STEP)]


def _stream_end(wake):
    """The end of a recording through the node's real sonar callback, pairer (core/lignav.py),
    altimeter wait and, with `wake`, the guard condition the navigation and altimeter readers fire
    (_input_arrived). The sonar arrives at its stamps; navigation 0.3 s and the altimeter 0.5 s
    after theirs, so the last frames wait for both when the sonar stops (19.97 s). Returns the
    stamps that reached the SLAM callback, and the frames."""
    node = _wait_node()
    node.nav_pairer = _lignav.SonarNavPairer(node._paired, max_gap_s=0.5)
    ns = {"_stamp_to_ns": lambda s: s}
    sonar_cb = types.MethodType(_lift("core/slam.py", "_sonar_callback", dict(ns)), node)
    arrived = types.MethodType(_lift_if("core/slam.py", "_input_arrived", dict(ns)) or (lambda self: None), node)
    node._input_gc = types.SimpleNamespace(trigger=arrived if wake else (lambda: None))
    frames = list(range(10 * SEC + 13_000_000, 20 * SEC, 55_000_000))
    events = [(t, 1, "sonar", t) for t in frames]
    events += [(t + 300_000_000, 0, "nav", t) for t in range(10 * SEC, 21 * SEC, STEP)]
    events += [(t + 500_000_000, 2, "alt", (t, m)) for t, m in ALTITUDE]
    for _, _, kind, x in sorted(events):
        if kind == "sonar":
            sonar_cb(_frame(x))
        elif kind == "nav":
            node._nav_inbox.push(x, gtsam.Pose3(), x)
            node._input_gc.trigger()                     # as _nav_callback does
        else:
            _altimeter(node, *x)                         # fires node._input_gc itself
    return [t for t, _, _ in node.got], frames, node


def test_frames_waiting_when_the_sonar_stops_go_once_navigation_and_the_altimeter_reach_them():
    """The last frames of a recording wait for navigation (pairer) and for the altimeter after the
    last sonar frame. Pairing and release ran only in the sonar callback, so nothing set them free:
    which of them went on depended on whether navigation and the altimeter beat the last frame —
    the keyframe 1-CPU fx1c-r1 never processed (12-09, P5‴ r1: 412 against 413). The readers now
    wake the pairing and the release (_input_arrived), and every frame goes on, in order."""
    got, frames, node = _stream_end(wake=True)
    assert got == frames, f"{len(frames) - len(got)} frames left waiting at the end of the stream"
    assert node.nav_pairer.pending == 0 and not node._frames_waiting_altitude
    stuck, _, _ = _stream_end(wake=False)                # the path before: sonar callbacks only
    assert len(stuck) < len(frames)

