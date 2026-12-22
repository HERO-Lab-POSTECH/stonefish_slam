"""SLAM output at the navigation rate (core/nav_rate_output.py, wiring in core/slam.py).

1. The composition is the old per-frame output: at any navigation pose it equals, bit for
   bit, what `Keyframe.update` gave a sonar frame that was not a keyframe. The output
   changes in when and how often it is published, not in what it computes.
2. The shared reference is read whole: a reader racing the writer gets the pose and the
   covariance of one keyframe, never a mix of two.
3. Wiring (AST — slam.py imports rclpy at module top): the navigation reader runs in a
   callback group of its own and is the only publisher of /slam/pose and /slam/odom; it
   reads no estimation state; it hands every sample to the pairing through a queue the
   sonar callback drains (tested across threads); the keyframe path moves the reference;
   main() spins one thread per callback group.
"""
import ast
import importlib.util
import math
import sys
import threading
import time
import types
from pathlib import Path

import numpy as np
import pytest

gtsam = pytest.importorskip("gtsam")


def _by_path(rel, name):
    """A pure core module by file path, as conftest's load_module does: stonefish_slam.core's __init__
    imports rclpy (mapping_2d), which the CI runner does not have."""
    spec = importlib.util.spec_from_file_location(name, str(Path(__file__).resolve().parents[2] / rel))
    mod = sys.modules[name] = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


NavInbox = _by_path('stonefish_slam/core/lignav.py', 'lignav_under_test').NavInbox

PKG = Path(__file__).resolve().parents[1]


@pytest.fixture
def mods(load_factor_graph, load_module):
    """(nav_rate_output, core.types) — conversions/types loaded with the ROS stubs."""
    kt = sys.modules["stonefish_slam.core.types"]
    nro = load_module("stonefish_slam/core/nav_rate_output.py", "stonefish_slam.core.nav_rate_output")
    return nro, kt


def _pose3(rng):
    roll, pitch = rng.uniform(-0.2, 0.2, 2)
    yaw = rng.uniform(-math.pi, math.pi)
    return gtsam.Pose3(gtsam.Rot3.Ypr(yaw, pitch, roll), gtsam.Point3(*rng.normal(scale=20.0, size=3)))


def _xyz_rpy(p):
    r = p.rotation()
    return np.array([p.x(), p.y(), p.z(), r.roll(), r.pitch(), r.yaw()])


def test_composition_is_the_old_non_keyframe_output_bit_for_bit(mods):
    nro, kt = mods
    rng = np.random.default_rng(0)
    for _ in range(200):
        kf = kt.Keyframe(True, None, _pose3(rng))
        kf.update(gtsam.Pose2(*rng.normal(scale=5.0, size=3)))      # optimized != navigation
        nav3 = _pose3(rng)
        frame = kt.Keyframe(False, None, nav3)
        # slam.py before this change, for every frame after the first keyframe:
        frame.update(kf.pose.compose(kf.dr_pose.between(frame.dr_pose)))
        got = nro.compose_output_pose(kf.pose, kf.dr_pose, nav3)
        assert np.array_equal(got.matrix(), frame.pose3.matrix())


def test_without_a_correction_the_output_is_the_navigation(mods):
    nro, _ = mods
    rng = np.random.default_rng(1)
    for _ in range(50):
        kf_nav = gtsam.Pose2(*rng.normal(scale=5.0, size=3))
        nav3 = _pose3(rng)
        got = nro.compose_output_pose(kf_nav, kf_nav, nav3)
        assert np.allclose(_xyz_rpy(got), _xyz_rpy(nav3), atol=1e-9)


def test_at_the_keyframe_stamp_the_output_is_the_optimized_keyframe(mods):
    nro, kt = mods
    rng = np.random.default_rng(2)
    for _ in range(50):
        kf = kt.Keyframe(True, None, _pose3(rng))
        kf.update(gtsam.Pose2(*rng.normal(scale=5.0, size=3)))
        got = nro.compose_output_pose(kf.pose, kf.dr_pose, kf.dr_pose3)
        assert np.allclose(got.matrix(), kf.pose3.matrix(), atol=1e-9)


def test_the_correction_moves_rigidly_with_the_navigation(mods):
    """A body-frame step of the navigation is the same body-frame step of the output."""
    nro, _ = mods
    kf_pose, kf_nav = gtsam.Pose2(10.0, -3.0, 1.2), gtsam.Pose2(9.0, -2.0, 1.0)
    nav0 = gtsam.Pose3(gtsam.Rot3.Ypr(0.7, 0.0, 0.0), gtsam.Point3(4.0, 5.0, 2.0))
    step = gtsam.Pose3(gtsam.Rot3.Ypr(0.1, 0.0, 0.0), gtsam.Point3(0.3, 0.05, 0.0))
    a = nro.compose_output_pose(kf_pose, kf_nav, nav0)
    b = nro.compose_output_pose(kf_pose, kf_nav, nav0.compose(step))
    assert np.allclose(a.between(b).matrix(), step.matrix(), atol=1e-12)


def test_no_output_before_the_first_keyframe_then_the_reference_and_its_covariance(mods):
    nro, _ = mods
    out = nro.NavRateOutput()
    nav3 = gtsam.Pose3(gtsam.Rot3.Ypr(0.2, 0.0, 0.0), gtsam.Point3(1.0, 2.0, 3.0))
    assert out.pose_at(nav3) is None
    cov = [float(i) for i in range(36)]
    kf_pose, kf_nav = gtsam.Pose2(1.0, 2.0, 0.3), gtsam.Pose2(0.5, 1.0, 0.1)
    out.set_reference(kf_pose, kf_nav, cov)
    cov[0] = -1.0                                            # the caller's list is not shared
    pose, got_cov = out.pose_at(nav3)
    assert got_cov == [float(i) for i in range(36)]
    assert np.array_equal(pose.matrix(), nro.compose_output_pose(kf_pose, kf_nav, nav3).matrix())


def test_a_reader_racing_the_writer_gets_one_keyframe_whole(mods):
    nro, _ = mods
    out = nro.NavRateOutput()
    nav3 = gtsam.Pose3(gtsam.Rot3.Ypr(0.3, 0.0, 0.0), gtsam.Point3(5.0, 1.0, 2.0))
    refs = [(gtsam.Pose2(1.0, 2.0, 0.1), gtsam.Pose2(0.0, 0.0, 0.0), [1.0] * 36),
            (gtsam.Pose2(-4.0, 7.0, 2.0), gtsam.Pose2(3.0, -1.0, -1.0), [2.0] * 36)]
    expected = {c[0]: nro.compose_output_pose(p, n, nav3).matrix() for p, n, c in refs}
    out.set_reference(*refs[0])
    stop, started = threading.Event(), threading.Event()

    def writer():
        i = 1
        while not stop.is_set():
            out.set_reference(*refs[i % 2])
            i += 1
            started.set()

    old = sys.getswitchinterval()
    sys.setswitchinterval(1e-6)
    t = threading.Thread(target=writer)
    t.start()
    try:
        assert started.wait(10.0), "the writer thread never ran"
        seen, reads = set(), 0
        deadline = time.monotonic() + 10.0          # a guard against a hang, not a pass criterion
        while (reads < 5000 or len(seen) < 2) and time.monotonic() < deadline:
            pose, cov = out.pose_at(nav3)
            assert len(set(cov)) == 1, "covariance of two keyframes"
            assert np.array_equal(pose.matrix(), expected[cov[0]]), "pose of one keyframe, covariance of another"
            seen.add(cov[0])
            reads += 1
    finally:
        stop.set()
        t.join()
        sys.setswitchinterval(old)
    assert seen == {1.0, 2.0}, "the reader never saw the writer switch — the race was not exercised"


# ---- wiring in slam.py (AST) --------------------------------------------------------

def _slam_tree():
    return ast.parse((PKG / "core" / "slam.py").read_text(encoding="utf-8"))


def _func(tree, name):
    return next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == name)


def _self_attrs(func):
    return {n.attr for n in ast.walk(func) if isinstance(n, ast.Attribute)
            and isinstance(n.value, ast.Name) and n.value.id == "self"}


def _lift(name, namespace):
    """Execute a method of slam.py (its real source) in `namespace`; return it."""
    module = ast.fix_missing_locations(ast.Module(body=[_func(_slam_tree(), name)], type_ignores=[]))
    exec(compile(module, "slam.py", "exec"), namespace)
    return namespace[name]


def test_the_navigation_reader_runs_in_a_callback_group_of_its_own():
    """One KEEP_ALL reader feeds both the output and the pairing; a second reader in the default
    group lost the executor's turns to the sonar (live replay B: overflow 0 -> 82)."""
    func = _func(_slam_tree(), "_init_subscribers_and_publishers")
    sub = next(n for n in ast.walk(func) if isinstance(n, ast.Assign)
               and any(getattr(t, "attr", None) == "odom_sub" for t in n.targets))
    keywords = {k.arg: ast.unparse(k.value) for k in sub.value.keywords}
    assert keywords.get("callback_group") == "navigation_group"
    assert "navigation_group = MutuallyExclusiveCallbackGroup()" in ast.unparse(func)
    assert keywords.get("qos_profile") == "input_qos_profile"
    # the group's only other member is the altimeter (cheap; test_keyframe_choice.py)
    members = [n for n in ast.walk(func) if isinstance(n, ast.keyword) and n.arg == "callback_group"
               and ast.unparse(n.value) == "navigation_group"]
    # With heading_bias.gyro on, the IMU callback shares the group too: a keyframe waits for its IMU samples
    # inside the feed's lock, at most about 7.6 ms per keyframe (900 s recording). Off: not subscribed.
    gyro = [n for i in ast.walk(func) if isinstance(i, ast.If) and ast.unparse(i.test) == "self._gyro is not None"
            for n in ast.walk(i) if isinstance(n, ast.keyword) and n.arg == "callback_group"
            and ast.unparse(n.value) == "navigation_group"]
    assert len(members) - len(gyro) == 2 and len(gyro) == 1 \
        and "self._altitude_callback, input_qos_profile, callback_group=navigation_group" in ast.unparse(func)
    readers = [n for n in ast.walk(func) if isinstance(n, ast.Call)
               and (getattr(n.func, "id", None) == "Subscriber" or getattr(n.func, "attr", None) == "create_subscription")
               and "odom_topic" in [ast.unparse(a) for a in n.args]]
    assert len(readers) == 1, "one reader of the navigation topic in slam.py"


def test_main_spins_one_thread_per_callback_group():
    """The default group (sonar, keyframe choice), navigation (output, altimeter), keyframe processing,
    and the camera loop source's images when it is on."""
    tree = _slam_tree()
    groups = [n for n in ast.walk(tree) if isinstance(n, ast.Call)
              and getattr(n.func, "id", None) == "MutuallyExclusiveCallbackGroup"]
    assert len(groups) == 2, "two groups besides the node's default in slam.py; main() counts on them"
    # the camera loop source's subscriptions (its images; with method stereo also the right image and the
    # IMU) share one group of their own: a fourth thread when it is on, or its images wait for the turns of
    # the other three (core/camera_loop_input.py)
    cam = ast.parse((PKG / "core" / "camera_loop_input.py").read_text(encoding="utf-8"))
    made = [n for n in ast.walk(cam) if isinstance(n, ast.Call)
            and ast.unparse(n.func) == "MutuallyExclusiveCallbackGroup"]
    used = [ast.unparse(k.value) for k in ast.walk(cam) if isinstance(k, ast.keyword) and k.arg == "callback_group"]
    assert len(made) == 1 and used and set(used) == {"group"}
    calls = [n for n in ast.walk(_func(tree, "main")) if isinstance(n, ast.Call)]
    assert any(ast.unparse(c) == "MultiThreadedExecutor(num_threads=3 if node.camera_loop is None else 4)"
               for c in calls)
    assert not any(ast.unparse(c.func) == "rclpy.spin" for c in calls)
    assert any(ast.unparse(c.func) == "executor.shutdown" for c in calls), \
        "shutdown must wait for a keyframe still being processed before the node is destroyed"


def test_slam_pose_and_odom_are_published_only_from_the_navigation_path():
    tree = _slam_tree()
    publishers = {f.name for f in ast.walk(tree) if isinstance(f, ast.FunctionDef)
                  for n in ast.walk(f) if isinstance(n, ast.Call)
                  and getattr(n.func, "attr", None) == "publish"
                  and isinstance(n.func.value, ast.Attribute) and n.func.value.attr in ("pose_pub", "odom_pub")}
    assert publishers == {"publish_pose"}
    callers = {f.name for f in ast.walk(tree) if isinstance(f, ast.FunctionDef)
               for n in ast.walk(f) if isinstance(n, ast.Call)
               and getattr(n.func, "attr", None) == "publish_pose"}
    assert callers == {"_publish_nav_rate_pose"}


def test_the_navigation_path_reads_no_estimation_state():
    """It runs while a keyframe is processed: only the locked reference and the fixed anchor."""
    tree = _slam_tree()
    assert _self_attrs(_func(tree, "_nav_callback")) <= {"odom_type", "_nav_inbox", "_input_gc",
                                                         "_publish_nav_rate_pose"}
    assert _self_attrs(_func(tree, "_publish_nav_rate_pose")) <= {
        "odom_type", "lignav_anchor", "nav_output", "publish_pose"}
    assert _self_attrs(_func(tree, "publish_pose")) <= {"pose_pub", "odom_pub", "rov_id"}


def test_the_keyframe_path_moves_the_reference_after_every_processed_frame():
    tree = _slam_tree()
    assert "_set_output_reference" in {getattr(n.func, "attr", None) for n in ast.walk(_func(tree, "publish_all"))
                                       if isinstance(n, ast.Call)}
    ref = ast.unparse(_func(tree, "_set_output_reference"))
    assert "self.nav_output.set_reference(kf.pose, kf.dr_pose," in ref


def _nav_msg(**fields):
    return types.SimpleNamespace(header=types.SimpleNamespace(stamp="STAMP"), **fields)


def test_navigation_callback_publishes_the_composed_pose_at_the_navigation_stamp(mods):
    nro, _ = mods
    out = nro.NavRateOutput()
    published = []
    node = types.SimpleNamespace(odom_type="odometry", nav_output=out,
                                 publish_pose=lambda *a: published.append(a))
    nav3 = gtsam.Pose3(gtsam.Rot3.Ypr(0.4, 0.01, -0.02), gtsam.Point3(3.0, 4.0, 5.0))
    msg = _nav_msg(pose=types.SimpleNamespace(pose="POSE_MSG"), twist=types.SimpleNamespace(twist="TWIST"))
    callback = _lift("_publish_nav_rate_pose", {"Twist": None})
    callback(node, msg, nav3)
    assert published == [], "nothing before the first keyframe"
    kf_pose, kf_nav = gtsam.Pose2(1.0, 1.0, 0.5), gtsam.Pose2(0.0, 0.0, 0.2)
    out.set_reference(kf_pose, kf_nav, [0.5] * 36)
    callback(node, msg, nav3)
    (stamp, pose, cov, twist), = published
    assert (stamp, cov, twist) == ("STAMP", [0.5] * 36, "TWIST")
    assert np.array_equal(pose.matrix(), nro.compose_output_pose(kf_pose, kf_nav, nav3).matrix())


def test_lignav_output_waits_for_the_anchor_and_composes_in_the_anchored_frame(mods):
    nro, _ = mods
    out = nro.NavRateOutput()
    kf_pose, kf_nav = gtsam.Pose2(1.0, 1.0, 0.5), gtsam.Pose2(0.0, 0.0, 0.2)
    out.set_reference(kf_pose, kf_nav, [0.0] * 36)
    published = []
    anchor = types.SimpleNamespace(T0=None)
    node = types.SimpleNamespace(odom_type="lignav", lignav_anchor=anchor, nav_output=out,
                                 publish_pose=lambda *a: published.append(a))
    local = gtsam.Pose3(gtsam.Rot3.Ypr(0.1, 0.0, 0.0), gtsam.Point3(2.0, 0.0, 1.0))

    class Twist:
        def __init__(self):
            self.linear = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)

    msg = _nav_msg(velocity_vehicle=types.SimpleNamespace(vx=0.4, vy=-0.1, vz=0.02))
    callback = _lift("_publish_nav_rate_pose", {"Twist": Twist})
    callback(node, msg, local)
    assert published == [], "anchor asked for but not fixed yet: the keyframe path has not used a frame either"
    anchor.T0 = gtsam.Pose3(gtsam.Rot3.Ypr(1.0, 0.0, 0.0), gtsam.Point3(-5.0, 3.0, 0.0))
    callback(node, msg, local)
    (_, pose, _, twist), = published
    want = nro.compose_output_pose(kf_pose, kf_nav, anchor.T0.compose(local))
    assert np.array_equal(pose.matrix(), want.matrix())
    assert (twist.linear.x, twist.linear.y, twist.linear.z) == (0.4, -0.1, 0.02)

    published.clear()
    node.lignav_anchor = None                                         # anchor off: the LIGnav frame as it is
    callback(node, msg, local)
    (_, pose, _, _), = published
    assert np.array_equal(pose.matrix(), nro.compose_output_pose(kf_pose, kf_nav, local).matrix())


def test_navigation_queued_from_another_thread_reaches_the_pairer_once_and_in_order():
    """The navigation group appends, the sonar callback drains: nothing lost, doubled or reordered."""
    nav_cb = _lift("_nav_callback", {"_stamp_to_ns": lambda s: s, "lignav_local_pose3": None, "r2g": lambda p: p})
    sonar_cb = _lift("_sonar_callback", {"_stamp_to_ns": lambda s: s})
    got = []
    node = types.SimpleNamespace(
        odom_type="odometry", _nav_inbox=NavInbox(10 ** 18), _publish_nav_rate_pose=lambda *a: None,
        _input_gc=types.SimpleNamespace(trigger=lambda: None),
        nav_pairer=types.SimpleNamespace(add_nav=lambda stamp, pose, msg: got.append(stamp), add_sonar=lambda *a: None),
        _release_paired_frames=lambda: None)
    n = 20000
    consuming = threading.Event()

    def producer():
        consuming.wait(10.0)
        for i in range(n):
            nav_cb(node, types.SimpleNamespace(header=types.SimpleNamespace(stamp=i), pose=types.SimpleNamespace(pose=i)))

    frame = types.SimpleNamespace(header=types.SimpleNamespace(stamp=-1))
    old = sys.getswitchinterval()
    sys.setswitchinterval(1e-6)
    t = threading.Thread(target=producer)
    t.start()
    try:
        drains = 0
        while t.is_alive():
            sonar_cb(node, frame)
            drains += 1
            consuming.set()
    finally:
        t.join()
        sys.setswitchinterval(old)
    sonar_cb(node, frame)
    assert got == list(range(n))
    assert drains > 1, "the consumer never ran while the producer did"
