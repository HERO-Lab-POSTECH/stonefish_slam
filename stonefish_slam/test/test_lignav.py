"""LIGnav (dead reckoning) → pose, and the pairing with sonar: what /lig_nav goes through.

`odom_type: lignav` feeds every SLAM frame through `core/lignav.py`, and the v2.7
bags that exercise it are not on the build machine — this file is the only
check the conversion gets. Two contracts:

1. the Euler → quaternion formula is the ZYX rotation gtsam calls ``Ypr``
   (a sign or order slip here silently rotates the whole trajectory);
2. the privileged ground-truth anchor (opt-in) pins the first pose to ground
   truth **interpolated at the LIGnav stamp** — not whichever ground truth arrived
   last — and leaves relative motion untouched.

test_lignav_gt_anchor_off.py pins that the anchor is off by default.

SonarNavPairer (the end of this file) gives each sonar frame the navigation pose
at the sonar's own stamp, whichever stream arrives first.

core/lignav.py imports gtsam and numpy only, so it path-loads with load_module.
"""
import types

import numpy as np
import pytest

gtsam = pytest.importorskip("gtsam")

REL = "stonefish_slam/core/lignav.py"


@pytest.fixture
def lignav(load_module):
    return load_module(REL, "lignav_under_test")


def _msg(x, y, z, roll, pitch, yaw):
    """Duck-typed nav_interfaces/LIGnav (the fields lignav_local_pose3 reads)."""
    return types.SimpleNamespace(
        position=types.SimpleNamespace(x=x, y=y, z=z),
        attitude=types.SimpleNamespace(roll=roll, pitch=pitch, yaw=yaw))


@pytest.mark.parametrize("roll,pitch,yaw", [
    (0.0, 0.0, 0.0), (0.1, -0.2, 0.7), (-0.3, 0.25, -2.9), (0.0, 0.0, np.pi / 2),
])
def test_quaternion_is_the_zyx_rotation(lignav, roll, pitch, yaw):
    w, x, y, z = lignav.euler_to_quaternion(roll, pitch, yaw)
    assert np.allclose(
        gtsam.Rot3.Quaternion(w, x, y, z).matrix(),
        gtsam.Rot3.Ypr(yaw, pitch, roll).matrix(), atol=1e-12)


def test_local_pose_reads_position_and_attitude(lignav):
    pose = lignav.lignav_local_pose3(_msg(1.0, -2.0, 3.5, 0.1, -0.2, 0.7))
    assert np.allclose(pose.translation(), [1.0, -2.0, 3.5])
    assert np.allclose(pose.rotation().matrix(), gtsam.Rot3.Ypr(0.7, -0.2, 0.1).matrix(), atol=1e-12)


SEC = 1_000_000_000
# Two ground-truth samples 0.2 s apart; the vehicle moves 2 m and turns 0.4 rad between them.
GT_A = gtsam.Pose3(gtsam.Rot3.Ypr(1.0, 0.0, 0.0), gtsam.Point3(100.0, -40.0, 12.0))
GT_B = gtsam.Pose3(gtsam.Rot3.Ypr(1.4, 0.0, 0.0), gtsam.Point3(102.0, -40.0, 12.0))
T_A, T_B = 50 * SEC, 50 * SEC + SEC // 5


def _anchor_with_ab(lignav):
    anchor = lignav.LIGnavAnchor()
    anchor.add_ground_truth(T_A, GT_A)
    anchor.add_ground_truth(T_B, GT_B)
    return anchor


def test_no_world_pose_without_ground_truth_around_the_stamp(lignav):
    local = lignav.lignav_local_pose3(_msg(0, 0, 0, 0, 0, 0))
    anchor = lignav.LIGnavAnchor()
    assert anchor.to_world(local, T_A) is None, "no ground truth at all"
    anchor = _anchor_with_ab(lignav)
    assert anchor.to_world(local, T_B + SEC // 10) is None, "stamp newer than any ground truth"
    assert anchor.to_world(local, T_A - SEC // 10) is None, "stamp older than any ground truth"
    assert anchor.T0 is None


def test_anchor_uses_ground_truth_interpolated_at_a_non_identical_stamp(lignav):
    """LIGnav stamp 50 ms after GT_A: the anchor must use GT at that stamp, not A or B."""
    anchor = _anchor_with_ab(lignav)
    l0 = lignav.lignav_local_pose3(_msg(0.3, 0.1, 0.0, 0.01, 0.02, 0.4))
    w0 = anchor.to_world(l0, T_A + SEC // 20)          # alpha = 0.25

    expected = gtsam.Pose3(GT_A.rotation().slerp(0.25, GT_B.rotation()),
                           gtsam.Point3(100.5, -40.0, 12.0))
    assert w0.equals(expected, 1e-9)
    assert not w0.equals(GT_B, 1e-3), "anchored on the latest ground truth, not the stamp"
    r = anchor.residual
    assert r['dt_prev_s'] == pytest.approx(0.05) and r['dt_next_s'] == pytest.approx(0.15)
    assert r['nearest_trans_m'] == pytest.approx(0.5, abs=1e-9)   # 0.25 x 2 m from A
    assert r['latest_trans_m'] == pytest.approx(1.5, abs=1e-9)    # 0.75 x 2 m from B
    assert r['latest_rot_deg'] == pytest.approx(np.degrees(0.3), abs=1e-6)


def test_anchor_keeps_relative_motion_and_is_fixed_after_first_use(lignav):
    anchor = _anchor_with_ab(lignav)
    l0 = lignav.lignav_local_pose3(_msg(0.3, 0.1, 0.0, 0.01, 0.02, 0.4))
    l1 = lignav.lignav_local_pose3(_msg(2.3, 1.4, 0.5, 0.0, 0.03, 0.9))
    w0 = anchor.to_world(l0, T_A + SEC // 20)
    anchor.add_ground_truth(T_B + SEC, gtsam.Pose3(gtsam.Rot3.Ypr(-1.0, 0, 0), gtsam.Point3(-9, 9, 0)))
    w1 = anchor.to_world(l1, T_B + SEC // 2)
    assert w0.between(w1).equals(l0.between(l1), 1e-9), "relative DR motion must be preserved"
    assert anchor.to_world(l0, T_B).equals(w0, 1e-12), \
        "later ground truth must not move an anchor that is already set"


def test_ground_truth_buffer_drops_old_and_out_of_order_samples(lignav):
    anchor = lignav.LIGnavAnchor(buffer_s=1.0)
    for k in range(30):                                   # 3 s of 10 Hz ground truth
        anchor.add_ground_truth(k * SEC // 10, GT_A)
    anchor.add_ground_truth(SEC, GT_B)                    # out of order: ignored
    assert anchor.ground_truth_at(SEC // 2) is None, "older than the 1 s buffer"
    assert anchor.ground_truth_at(25 * SEC // 10)[0].equals(GT_A, 1e-12)


# ---- SonarNavPairer: the pose at the sonar's own stamp -------------------------------

V, W = 0.6, 0.2        # m/s along x, rad/s of yaw: one axis, so slerp is exact


def _nav_pose(t_s):
    """The vehicle's true pose at time t_s (constant velocity, constant yaw rate)."""
    return gtsam.Pose3(gtsam.Rot3.Ypr(W * t_s, 0.0, 0.0), gtsam.Point3(V * t_s, 0.5 * t_s, -3.0))


def _run(lignav, arrivals, max_gap_s=0.05, buffer_s=30.0):
    """Feed ('nav' | 'sonar', stamp_ns) events in arrival order; return (emitted, pairer).

    `emitted` holds (sonar stamp, pose at that stamp, payload of the nearer nav sample).
    """
    emitted = []
    pairer = lignav.SonarNavPairer(
        lambda sonar, pose, payload: emitted.append((sonar, pose, payload)),
        max_gap_s=max_gap_s, buffer_s=buffer_s)
    for kind, stamp in arrivals:
        if kind == 'nav':
            pairer.add_nav(stamp, _nav_pose(stamp * 1e-9), payload=stamp)
        else:
            pairer.add_sonar(stamp, stamp)
    return emitted, pairer


def test_time_jumping_back_clears_the_buffer_instead_of_dropping_what_follows(lignav):
    import logging
    records = []
    handler = logging.Handler()
    handler.emit = records.append
    logging.getLogger("lignav").addHandler(handler)
    buf = lignav.PoseBuffer()
    for k in range(5):
        buf.add(100 * SEC + k * SEC // 10, _nav_pose(100.0 + 0.1 * k))
    assert buf.add(100 * SEC + SEC // 5, _nav_pose(100.2)) is False, "late message inside the span"
    assert buf.add(100 * SEC + 4 * SEC // 10, _nav_pose(100.4)) is False, "repeated newest stamp"
    try:
        assert buf.add(10 * SEC, _nav_pose(10.0)) is False, "one stray old stamp is only ignored"
        assert buf.span()[0] == 100 * SEC
        assert buf.add(10 * SEC + SEC // 10, _nav_pose(10.1)) is True, "a second one in a row: time jumped"
    finally:
        logging.getLogger("lignav").removeHandler(handler)
    assert buf.span() == (10 * SEC + SEC // 10, 10 * SEC + SEC // 10)
    assert sum("time jumped back" in r.getMessage() for r in records) == 1
    assert buf.add(10 * SEC + SEC * 2 // 10, _nav_pose(10.2)) is True
    assert buf.at(10 * SEC + SEC * 15 // 100).__class__ is tuple, "interpolates in the new timeline"


def test_age_of_the_pose_is_the_distance_to_the_farther_sample(lignav):
    seen = []
    pairer = lignav.SonarNavPairer(lambda s, p, n: seen.append(pairer.stats['age_last_s']),
                                   max_gap_s=0.05)
    for t in (10 * SEC, 10 * SEC + SEC // 100):
        pairer.add_nav(t, _nav_pose(t * 1e-9))
    pairer.add_sonar(10 * SEC + SEC * 3 // 1000, 1)              # 3 ms after the first, 7 ms before the second
    assert seen == [pytest.approx(0.007)]
    pairer.add_nav(10 * SEC + SEC * 2 // 10, _nav_pose(10.2))    # a 0.19 s hole after the 10.01 s sample
    pairer.add_sonar(10 * SEC + SEC * 4 // 100, 2)               # 0.03 s from the nearer sample: held
    assert pairer.stats['held'] == 1 and seen[1] == pytest.approx(0.03)


def test_pose_buffer_interpolates_translation_linearly_and_rotation_by_slerp(lignav):
    buf = lignav.PoseBuffer()
    buf.add(10 * SEC, _nav_pose(10.0))
    buf.add(10 * SEC + SEC // 10, _nav_pose(10.1))
    pose, before, after, alpha = buf.at(10 * SEC + SEC // 40)          # a quarter of the way
    assert alpha == pytest.approx(0.25)
    assert pose.equals(_nav_pose(10.025), 1e-9)
    assert (before[0], after[0]) == (10 * SEC, 10 * SEC + SEC // 10)
    assert buf.at(9 * SEC) is None and buf.at(11 * SEC) is None, "no extrapolation"
    assert buf.add(10 * SEC, _nav_pose(10.0)) is False, "repeated stamp"


@pytest.mark.parametrize("nav_first", [True, False])
def test_each_frame_gets_the_exact_pose_at_its_own_stamp(lignav, nav_first):
    """100 Hz navigation, 9 Hz sonar off the navigation grid — either stream may arrive first.

    The greedy synchronizer hands back the first sample inside the slop (up to the
    slop away); interpolation is exact for constant velocity.
    """
    nav = [int((20.0 + 0.01 * i) * 1e9) for i in range(300)]                 # 3 s
    sonar = [int((20.0 + 0.0037 + k / 9.0) * 1e9) for k in range(20)]
    lead_nav, lead_sonar = (0.0, 0.7) if nav_first else (0.7, 0.0)           # arrival delay, s
    events = ([(t * 1e-9 + lead_nav, 'nav', t) for t in nav]
              + [(t * 1e-9 + lead_sonar, 'sonar', t) for t in sonar])
    emitted, pairer = _run(lignav, [(kind, stamp) for _, kind, stamp in sorted(events)])

    assert [e[0] for e in emitted] == sonar, "every frame, in order"
    for sonar_stamp, pose, _ in emitted:
        assert pose.equals(_nav_pose(sonar_stamp * 1e-9), 1e-9)
    off_grid = [min(((s - nav[0]) * 1e-9) % 0.01, 0.01 - ((s - nav[0]) * 1e-9) % 0.01) for s in sonar]
    assert max(off_grid) * V > 1e-3, "the nearest sample alone would already be exact enough"
    assert pairer.stats['emitted'] == len(sonar) and pairer.pending == 0
    assert pairer.stats['gap_max_s'] == pytest.approx(0.01)
    assert pairer.stats['nearest_abs_max_s'] <= 0.005 + 1e-9


def test_a_frame_waits_until_navigation_reaches_its_stamp(lignav):
    emitted, pairer = _run(lignav, [
        ('nav', 10 * SEC), ('nav', 10 * SEC + SEC // 100), ('sonar', 10 * SEC + SEC // 50)])
    assert emitted == [] and pairer.pending == 1, "navigation stops before the sonar stamp"
    pairer.add_nav(10 * SEC + SEC * 3 // 100, _nav_pose(10.03), payload=0)
    assert len(emitted) == 1 and pairer.pending == 0
    assert emitted[0][1].equals(_nav_pose(10.02), 1e-9)


def test_payload_is_the_nearer_sample(lignav):
    emitted, _ = _run(lignav, [
        ('nav', 10 * SEC), ('nav', 10 * SEC + SEC // 100),
        ('sonar', 10 * SEC + SEC // 400), ('sonar', 10 * SEC + SEC * 3 // 400)])
    assert [e[2] for e in emitted] == [10 * SEC, 10 * SEC + SEC // 100]


def test_frames_older_than_the_navigation_history_are_dropped_and_counted(lignav):
    emitted, pairer = _run(lignav, [
        ('nav', 10 * SEC), ('nav', 10 * SEC + SEC // 100), ('sonar', 9 * SEC)])
    assert emitted == [] and pairer.stats['dropped_old'] == 1 and pairer.pending == 0


def test_a_dropout_holds_the_nearer_sample_when_it_is_close_enough(lignav):
    """Samples 0.06 s apart (max_gap 0.05): no interpolation across, the nearer sample is held."""
    emitted, pairer = _run(lignav, [
        ('nav', 10 * SEC), ('nav', 10 * SEC + SEC * 6 // 100), ('sonar', 10 * SEC + SEC * 2 // 100),
        ('sonar', 10 * SEC + SEC * 5 // 100)])
    assert [e[0] for e in emitted] == [10 * SEC + SEC * 2 // 100, 10 * SEC + SEC * 5 // 100]
    assert emitted[0][1].equals(_nav_pose(10.0), 1e-9), "held the earlier sample"
    assert emitted[1][1].equals(_nav_pose(10.06), 1e-9), "held the later sample"
    assert pairer.stats['held'] == 2 and pairer.stats['dropped_gap'] == 0


def test_no_interpolation_across_a_navigation_dropout(lignav):
    """Samples 0.2 s apart (max_gap 0.05): a frame between them is dropped, not invented."""
    emitted, pairer = _run(lignav, [
        ('nav', 10 * SEC), ('nav', 10 * SEC + SEC // 5), ('sonar', 10 * SEC + SEC // 10),
        ('nav', 10 * SEC + SEC // 5 + SEC // 100), ('sonar', 10 * SEC + SEC // 5 + SEC // 200)])
    assert [e[0] for e in emitted] == [10 * SEC + SEC // 5 + SEC // 200]
    assert pairer.stats['dropped_gap'] == 1 and pairer.stats['gap_max_s'] == pytest.approx(0.01)


def test_one_frame_per_call_so_the_executor_can_read_navigation(lignav):
    """A backlog is drained one frame per navigation sample, never in one call.

    `emit` was the SLAM step; running it for every waiting frame inside one callback
    kept the node from reading the 100 Hz navigation and overflowed its queue.
    """
    frames = [10 * SEC + SEC // 2 + k * SEC // 10 for k in range(5)]
    emitted, pairer = _run(lignav, [('nav', 10 * SEC), ('nav', 10 * SEC + SEC // 100)]
                           + [('sonar', t) for t in frames])
    for i in range(2, 102):                                  # navigation catches up with all five frames
        before = len(emitted)
        pairer.add_nav(10 * SEC + i * SEC // 100, _nav_pose(10.0 + 0.01 * i))
        assert len(emitted) - before <= 1
    assert [e[0] for e in emitted] == frames


def test_frames_wait_for_navigation_by_stamp_not_by_count(lignav):
    """However many frames wait, none is dropped while navigation is within its history.

    A count bound (the old max_pending, 20 in slam.yaml) dropped frames according to when the
    navigation thread handed its samples over: 66-74 frames a live replay, a different set each run
    (tracks/spread.md). 25 frames at 18 Hz wait here while navigation is 1.4 s behind.
    """
    frames = [10 * SEC + SEC // 2 + k * 55_000_000 for k in range(25)]          # 10.5 … 11.82 s
    arrivals = [('nav', 10 * SEC), ('nav', 10 * SEC + SEC // 100)] + [('sonar', t) for t in frames]
    emitted, pairer = _run(lignav, arrivals)
    assert pairer.pending == 25 and pairer.stats['dropped_overflow'] == 0
    for i in range(2, 201):                                                     # navigation catches up
        pairer.add_nav(10 * SEC + i * SEC // 100, _nav_pose(10.0 + 0.01 * i))
    assert [e[0] for e in emitted] == frames


def test_a_frame_is_given_up_once_newer_frames_span_the_navigation_history(lignav):
    frames = [10 * SEC + SEC // 2 + k * SEC // 10 for k in range(5)]            # 10.5 … 10.9 s
    late = 12 * SEC                                                             # 1.5 s after the first
    arrivals = [('nav', 10 * SEC), ('nav', 10 * SEC + SEC // 100)] + [('sonar', t) for t in frames + [late]]
    emitted, pairer = _run(lignav, arrivals, buffer_s=1.25)
    assert pairer.stats['dropped_overflow'] == 3 and pairer.pending == 3       # 10.5, 10.6, 10.7 < 12 - 1.25
    for i in range(2, 201):
        pairer.add_nav(10 * SEC + i * SEC // 100, _nav_pose(10.0 + 0.01 * i))
    assert [e[0] for e in emitted] == frames[3:] + [late]


def test_pose_at_holds_off_navigation_added_from_another_thread(lignav):
    """The camera loop source calls SonarNavPairer.pose_at from keyframe processing, which has a thread of its
    own since tracks/spread.md, while the sonar thread adds navigation (and drops the oldest samples). A sample
    added in the middle of a read would move the history under it; pose_at holds the writer off until done."""
    import threading
    pr = lignav.SonarNavPairer(lambda *a: None, max_gap_s=1.0, buffer_s=0.05)
    for i in range(5):
        pr.add_nav(i * 10_000_000, gtsam.Pose3(gtsam.Rot3(), gtsam.Point3(i * 0.01, 0.0, 0.0)))
    inner, writers, done_inside = pr._poses.at, [], []

    def at(stamp_ns):                      # the read, with the sonar thread adding a sample in its middle
        w = threading.Thread(target=pr.add_nav,
                             args=(50_000_000, gtsam.Pose3(gtsam.Rot3(), gtsam.Point3(0.05, 0.0, 0.0))))
        w.start()
        w.join(timeout=0.2)
        done_inside.append(not w.is_alive())
        writers.append(w)
        return inner(stamp_ns)

    pr._poses.at = at
    p = pr.pose_at(25_000_000)
    for w in writers:
        w.join()
    assert done_inside == [False], "navigation was added while pose_at was reading the history"
    assert p is not None and abs(p.x() - 0.025) < 1e-12
    assert pr._poses.span()[1] == 50_000_000, "the held-off sample went in afterwards"


def _pass(pairer, start_s, seconds, tag):
    """One pass of a recording: navigation 50 Hz, sonar every third sample (16.7 Hz), 5 ms after it."""
    for k in range(int(seconds * 50)):
        t = start_s * SEC + k * 20_000_000
        pairer.add_nav(t, _nav_pose(t * 1e-9), payload=t)
        if k % 3 == 0:
            pairer.add_sonar(t + 5_000_000, (tag, t + 5_000_000))


def _played_twice(lignav, navigation_first):
    """The same recording played again without restarting the node (rev-spread probe p1). The
    first pass ends with two frames newer than every navigation sample, waiting."""
    emitted = []
    pairer = lignav.SonarNavPairer(lambda sonar, pose, payload: emitted.append(sonar), max_gap_s=0.5)
    _pass(pairer, 100, 60, 'first')
    pairer.add_sonar(160 * SEC + 10_000_000, ('first', 'tail'))
    pairer.add_sonar(160 * SEC + 40_000_000, ('first', 'tail2'))
    assert pairer.pending == 2
    first = len(emitted)
    if navigation_first:                           # two samples: PoseBuffer tells the jump
        pairer.add_nav(100 * SEC, _nav_pose(100.0), payload=0)
        pairer.add_nav(100 * SEC + 20_000_000, _nav_pose(100.02), payload=0)
    _pass(pairer, 100, 60, 'second')
    return emitted[first:], pairer


def test_frames_waiting_when_navigation_time_jumps_back_are_dropped_and_the_new_pass_is_paired(lignav):
    """Navigation jumps back first, while the first pass's last frames wait. 42d61eb kept them at
    the head of the queue, compared only with the newest frame they were never dropped, and
    nothing of the second pass came out (0 of 1000; the queue grew without bound)."""
    second, pairer = _played_twice(lignav, navigation_first=True)
    assert pairer.stats['dropped_timeback'] == 2 and pairer.stats['dropped_overflow'] == 0
    # the first frame (100.005 s) lies before navigation's second sample: PoseBuffer ignores the
    # first sample behind its history, so no navigation brackets it (dropped_old)
    assert [e[0] for e in second] == ['second'] * 999, "the second pass is paired, in order"
    assert pairer.stats['dropped_old'] == 1


def test_a_new_pass_whose_sonar_jumps_back_first_drops_the_waiting_frames_too(lignav):
    """The sonar jumps back first: its first frame is more than the history away from the waiting
    ones (stamps alone, in either direction) and drops them."""
    second, pairer = _played_twice(lignav, navigation_first=False)
    assert pairer.stats['dropped_overflow'] == 2 and pairer.stats['dropped_timeback'] == 0
    assert [e[0] for e in second] == ['second'] * 999 and pairer.stats['dropped_old'] == 1


def test_a_frame_stamped_far_in_the_future_does_not_hold_the_frames_behind_it(lignav):
    """One frame stamped an hour ahead (rev-spread probe p4) waited at the head for navigation that
    would come in an hour, and every frame behind it with it: 100 of 1001 emitted. It is dropped
    once a frame more than the navigation history away from it comes."""
    emitted = []
    pairer = lignav.SonarNavPairer(lambda sonar, pose, payload: emitted.append(sonar), max_gap_s=0.5)
    for k in range(3000):
        t = 100 * SEC + k * 20_000_000
        pairer.add_nav(t, _nav_pose(t * 1e-9), payload=t)
        if k % 3 == 0:
            if k == 300:
                pairer.add_sonar(t + 3600 * SEC, 'bad')
            pairer.add_sonar(t + 5_000_000, k)
    assert 'bad' not in emitted and len(emitted) >= 998
    assert pairer.pending <= 1


def test_the_stream_clock_tells_time_going_back_as_the_pose_buffer_does(lignav):
    clock = lignav.StreamClock(30 * SEC, 'test')
    assert clock.advance(100 * SEC) == 'new' and clock.first_ns == 100 * SEC
    for k in range(1, 400):
        assert clock.advance(100 * SEC + k * SEC // 10) == 'new'
    newest = clock.newest_ns
    assert clock.advance(newest) == 'late', "a repeat"
    assert clock.advance(newest - 5 * SEC) == 'late', "a late message within the history"
    assert clock.advance(newest - 4 * SEC) == 'late', "late messages in a row within the history"
    assert clock.advance(10 * SEC) == 'late', "one stray stamp behind the whole history"
    assert clock.newest_ns == newest
    assert clock.advance(10 * SEC + SEC // 10) == 'back', "a second one in a row, newer: time went back"
    assert clock.newest_ns == clock.first_ns == 10 * SEC + SEC // 10
    assert clock.advance(10 * SEC + SEC // 5) == 'new'


def test_a_short_history_tells_a_jump_back_from_its_first_stamp(lignav):
    """While less than the history has come, the whole history starts at the first stamp."""
    clock = lignav.StreamClock(30 * SEC, 'test')
    for k in range(50):                                        # 5 s of stamps from 100 s
        clock.advance(100 * SEC + k * SEC // 10)
    assert clock.advance(99 * SEC) == 'late' and clock.advance(99 * SEC + 1) == 'back'


def test_an_unstamped_source_is_warned_about_once(lignav):
    import logging
    records = []
    handler = logging.Handler()
    handler.emit = records.append
    logging.getLogger("lignav").addHandler(handler)
    try:
        clock = lignav.StreamClock(30 * SEC, 'altimeter')
        assert [clock.advance(0) for _ in range(5)] == ['new'] + ['late'] * 4
    finally:
        logging.getLogger("lignav").removeHandler(handler)
    assert sum("stamped 0" in r.getMessage() for r in records) == 1
