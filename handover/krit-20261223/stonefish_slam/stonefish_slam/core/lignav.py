"""nav_interfaces/LIGnav → pose (the /lig_nav input of the v2.7 scenario).

LIGnav is dead reckoning, and its frame is **not** a local frame whose origin is
where the navigator started: on the v2.7 bags its axes are world_ned's (yaw offset
to ground truth 0.04–0.07 deg) and its position is world_ned plus the drift the
dead reckoning has accumulated. A run that starts at bag time 59200 needs a
first-pose shift of (+4.63, -0.67) m to land on ground truth, and over the earlier
520 s replay the raw /lig_nav was 6.93 m from ground truth (ATE rmse, yaw 0.04 deg)
against 0.53 m once the first pose is aligned (review-port.md #3,
replays/2026-12-07_v27/metrics.json). So by default SLAM uses it as it comes:
no ground truth anywhere in the estimation path, which is the only mode that
carries over to tank and sea runs. Evaluation aligns the first pose (scripts/
run_v2_7_scenario.sh runs traj_2d_error_accumulator with align_first_pose).

`LIGnavAnchor` is the **privileged, opt-in** alternative from 김민종's colcon_ws2
(08-26~27 work, received 2026-12-07): pin the /lig_nav frame to world_ned with a
fixed transform T0 = W(t0) · L(t0)⁻¹ taken from ground truth, after which
world = T0 · L(t). Relative motion is preserved exactly. What that really does is
**erase the dead-reckoning drift accumulated up to t0 with ground truth** — the
5–7 m above, for a run that starts mid-mission — which is a privilege no tank or
sea run has. It exists for evaluation and multi-institution integration only.
Ground truth is buffered and **interpolated at the LIGnav stamp** t0 rather than
taking whichever ground-truth message arrived last, which can be seconds off when
two bags are played side by side.

`SonarNavPairer` gives every sonar frame the navigation pose **at the sonar's own
stamp**, interpolated between the two LIGnav samples around it (translation
linear, rotation slerp) — the same interpolation the anchor uses for ground
truth. The greedy ApproximateTimeSynchronizer it replaces for LIGnav paired at
the slop edge, so the dead reckoning of every keyframe was 40–50 ms old (the v2.7
profile's slop was 0.05 s). The simulator (odom_type odometry) still uses the
synchronizer: interpolating there dropped or held most frames in the replay.

Pure gtsam + numpy, testable without rclpy (test/test_lignav.py); the ROS
message assembly is in `core/slam.py`.
"""
import logging
from bisect import bisect_left
from collections import deque
import threading
from typing import Callable, Optional, Tuple

import gtsam
import numpy as np

_log = logging.getLogger('lignav')


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    """ZYX (yaw, then pitch, then roll) Euler angles → unit quaternion.

    The same rotation as ``gtsam.Rot3.Ypr(yaw, pitch, roll)``; the test pins it.

    Args:
        roll (float): rad
        pitch (float): rad
        yaw (float): rad

    Returns:
        tuple: ``(w, x, y, z)``
    """
    cr, sr = np.cos(roll * 0.5), np.sin(roll * 0.5)
    cp, sp = np.cos(pitch * 0.5), np.sin(pitch * 0.5)
    cy, sy = np.cos(yaw * 0.5), np.sin(yaw * 0.5)
    return (cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy)


def lignav_local_pose3(msg) -> gtsam.Pose3:
    """Position and attitude of a LIGnav message as a Pose3 (the LIGnav frame).

    Args:
        msg: ``nav_interfaces/LIGnav`` — reads ``position.{x,y,z}`` and
            ``attitude.{roll,pitch,yaw}`` (rad).

    Returns:
        gtsam.Pose3: the pose in the LIGnav frame.
    """
    w, x, y, z = euler_to_quaternion(float(msg.attitude.roll),
                                     float(msg.attitude.pitch),
                                     float(msg.attitude.yaw))
    return gtsam.Pose3(
        gtsam.Rot3.Quaternion(w, x, y, z),
        gtsam.Point3(float(msg.position.x), float(msg.position.y), float(msg.position.z)))


def _pose_gap(a: gtsam.Pose3, b: gtsam.Pose3) -> Tuple[float, float]:
    """(translation m, rotation deg) between two poses."""
    d = a.between(b)
    return (float(np.linalg.norm(d.translation())),
            float(np.degrees(np.linalg.norm(gtsam.Rot3.Logmap(d.rotation())))))


class PoseBuffer(object):
    """Pose3 history keyed by stamp, interpolated at any stamp it brackets.

    Translation is interpolated linearly, rotation by slerp, between the two
    samples around the stamp. Each sample can carry a payload (the message it
    came from). Samples older than `buffer_s` before the newest are dropped.
    """

    def __init__(self, buffer_s: float = 30.0):
        self._items = []                      # (stamp_ns, Pose3, payload), increasing stamps
        self._buffer_ns = int(buffer_s * 1e9)
        self._behind_ns = None                # newest stamp seen older than the whole buffer
        self.jumps_back = 0                   # how often time jumped back (the buffer was cleared)

    def add(self, stamp_ns: int, pose3: gtsam.Pose3, payload=None) -> bool:
        """Append one sample.

        A repeated stamp, or one behind the newest sample (a late, out-of-order
        message), is ignored. When samples keep arriving behind the whole buffer —
        a second one in a row, newer than the first — time jumped back (a bag played
        again, a clock reset): the buffer is cleared and one warning logged, as tf2
        does, because keeping the old samples would silently discard everything after
        the jump. A single stray old stamp is only ignored.

        Returns:
            bool: whether the sample was kept.
        """
        if self._items and stamp_ns <= self._items[-1][0]:
            if stamp_ns >= self._items[0][0]:
                return False
            if self._behind_ns is None or stamp_ns <= self._behind_ns:
                self._behind_ns = stamp_ns
                return False
            _log.warning("time jumped back by %.3f s: buffer of %d samples cleared",
                         (self._items[0][0] - stamp_ns) * 1e-9, len(self._items))
            self._items.clear()
            self.jumps_back += 1
        self._behind_ns = None
        self._items.append((stamp_ns, pose3, payload))
        drop = 0
        while self._items[drop][0] < stamp_ns - self._buffer_ns:
            drop += 1
        if drop:
            del self._items[:drop]
        return True

    def span(self) -> Optional[Tuple[int, int]]:
        """(oldest, newest) stamp in ns, or None while empty."""
        return (self._items[0][0], self._items[-1][0]) if self._items else None

    def newest(self):
        """The newest ``(stamp_ns, pose3, payload)`` sample (the buffer must not be empty)."""
        return self._items[-1]

    def at(self, stamp_ns: int):
        """The pose interpolated at `stamp_ns`.

        Returns:
            ``(pose3, before, after, alpha)`` — `before` / `after` are the
            bracketing ``(stamp_ns, pose3, payload)`` samples, ``alpha`` the
            fraction of the way from `before` to `after` — or None when the stamp
            is not between two buffered samples.
        """
        if len(self._items) < 2 or not self._items[0][0] <= stamp_ns <= self._items[-1][0]:
            return None
        i = min(max(bisect_left(self._items, stamp_ns, key=lambda s: s[0]), 1), len(self._items) - 1)
        before, after = self._items[i - 1], self._items[i]
        alpha = (stamp_ns - before[0]) / (after[0] - before[0])
        trans = ((1.0 - alpha) * np.asarray(before[1].translation())
                 + alpha * np.asarray(after[1].translation()))
        pose = gtsam.Pose3(before[1].rotation().slerp(alpha, after[1].rotation()), gtsam.Point3(*trans))
        return pose, before, after, alpha


class StreamClock(object):
    """How far one stream's data has come: its newest stamp, and the first since time last went back.

    For a stream kept as stamps only (the navigation inbox, the altimeter in slam.py). A stamp that
    is not newer than the newest — a repeat, a late message — is ignored. Time going back is told
    as PoseBuffer tells it on a stream without gaps (after a gap the two differ: PoseBuffer's history
    is the oldest sample it still holds, this clock's is a time window — closure review 12-14,
    minor 3): a stamp behind the whole history (`horizon_ns` before the newest, or the
    first stamp while less has come) is ignored once, and a second one in a row, newer than the
    first, means time jumped back (a bag played again, a simulator reset): the clock starts again
    from it and the caller clears what it kept.
    ponytail: a jump back shorter than that history (a simulator reset in the first 30 s, a bag
    shorter than 30 s played again) is taken for late messages, as in PoseBuffer: the stream is
    ignored until it passes its old newest stamp. Upgrade path: a reset signal from the source
    (the simulator, the player) instead of reading it off the stamps.
    """

    def __init__(self, horizon_ns: int, name: str):
        self.horizon_ns = int(horizon_ns)
        self.name = name
        self.newest_ns = None
        self.first_ns = None
        self._behind_ns = None
        self._warned_unstamped = False

    def advance(self, stamp_ns: int) -> str:
        """Take one stamp: 'new' (newer than the newest), 'late' (ignore the message) or 'back'
        (time jumped back; the clock restarted at this stamp)."""
        if stamp_ns == 0 and not self._warned_unstamped:
            self._warned_unstamped = True
            _log.warning("%s: a message stamped 0 — an unstamped source; only its first message is used", self.name)
        kind = 'new'
        if self.newest_ns is not None and stamp_ns <= self.newest_ns:
            if stamp_ns >= max(self.first_ns, self.newest_ns - self.horizon_ns):
                return 'late'
            if self._behind_ns is None or stamp_ns <= self._behind_ns:
                self._behind_ns = stamp_ns
                return 'late'
            _log.warning("%s: time jumped back by %.3f s: restarted", self.name, (self.newest_ns - stamp_ns) * 1e-9)
            self.first_ns = None
            kind = 'back'
        self._behind_ns = None
        self.newest_ns = stamp_ns
        if self.first_ns is None:
            self.first_ns = stamp_ns
        return kind


class NavInbox(object):
    """Navigation samples on their way from the navigation thread to the pairer, in arrival order.

    One thread pushes (the navigation subscription's group), another drains (the sonar callback).
    The pairer keeps `horizon_ns` of history (`SonarNavPairer.horizon_ns`); a sample older than that
    before the newest one is of no use to it, so `push` drops it. Without that the queue grows
    for as long as no sonar frame arrives (sonar off, wrong topic).
    """

    def __init__(self, horizon_ns: int):
        self._horizon_ns = int(horizon_ns)
        self._items = deque()                 # (stamp_ns, Pose3, payload)
        self._lock = threading.Lock()
        self._clock = StreamClock(horizon_ns, 'navigation')    # navigation's data time, kept after drain

    def push(self, stamp_ns: int, pose3: gtsam.Pose3, payload=None) -> None:
        with self._lock:
            self._items.append((stamp_ns, pose3, payload))
            self._clock.advance(stamp_ns)
            while self._items[0][0] < stamp_ns - self._horizon_ns:
                self._items.popleft()

    @property
    def newest_ns(self):
        """The newest navigation stamp received so far (None before the first; it follows time going
        back, StreamClock): how far navigation's data has come, which the altimeter wait compares the
        altimeter against (slam.py)."""
        with self._lock:
            return self._clock.newest_ns

    @property
    def first_ns(self):
        """The first navigation stamp since start-up or since time last went back (None before it)."""
        with self._lock:
            return self._clock.first_ns

    def drain(self) -> list:
        """Everything queued so far, oldest first; the queue is empty after."""
        with self._lock:
            items = list(self._items)
            self._items.clear()
        return items

    def __len__(self) -> int:
        return len(self._items)

    def __iter__(self):
        with self._lock:
            return iter(list(self._items))


class SonarNavPairer(object):
    """Gives each sonar frame the navigation pose at the sonar's own stamp.

    The sonar and navigation streams come from two players (or two sensors), so
    either can lead the other. Navigation samples are buffered; a sonar frame
    waits until a navigation sample at or after its stamp has arrived, then is
    emitted with the pose interpolated at its stamp.  `stats['age_last_s']` is how
    old the pose handed to `emit` is: the distance to the farther of the two
    interpolated samples (the nearer one when a sample is held). Frames are emitted in
    arrival order, **at most one per `add_nav` / `add_sonar` call**: when `emit` ran
    the SLAM step (about a second), draining a backlog of waiting frames in one
    call kept the executor from reading the 100 Hz navigation meanwhile — its
    queue overflowed and the holes made the next frames fail `max_gap_s` (real
    replay: 482 of ~650 frames dropped). Dropped frames are cheap and do not count.
    (slam.py's `emit` now only selects keyframes; the order of emission is unchanged.)

    When the two samples around a frame are more than `max_gap_s` apart — a
    navigation dropout, interpolating across it would invent a path — the pose of
    the nearer sample is used as it is (`held`, the old synchronizer's behaviour)
    if that sample is within `max_gap_s` of the frame, and the frame is dropped
    otherwise (`dropped_gap`). A node that runs slower than real time loses
    navigation messages from its input queue, so this is common there (replays: sim
    1528 of ~2100 frames fell in such holes; v2.7 475 of ~700). Other drops, all counted in `stats`:
    a stamp older than the oldest buffered sample (`dropped_old`); a waiting frame more than the
    navigation history `buffer_s` away from the stamp of a frame that comes after it, before or
    after that stamp (`dropped_overflow`) — a frame that has waited that long, a frame from before
    the sonar's time jumped back, or a stamp far in the future that would hold every frame behind
    it; and the frames waiting when navigation's time jumps back (`dropped_timeback`,
    PoseBuffer.add): they wait for navigation past its old newest stamp. All are decided
    by the stamps alone. A bound on the NUMBER of waiting frames (the old `max_pending`) was not:
    how many frames wait depends on when the navigation thread hands its samples over, so which
    frames it dropped changed from run to run on the same input (tracks/spread.md: 66-74 a live
    replay). A bad stamp costs the frames waiting when it comes: they are more than `buffer_s`
    from it.
    """

    def __init__(self, emit: Callable, max_gap_s: float, buffer_s: float = 30.0):
        """
        Args:
            emit: ``emit(sonar_msg, pose3, nearest_payload)`` — the pose at the
                sonar stamp and the payload of the nearer navigation sample.
            max_gap_s (float): widest allowed spacing of the two samples around a frame
            buffer_s (float): navigation history kept; also how long (in stamps) a frame
                waits for navigation
        """
        self._emit = emit
        self._max_gap_ns = int(max_gap_s * 1e9)
        self._poses = PoseBuffer(buffer_s)
        self.horizon_ns = self._poses._buffer_ns
        # _poses is written here (add_nav, the sonar thread) and read by pose_at from another thread: the
        # camera loop source calls it from keyframe processing, which has its own callback group
        # (tracks/spread.md). The sonar thread's own reads (_flush) need no lock — it is the only writer.
        self._lock = threading.Lock()
        self._pending = deque()               # (stamp_ns, sonar_msg)
        self.stats = {'age_last_s': 0.0, 'emitted': 0, 'held': 0, 'dropped_old': 0, 'dropped_gap': 0, 'dropped_overflow': 0,
                      'dropped_timeback': 0, 'gap_max_s': 0.0, 'nearest_abs_sum_s': 0.0, 'nearest_abs_max_s': 0.0}

    @property
    def pending(self) -> int:
        """Sonar frames waiting for a navigation sample after their stamp."""
        return len(self._pending)

    def add_nav(self, stamp_ns: int, pose3: gtsam.Pose3, payload=None) -> None:
        """One navigation sample; emits a waiting frame it completes."""
        with self._lock:
            jumps = self._poses.jumps_back
            kept = self._poses.add(stamp_ns, pose3, payload)
        if kept:
            if self._poses.jumps_back != jumps:            # time jumped back: what waits is from before
                self.stats['dropped_timeback'] += len(self._pending)
                self._pending.clear()
            self._flush()

    def pose_at(self, stamp_ns: int) -> Optional[gtsam.Pose3]:
        """Navigation pose interpolated at ``stamp_ns`` within the history, or None outside it —
        for other readers of the paired navigation (the camera loop source,
        core/camera_loop_input.py). Any thread: guarded against add_nav by the lock (the camera
        source reads it from keyframe processing while the sonar thread adds navigation).
        ponytail: the history is the last 30 s of navigation; a keyframe processed more than that
        behind (an overloaded node, tracks/spread.md) finds no pose for its image (the camera
        source counts it no_pose). Upgrade: keep the history back to the oldest keyframe waiting."""
        with self._lock:
            span = self._poses.span()
            if span is None or not span[0] <= stamp_ns <= span[1]:
                return None
            found = self._poses.at(stamp_ns)
        return None if found is None else found[0]

    def add_sonar(self, stamp_ns: int, sonar_msg) -> None:
        """One sonar frame; emitted now if navigation already reaches its stamp."""
        self._pending.append((stamp_ns, sonar_msg))
        while abs(self._pending[0][0] - stamp_ns) > self.horizon_ns:
            self._pending.popleft()
            self.stats['dropped_overflow'] += 1
        self._flush()

    def _flush(self) -> None:
        span = self._poses.span()
        while self._pending and span is not None:
            stamp_ns, sonar_msg = self._pending[0]
            if stamp_ns > span[1]:
                return                         # navigation has not reached this frame yet
            self._pending.popleft()
            found = self._poses.at(stamp_ns) if stamp_ns >= span[0] else None
            if found is None:
                self.stats['dropped_old'] += 1
                continue
            pose, before, after, alpha = found
            gap_ns = after[0] - before[0]
            nearest = min(stamp_ns - before[0], after[0] - stamp_ns) * 1e-9
            farther = max(stamp_ns - before[0], after[0] - stamp_ns) * 1e-9
            s = self.stats
            if gap_ns > self._max_gap_ns:
                if nearest * 1e9 > self._max_gap_ns:
                    s['dropped_gap'] += 1
                    continue
                pose = (before if alpha <= 0.5 else after)[1]       # hold the nearer sample
                s['held'] += 1
                farther = nearest                                  # only the held sample is used
            s['age_last_s'] = farther
            s['emitted'] += 1
            s['gap_max_s'] = max(s['gap_max_s'], gap_ns * 1e-9)
            s['nearest_abs_sum_s'] += nearest
            s['nearest_abs_max_s'] = max(s['nearest_abs_max_s'], nearest)
            self._emit(sonar_msg, pose, (before if alpha <= 0.5 else after)[2])
            return                             # one SLAM step per call, see the class docstring


class LIGnavAnchor(object):
    """PRIVILEGED: world_ned ← LIGnav frame, fixed once from ground truth.

    Evaluation and multi-institution integration only — see the module docstring.
    Ground truth is kept for `buffer_s` seconds of stamps; the transform is fixed
    by the first `to_world` call whose stamp falls between two buffered ground-truth
    samples, and never changes after.
    """

    def __init__(self, buffer_s: float = 30.0):
        self._gt = PoseBuffer(buffer_s)       # ground-truth poses, world_ned
        self.T0 = None                        # gtsam.Pose3, world_ned <- LIGnav frame
        self.residual = None                  # dict, set when T0 is fixed (see ground_truth_at)

    def add_ground_truth(self, stamp_ns: int, pose3: gtsam.Pose3) -> None:
        """Buffer one ground-truth pose (world_ned). Out-of-order stamps are ignored.

        Args:
            stamp_ns (int): header stamp, ns
            pose3 (gtsam.Pose3): ground-truth pose
        """
        self._gt.add(stamp_ns, pose3)

    def ground_truth_at(self, stamp_ns: int):
        """Ground truth interpolated at `stamp_ns`, with how far that is from the samples.

        Translation is interpolated linearly, rotation by slerp, between the two
        buffered samples around the stamp.

        Args:
            stamp_ns (int): the LIGnav stamp, ns

        Returns:
            ``(pose3, residual)`` or None when the stamp is not between two buffered
            samples (ground truth not there yet, or already dropped). ``residual``:
            ``dt_prev_s``/``dt_next_s`` to the bracketing samples, and the translation
            (m) / rotation (deg) between the interpolated pose and the nearest sample
            (``nearest_*``) and the newest buffered sample (``latest_*`` — what
            anchoring on the last-received ground truth would have used).
        """
        found = self._gt.at(stamp_ns)
        if found is None:
            return None
        pose, before, after, alpha = found
        nearest = before[1] if alpha <= 0.5 else after[1]
        n_trans, n_rot = _pose_gap(pose, nearest)
        l_trans, l_rot = _pose_gap(pose, self._gt.newest()[1])
        return pose, {
            'dt_prev_s': (stamp_ns - before[0]) * 1e-9, 'dt_next_s': (after[0] - stamp_ns) * 1e-9,
            'nearest_trans_m': n_trans, 'nearest_rot_deg': n_rot,
            'latest_trans_m': l_trans, 'latest_rot_deg': l_rot,
        }

    def to_world(self, local: gtsam.Pose3, stamp_ns: int) -> Optional[gtsam.Pose3]:
        """Map a LIGnav-frame pose to world_ned, fixing the anchor on first use.

        Args:
            local (gtsam.Pose3): pose in the LIGnav frame
            stamp_ns (int): its stamp, ns

        Returns:
            gtsam.Pose3 in world_ned, or None while the anchor cannot be fixed yet
            (no ground truth around this stamp) — the caller skips that frame.
        """
        if self.T0 is None:
            found = self.ground_truth_at(stamp_ns)
            if found is None:
                return None
            ground_truth, self.residual = found
            self.T0 = ground_truth.compose(local.inverse())
        return self.T0.compose(local)
