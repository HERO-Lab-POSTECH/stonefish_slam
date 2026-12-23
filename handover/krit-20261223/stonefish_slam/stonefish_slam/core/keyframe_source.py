"""Who says which sonar frame is a keyframe: this node's own rule, or stamps given from outside.

slam.py offers every paired sonar frame, in stamp order, to one source and takes the frames the
source hands back as keyframe candidates (features are extracted after that, as before).

    OwnRule         the motion / time test of localization.is_keyframe — the behaviour before
                    this module existed, frame for frame.
    ExternalStamps  another node chose the keyframes (e.g. KNU's /knu/slam/keyframe, one message
                    per keyframe, stamped with the sonar frame it picked). Our frame of that same
                    sonar message is the keyframe; nothing else is.

ExternalStamps has no threshold and no fallback. A given stamp names one sonar message; the frame
with the same stamp is the keyframe, where "same" is what a float64 second can tell apart (the
sender may have passed the stamp through a double, as KNU does). When that frame never reached
this node (lost on the way, or dropped by the navigation pairing) there is no keyframe for the
stamp and it is counted `missing` — no neighbouring frame stands in (a first version took the
nearest waiting frame: under load, with frames lost, it paired a stamp with a frame 150 s away,
replay kfknu1 12-23). When no stamp comes, no keyframe is made.

Frames wait for their stamp at most `horizon_ns`, the navigation pairing's history
(SonarNavPairer.horizon_ns), so that a silent outside source cannot grow memory without limit.
# ponytail: that horizon is navigation's history length, borrowed. A stamp that arrives more than
# the horizon after its frame finds the frame expired and is counted `missing`.
"""
import math
from collections import deque


def stamp_ns(stamp) -> int:
    """builtin_interfaces.msg.Time -> integer nanoseconds."""
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def same_stamp(a_ns: int, b_ns: int) -> bool:
    """Do two stamps name the same message once written as float64 seconds? (one ulp apart at most;
    about 0.24 us at a 1.78e9 s epoch, against a sonar period of 0.1 s)"""
    a, b = a_ns * 1e-9, b_ns * 1e-9
    return abs(a - b) <= math.ulp(max(a, b))


class OwnRule(object):
    """The node's own keyframe rule (localization.is_keyframe), unchanged."""

    def __init__(self, rule):
        """rule(frame, last) -> bool: is `frame` a keyframe after the last one chosen, `last`?"""
        self.rule = rule

    def offer(self, frame, payload, last):
        """A paired frame, in stamp order -> the candidates to take now (this frame or none).

        Args:
            frame (Keyframe): stamp, dead-reckoning pose and twist filled
            payload: what the caller needs back with the frame (the sonar and odometry messages)
            last (Keyframe | None): the last keyframe chosen

        Returns:
            list of (frame, payload)
        """
        return [(frame, payload)] if self.rule(frame, last) else []


class ExternalStamps(object):
    """Keyframes at the stamps another node gives: our frame of the sonar message each one names."""

    def __init__(self, horizon_ns: int):
        self.horizon_ns = int(horizon_ns)
        self._frames = deque()       # (stamp ns, frame, payload) not yet decided, stamp order
        self._stamps = deque()       # given stamps (ns) not yet decided, arrival order
        self._newest_ns = None       # the newest frame stamp offered so far
        # given: stamps received. matched: frames handed back. missing: stamps whose frame is not
        # among ours (never came, already passed, or expired). expired: frames dropped unchosen
        # after waiting the horizon for a stamp.
        self.stats = {'given': 0, 'matched': 0, 'missing': 0, 'expired': 0}

    def offer(self, frame, payload, last=None):
        """A paired frame, in stamp order -> the candidates the waiting stamps now decide."""
        now_ns = stamp_ns(frame.time)
        self._newest_ns = now_ns
        self._frames.append((now_ns, frame, payload))
        while now_ns - self._frames[0][0] > self.horizon_ns:
            self._frames.popleft()
            self.stats['expired'] += 1
        return self._decide()

    def on_stamp(self, key_ns: int):
        """A keyframe stamp from outside -> the candidates it decides now. None while our frames
        have not reached it yet: its frame may still come."""
        self.stats['given'] += 1
        self._stamps.append(int(key_ns))
        return self._decide()

    def _decide(self):
        chosen = []
        while self._stamps and self._newest_ns is not None:
            key_ns = self._stamps[0]
            if self._newest_ns < key_ns and not same_stamp(self._newest_ns, key_ns):
                break                       # our frames have not come that far yet
            self._stamps.popleft()
            # frames before the stamp were not chosen by anybody: never keyframes
            while self._frames and self._frames[0][0] < key_ns and not same_stamp(self._frames[0][0], key_ns):
                self._frames.popleft()
            if self._frames and same_stamp(self._frames[0][0], key_ns):
                _, frame, payload = self._frames.popleft()
                self.stats['matched'] += 1
                chosen.append((frame, payload))
            else:
                self.stats['missing'] += 1
        return chosen
