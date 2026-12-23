"""Who chooses the keyframes (core/keyframe_source.py, 2026-12-23).

`keyframe_source_topic` '' keeps this node's own rule; a topic name takes the keyframes from the
stamps another node publishes (KNU's /knu/slam/keyframe in the three-institute integration).
Pinned here:

1. OwnRule hands back exactly the frames localization.is_keyframe says yes to, with the same
   `last` — the behaviour before the module existed. (The node path with the own rule is pinned
   frame for frame in test_keyframe_choice.py, whose expectations did not change.)
2. ExternalStamps: our frame of the sonar message a given stamp names is the keyframe, whichever
   of the two arrives first ("same stamp" = what a float64 second can tell apart: KNU passes the
   stamp through a double); frames without a stamp are never keyframes; no stamp, no keyframe;
   a stamp whose frame did not reach us makes no keyframe and is counted — no neighbour stands in
   (the first version took the nearest waiting frame and, with frames lost under load, paired a
   stamp with a frame 150 s away: replay kfknu1, 12-23); frames wait at most the horizon.

The module is pure (no rclpy), so it is loaded by file path as the other core tests do.
"""
import importlib.util
import sys
import types
from pathlib import Path

import numpy as np

PKG = Path(__file__).resolve().parents[1]
SEC = 1_000_000_000


def _load():
    spec = importlib.util.spec_from_file_location("keyframe_source_under_test",
                                                  str(PKG / "core" / "keyframe_source.py"))
    mod = sys.modules[spec.name] = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


ks = _load()


def _frame(ns):
    return types.SimpleNamespace(time=types.SimpleNamespace(sec=ns // SEC, nanosec=ns % SEC), ns=ns)


FRAMES = [1_782_158_218 * SEC + 347_251_555 + k * 112_000_000 for k in range(600)]   # ~9 Hz, v2.7 epoch


# ---- 1. the own rule ---------------------------------------------------------------------

def test_own_rule_hands_back_exactly_the_frames_the_rule_accepts_with_the_same_last():
    rng = np.random.default_rng(3)
    answers = rng.random(len(FRAMES)) < 0.2
    seen = []

    def rule(frame, last):
        seen.append((frame.ns, last))
        return bool(answers[FRAMES.index(frame.ns)])

    source = ks.OwnRule(rule)
    last = None
    got = []
    for ns in FRAMES:
        frame = _frame(ns)
        out = source.offer(frame, ("sonar", ns), last)
        assert out == ([(frame, ("sonar", ns))] if answers[FRAMES.index(ns)] else [])
        for chosen, _ in out:
            got.append(chosen.ns)
            last = chosen
    assert got == [ns for ns, yes in zip(FRAMES, answers) if yes]
    assert [ns for ns, _ in seen] == FRAMES, "every frame is asked once, in order"
    assert all(l is None or l.ns in got for _, l in seen), "the rule sees the caller's last keyframe"


# ---- 2. stamps from outside --------------------------------------------------------------

def _through_double(ns):
    """KNU stamps its keyframe with the sonar stamp passed through a double (stamp_to_sec /
    sec_to_stamp): a few hundred ns off at a 1.78e9 s epoch."""
    sec = ns * 1e-9
    whole = int(sec)
    return whole * SEC + int((sec - whole) * 1e9)


def _run(events, horizon_ns=30 * SEC):
    """events: ('frame', ns) | ('stamp', ns) in arrival order -> (chosen frame ns, source)."""
    source = ks.ExternalStamps(horizon_ns)
    chosen = []
    for kind, ns in events:
        out = source.offer(_frame(ns), ns) if kind == "frame" else source.on_stamp(ns)
        chosen.extend(frame.ns for frame, _ in out)
    return chosen, source


KEYS = FRAMES[8::4]                                     # every 4th frame, as KNU's stride


def test_the_frame_a_given_stamp_names_is_the_keyframe_whichever_arrives_first():
    frames_first = [("frame", ns) for ns in FRAMES] + [("stamp", _through_double(k)) for k in KEYS]
    late_stamps, pending = [], []
    for ns in FRAMES:                                   # each stamp arrives 2 s after its frame
        late_stamps.append(("frame", ns))
        pending.append(ns)
        while pending and ns - pending[0] >= 2 * SEC:
            k = pending.pop(0)
            if k in KEYS:
                late_stamps.append(("stamp", _through_double(k)))
    stamps_first = [("stamp", _through_double(k)) for k in KEYS] + [("frame", ns) for ns in FRAMES]
    for events in (frames_first, late_stamps, stamps_first):
        chosen, source = _run(events, horizon_ns=10 ** 6 * SEC)
        n = sum(1 for kind, _ in events if kind == "stamp")
        assert chosen == KEYS[:n]
        assert source.stats == {'given': n, 'matched': n, 'missing': 0, 'expired': 0}


def test_the_double_round_trip_moves_stamps_and_they_still_name_their_frame():
    moved = [k for k in KEYS if _through_double(k) != k]
    assert moved, "the fixture must exercise the round trip"
    assert max(abs(_through_double(k) - k) for k in KEYS) < 1000
    assert all(ks.same_stamp(k, _through_double(k)) for k in KEYS)
    assert not ks.same_stamp(KEYS[0], KEYS[0] + 1000), "1 us apart is another stamp"


def test_no_stamp_no_keyframe():
    chosen, source = _run([("frame", ns) for ns in FRAMES])
    assert chosen == [] and source.stats['matched'] == 0


def test_a_stamp_whose_own_frame_did_not_reach_us_makes_no_keyframe_and_is_counted():
    lost = {KEYS[5], KEYS[6]} | set(FRAMES[200:400])            # two frames, and a 22 s hole
    events = [("frame", ns) for ns in FRAMES if ns not in lost] + [("stamp", k) for k in KEYS]
    chosen, source = _run(events, horizon_ns=10 ** 6 * SEC)
    assert chosen == [k for k in KEYS if k not in lost], "no neighbouring frame stands in"
    assert source.stats['missing'] == len([k for k in KEYS if k in lost])
    assert source.stats['matched'] + source.stats['missing'] == source.stats['given'] == len(KEYS)


def test_frames_wait_at_most_the_horizon_and_a_stamp_that_comes_after_is_counted_missing():
    horizon = 5 * SEC
    waiting = [ns for ns in FRAMES if FRAMES[-1] - ns <= horizon]
    chosen, source = _run([("frame", ns) for ns in FRAMES] + [("stamp", KEYS[0]), ("stamp", waiting[3])],
                          horizon_ns=horizon)
    assert source.stats['expired'] == len(FRAMES) - len(waiting)
    assert chosen == [waiting[3]] and source.stats['missing'] == 1


def test_a_frame_is_a_keyframe_at_most_once():
    events = [("frame", ns) for ns in FRAMES] + [("stamp", KEYS[0]), ("stamp", KEYS[0]), ("stamp", KEYS[1])]
    chosen, source = _run(events, horizon_ns=10 ** 6 * SEC)
    assert chosen == [KEYS[0], KEYS[1]] and source.stats['missing'] == 1
