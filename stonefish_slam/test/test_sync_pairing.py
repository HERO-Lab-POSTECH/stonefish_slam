"""sonar + odom pairing: the synchronizer settings, and what replaced it for LIGnav.

`odom_type: lignav` no longer goes through the synchronizer: core/lignav.py
SonarNavPairer interpolates the navigation at the sonar stamp (test_lignav.py), and
the two parameters below keep a meaning there (widest sample spacing, frames held).
The synchronizer is still what `odom_type: odometry` uses, and what this file
drives: the rest of this docstring is about it.

`message_filters.ApproximateTimeSynchronizer` (Python, Humble) pairs greedily on
every arrival: the new message takes the closest stamp still queued on the other
stream, if it is within `slop`. Two consequences the profile is built on:

- when odometry leads (its stamp-t message arrives before the sonar of stamp t),
  the exact partner is found only while the odometry queue still holds it —
  queue >= lead x 100 Hz;
- when sonar leads, the sonar is taken by the first odometry inside `slop`, so the
  offset sits at the slop edge — slop is the worst-case offset.

The v2.7 bags are played by two `ros2 bag play` processes, so either can lead by
seconds. The first test drives the installed class with synthetic 100 Hz / 9 Hz
streams (rates from the bags' metadata.yaml) and the profile's values; it needs
ROS (`message_filters`) and skips without it. The second half pins the wiring in
slam.py by AST.
"""
import ast
import random
import statistics
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]
REPO = PKG.parent


def _profile():
    yaml = pytest.importorskip("yaml")
    with open(REPO / "config" / "v2_7_scenario_overrides.yaml") as fh:
        return yaml.safe_load(fh)["/**"]["ros__parameters"]


def _pair_offsets(lead, queue, slop, seconds=20.0, seed=0):
    """Feed the real class; return (fraction of sonar frames paired, |offsets|)."""
    mf = pytest.importorskip("message_filters")
    time_msg = pytest.importorskip("builtin_interfaces.msg")

    class Msg:
        def __init__(self, t):
            self.t = t
            self.header = type("Header", (), {})()
            self.header.stamp = time_msg.Time(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)))

    rng = random.Random(seed)
    sonar, odom = mf.SimpleFilter(), mf.SimpleFilter()
    sync = mf.ApproximateTimeSynchronizer([sonar, odom], queue, slop)
    offsets = []
    sync.registerCallback(lambda s, o: offsets.append(abs(s.t - o.t)))

    events, t0 = [], 1000.0
    for i in range(int(seconds * 100)):                 # /lig_nav, 100 Hz
        t = t0 + i * 0.01
        events.append((t - max(lead, 0.0) + rng.uniform(0, 0.02), odom, Msg(t)))
    n_sonar, t = 0, t0 + 0.0037
    while t < t0 + seconds:                              # FLS, ~9 Hz
        events.append((t - max(-lead, 0.0) + rng.uniform(0, 0.02), sonar, Msg(t)))
        n_sonar += 1
        t += 1 / 9.0 + rng.uniform(-0.005, 0.005)
    for _, source, msg in sorted(events, key=lambda e: e[0]):
        source.signalMessage(msg)
    return len(offsets) / n_sonar, offsets


@pytest.mark.parametrize("lead", [-1.0, 0.3, 3.0, 8.0])
def test_profile_pairs_every_frame_close_in_time(lead):
    p = _profile()
    paired, offsets = _pair_offsets(lead, p["sync_queue_size"], p["sync_max_delay"])
    assert paired == 1.0, f"lead {lead} s: only {paired:.0%} of sonar frames paired"
    bound = 0.005 if lead > 0 else p["sync_max_delay"]
    assert max(offsets) <= bound + 1e-9, f"lead {lead} s: pairs up to {max(offsets):.3f} s apart"


def test_the_old_settings_pair_far_apart():
    """Why the profile changed: 20 messages / 2.0 s at a 1 s odometry lead.

    Only the first pair (before the odometry queue fills) is exact; from then on
    the partner has been evicted and the pair lands ~0.8 s apart.
    """
    _, offsets = _pair_offsets(1.0, 20, 2.0)
    assert statistics.median(offsets) > 0.5


# ---- wiring (AST) ------------------------------------------------------------------

def _slam_tree():
    return ast.parse((PKG / "core" / "slam.py").read_text(encoding="utf-8"))


def test_queue_size_is_the_parameter_not_a_literal():
    calls = [n for n in ast.walk(_slam_tree()) if isinstance(n, ast.Call)
             and getattr(n.func, "id", None) == "ApproximateTimeSynchronizer"]
    assert len(calls) == 1
    queue_arg = calls[0].args[1]
    assert not isinstance(queue_arg, ast.Constant), "queue size is hard-coded again"
    assert "sync_queue_size" in ast.dump(queue_arg)


def test_every_pair_is_measured_and_logged_on_its_own_line():
    tree = _slam_tree()
    cb = next(n for n in ast.walk(tree)
              if isinstance(n, ast.FunctionDef) and n.name == "slam_callback_integrated")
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


def test_lignav_pairs_by_interpolation_not_by_the_synchronizer():
    """The LIGnav branch builds a SonarNavPairer from the two parameters and feeds it from both streams."""
    tree = _slam_tree()
    func = next(n for n in ast.walk(tree)
                if isinstance(n, ast.FunctionDef) and n.name == "_init_subscribers_and_publishers")
    gate = next(n for n in ast.walk(func) if isinstance(n, ast.If)
                and "odom_type" in ast.dump(n.test) and "lignav" in ast.dump(n.test)
                and any("SonarNavPairer" in ast.dump(b) for b in n.body))
    body = ast.dump(ast.Module(body=gate.body, type_ignores=[]))
    for needle in ("SonarNavPairer", "feature_odom_sync_max_delay", "sync_queue_size",
                   "_lignav_sonar_callback", "_lignav_nav_callback"):
        assert needle in body, f"{needle} is not wired in the LIGnav branch"
    assert "ApproximateTimeSynchronizer" not in body
    assert "ApproximateTimeSynchronizer" in ast.dump(ast.Module(body=gate.orelse, type_ignores=[]))
