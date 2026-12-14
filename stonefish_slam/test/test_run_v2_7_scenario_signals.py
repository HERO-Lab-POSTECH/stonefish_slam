"""scripts/run_v2_7_scenario.sh: a signal while it is cleaning up must not leave nodes running.

The script stops every background group (SIGINT, a bounded wait, SIGTERM, SIGKILL)
from its EXIT trap. The first version of that trap restored the default INT/TERM
action on entry, so a second Ctrl-C or a SIGTERM during the (up to 25 s per group)
stop killed the script and the groups that had not been reached kept running — the
promise "no node is left behind" held for one signal only (review of da86079, #1).

Driven with a fake `ros2` whose launch ignores SIGINT and SIGTERM, so that only the
last step of the escalation ends it: three signals arrive during the stop, and the
script must still finish the escalation and exit 130. Linux only (setsid, /proc).
"""
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[2] / "scripts" / "run_v2_7_scenario.sh"

pytestmark = pytest.mark.skipif(
    not sys.platform.startswith("linux")
    or not all(shutil.which(tool) for tool in ("setsid", "ps", "awk", "bash")),
    reason="needs Linux with setsid / ps / awk")

FAKE_ROS2 = r"""#!/usr/bin/env bash
case "$1 $2" in
    "pkg prefix") if [ "$3" = --share ]; then echo "$FAKE_SHARE"; else echo /fake; fi; exit 0 ;;
esac
case "$1" in
    launch)
        echo "[slam_node-1] SLAM node is initialized"
        echo $$ >> "$FAKE_PIDS"
        trap '' INT TERM         # only SIGKILL ends this node
        while :; do sleep 0.2; done ;;
    *)  echo $$ >> "$FAKE_PIDS"; exec sleep 600 ;;
esac
"""


def _alive(pid: int) -> bool:
    try:
        with open(f"/proc/{pid}/stat") as fh:
            return fh.read().rsplit(")", 1)[1].split()[0] != "Z"
    except OSError:
        return False


def _wait(condition, seconds, proc, out, what):
    """Poll until `condition()`; fail with the script output when it does not come."""
    deadline = time.time() + seconds
    while not condition():
        assert time.time() < deadline, f"timed out waiting for {what}:\n{out.read_text()}"
        time.sleep(0.05)


def test_second_and_third_signal_during_cleanup_do_not_skip_the_escalation(tmp_path):
    for bag in ("kaist", "lig"):
        (tmp_path / bag).mkdir()
        (tmp_path / bag / "metadata.yaml").write_text("")
    (tmp_path / "setup.bash").write_text("")
    (tmp_path / "share").mkdir()
    fakebin = tmp_path / "bin"
    fakebin.mkdir()
    (fakebin / "ros2").write_text(FAKE_ROS2)
    (fakebin / "ros2").chmod(0o755)
    pids = tmp_path / "pids"
    out = tmp_path / "out.log"

    env = dict(os.environ, PATH=f"{fakebin}:{os.environ['PATH']}",
               WS_SETUP=str(tmp_path / "setup.bash"), KAIST_BAG=str(tmp_path / "kaist"),
               LIG_BAG=str(tmp_path / "lig"), LOG_DIR=str(tmp_path / "log"),
               FAKE_SHARE=str(tmp_path / "share"), FAKE_PIDS=str(pids),
               STOP_TIMEOUT="1", READY_TIMEOUT="60", OVERRIDE_CONFIG="x.yaml")
    with open(out, "w") as log:
        proc = subprocess.Popen(["bash", str(SCRIPT)], env=env, stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True)
        try:
            # Every wait is on an event, never a fixed delay: under load the script and the
            # fakes start late, and a sleep-spaced signal can land before the cleanup began.
            _wait(lambda: "[run] play LIG" in out.read_text() or proc.poll() is not None, 60,
                  proc, out, "the script to start the players")
            _wait(lambda: len(pids.read_text().split()) >= 4 if pids.exists() else False, 30,
                  proc, out, "the four fake nodes to register")
            victims = [int(p) for p in pids.read_text().split()]
            assert all(_alive(p) for p in victims)
            stoppable = [p for p in victims if Path(f"/proc/{p}/cmdline").read_bytes().startswith(b"sleep")]
            assert stoppable, "the fake players and accumulator exec into sleep"

            proc.send_signal(signal.SIGINT)                    # starts the cleanup ...
            _wait(lambda: not all(_alive(p) for p in stoppable), 30, proc, out,
                  "the cleanup to stop its first group")       # ... which has now installed its guard
            proc.send_signal(signal.SIGINT)                    # second signal, mid-cleanup
            _wait(lambda: "SIGTERM" in out.read_text(), 30, proc, out,
                  "the escalation to reach SIGTERM")           # launch ignored SIGINT
            proc.send_signal(signal.SIGTERM)                   # third, while waiting after SIGTERM
            rc = proc.wait(timeout=60)
        finally:
            if proc.poll() is None:
                proc.kill()
    text = out.read_text()
    assert rc == 130, text
    assert "SIGKILL" in text, "the escalation was cut short:\n" + text
    assert not [p for p in victims if _alive(p)], "nodes left running:\n" + text


def _drain_snippet():
    """The drain loop of the script with the helpers it calls, taken from the script itself."""
    text = SCRIPT.read_text()

    def line_of(prefix):
        i = text.index(prefix)
        return text[i:text.index("\n", i) + 1]

    def block_of(prefix):  # a function whose body ends at the first line that is a lone "}"
        i = text.index(prefix)
        return text[i:text.index("\n}\n", i) + 3]

    start = text.index('DRAIN_QUIET="${DRAIN_QUIET:-15}"')
    end = text.index("\n", text.index("stopping with keyframes queued")) + 1
    return (line_of("die() {") + line_of("node_died() {") + block_of("group_alive() {")
            + text[start:end])


def test_the_drain_fails_at_once_when_a_node_dies(tmp_path):
    """A node that dies with keyframes queued never logs kf_queue=0: the drain fails then and there
    instead of waiting DRAIN_TIMEOUT (closure review of the spread fix, 12-14, minor 5)."""
    (tmp_path / "drain.sh").write_text(_drain_snippet())
    log = tmp_path / "launch.log"
    log.write_text("[INSTR] sync t=1 kf_wait=0.1 kf_queue=3\n")
    env = dict(os.environ, LAUNCH_LOG=str(log), DRAIN_QUIET="1", DRAIN_TIMEOUT="60",
               LAUNCH_PGID=str(os.getpgrp()))
    proc = subprocess.Popen(["bash", str(tmp_path / "drain.sh")], env=env, stdout=subprocess.PIPE,
                            stderr=subprocess.PIPE, text=True)
    time.sleep(1.0)
    assert proc.poll() is None, "stopped before the node died"
    with open(log, "a") as fh:
        fh.write("[ERROR] [slam_node-1]: process has died [pid 42, exit code -11]\n")
    t0 = time.monotonic()
    _, err = proc.communicate(timeout=10)
    assert proc.returncode == 1 and "died while draining" in err, err
    assert time.monotonic() - t0 < 5.0


def test_the_stop_waits_until_the_keyframe_queue_is_empty(tmp_path):
    """The node drops the keyframes still queued when it stops, so the script waits for the last
    `kf_queue=` line to say 0 and for DRAIN_QUIET s without a new keyframe (rev-spread 12-09)."""
    (tmp_path / "drain.sh").write_text(_drain_snippet())
    log = tmp_path / "launch.log"
    log.write_text("[INSTR] sync t=1 kf_wait=0.1 kf_queue=1\n")
    env = dict(os.environ, LAUNCH_LOG=str(log), DRAIN_QUIET="1", DRAIN_TIMEOUT="60",
               LAUNCH_PGID=str(os.getpgrp()))
    proc = subprocess.Popen(["bash", str(tmp_path / "drain.sh")], env=env, stdout=subprocess.PIPE,
                            stderr=subprocess.PIPE, text=True)
    time.sleep(2.0)
    assert proc.poll() is None, "stopped while a keyframe was still queued"
    with open(log, "a") as fh:
        fh.write("[INSTR] sync t=2 kf_wait=0.2 kf_queue=0\n")
    _, err = proc.communicate(timeout=30)
    assert proc.returncode == 0 and "warning" not in err
