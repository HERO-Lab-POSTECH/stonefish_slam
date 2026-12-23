"""`DepthMapInput`'s queue and boundaries, without images: the worker takes the oldest pair first, drops none while
it runs, counts what is left when it is closed, and neither side lets an error out.

The arithmetic it calls (`StereoDepth`, `SonarMapping3D.process_depth_rays`) has its own tests
(test_camera_given_map.py) and a fixed-input replay (sdd/rt_camera_map_1223/measure3.py)."""
import threading
from types import SimpleNamespace

from stonefish_slam.core.depth_map_input import DepthMapInput


def _input(source=None):
    return DepthMapInput(SimpleNamespace(range_min=0.5), source)


def test_worker_takes_the_oldest_first_and_drops_none():
    d = _input()
    seen = []
    d._one = lambda left, *rest: seen.append(left)
    for i in range(20):
        d.enqueue(i, None, None, None, None)
    d.drain()
    assert seen == list(range(20))
    assert d.count['queued'] == 20
    assert d.close() == 0


def test_close_counts_the_pairs_not_worked():
    d = _input()
    started, release = threading.Event(), threading.Event()

    def slow(*job):
        started.set()
        release.wait()
    d._one = slow
    for i in range(4):
        d.enqueue(i, None, None, None, None)
    assert started.wait(5.0)                # the worker is on the first pair, three wait
    closer = threading.Thread(target=lambda: results.append(d.close()))
    results = []
    closer.start()
    release.set()
    closer.join(5.0)
    assert results == [3]


def test_a_failing_pair_does_not_stop_the_worker():
    d = _input()
    seen = []

    def one(left, *rest):
        if left == 1:
            raise ValueError('bad pair')
        seen.append(left)
    d._one = one
    for i in range(3):
        d.enqueue(i, None, None, None, None)
    d.drain()
    assert seen == [0, 2] and d.count['error'] == 1
    d.close()


def test_keyframe_never_raises():
    d = _input(source=object())             # a source with none of what is read
    assert d.keyframe(SimpleNamespace(time=SimpleNamespace(sec=0, nanosec=0))) is False
    assert d.count['error'] == 1 and d.count['keyframes'] == 1
    d.close()


def test_no_rig_yet_is_counted_not_queued():
    source = SimpleNamespace(recognition=SimpleNamespace(backend=SimpleNamespace(rig=None)))
    d = _input(source)
    assert d.keyframe(SimpleNamespace(time=SimpleNamespace(sec=0, nanosec=0))) is False
    assert d.count['no_rig'] == 1 and d.count['queued'] == 0 and d.count['error'] == 0
    d.close()


class OneSeverityALine:
    """A logger with rclpy's rule: a call site keeps the severity of its first call."""

    def __init__(self):
        self.seen, self.lines = {}, []

    def _log(self, severity, text):
        import sys
        caller = sys._getframe(2)
        site = (caller.f_code.co_filename, caller.f_lineno)
        if self.seen.setdefault(site, severity) != severity:
            raise ValueError('Logger severity cannot be changed between calls.')
        self.lines.append((severity, text))

    def info(self, text):
        self._log('info', text)

    def warn(self, text):
        self._log('warn', text)

    def error(self, text):
        self._log('error', text)


def _fails_twice_then_works(log):
    d = DepthMapInput(SimpleNamespace(range_min=0.5), None, log)
    seen = []

    def one(left, *rest):
        if left < 2:
            raise ValueError('bad pair')
        seen.append(left)
    d._one = one
    for i in range(4):
        d.enqueue(i, None, None, None, None)
    waiter = threading.Thread(target=d.drain, daemon=True)
    waiter.start()
    waiter.join(10.0)
    assert not waiter.is_alive(), 'the worker thread died on the second failure: the queue never empties'
    assert d._thread.is_alive() and seen == [2, 3] and d.count['error'] == 2
    d.close()
    return d


def test_two_failures_do_not_end_the_worker_thread_under_the_loggers_one_severity_rule():
    log = OneSeverityALine()
    _fails_twice_then_works(log)
    severities = [severity for severity, text in log.lines if 'worker error' in text]
    assert severities == ['error', 'warn']                  # the first failure loud, the next ones warnings


def test_two_failures_do_not_end_the_worker_thread_with_an_rclpy_logger():
    import pytest
    logging = pytest.importorskip('rclpy.logging')
    _fails_twice_then_works(logging.get_logger('depth_map_test'))
