"""`DepthMapInput` with its real worker process (`depth_map_worker`): what comes back through the pipe is what the
same code gives in this process, and the node side survives a worker that does not start, dies, chokes on a pair,
is interrupted, or hangs.

The map is a stand-in (every voxel unobserved, nothing inserted): the octree half has its own tests and the
fixed-input replay (sdd/rt_camera_map_1223/measure3.py).
"""
import os
import signal
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from stonefish_slam.core import depth_map_worker
from stonefish_slam.core.depth_map_input import DepthMapInput
from stonefish_slam.core.stereo_depth import transform

K = np.array([[417.0, 0.0, 320.0], [0.0, 417.0, 240.0], [0.0, 0.0, 1.0]])
SIZE = (640, 480)
MOUNTS = [transform(xyz, (1.0472, 0.0, 1.571)) for xyz in ((0.30, -0.06, 0.0), (0.30, 0.06, 0.0))]
PACKAGE_ROOT = str(Path(__file__).resolve().parents[2])     # the folder that holds the stonefish_slam package


def _pair(seed, shift=20):
    """A textured left image and the same texture `shift` pixels over: one fronto-parallel surface."""
    rng = np.random.default_rng(seed)
    wide = rng.integers(0, 256, (SIZE[1], SIZE[0] + shift)).astype(np.float32)
    wide = (wide + np.roll(wide, 1, 0) + np.roll(wide, 1, 1) + np.roll(wide, (1, 1), (0, 1))) / 4.0
    return wide[:, shift:].astype(np.uint8), wide[:, :SIZE[0]].astype(np.uint8)


def _job(seed, black=False):
    left, right = _pair(seed)
    if black:
        left, right = np.zeros_like(left), np.zeros_like(right)
    T = np.eye(4)
    T[0, 3] = 0.01 * seed
    return left, right, np.eye(4), T, T


class Mapper:
    """What `DepthMapInput` asks of the map: nothing observed anywhere, and a record of what was handed over."""
    range_min, voxel_resolution, range_max = 0.5, 0.3, 40.0

    def __init__(self):
        self.joined = []

    def stored_evidence(self, centres, lock=None, locked=None):
        return np.full(len(centres), 0.5)

    def join_depth_evidence(self, centres, evidence, origin, lock=None):
        self.joined.append((centres, evidence, origin))
        return {'joined_evidence': evidence[:0], 'held': len(evidence), 'octree_held_s': 0.0}


def _input(tmp_path, **attributes):
    d = DepthMapInput(Mapper())
    d.popen_options = {'env': {**os.environ, 'PYTHONPATH': PACKAGE_ROOT + os.pathsep + os.environ.get('PYTHONPATH', '')},
                       'stderr': open(tmp_path / 'worker.stderr', 'wb')}
    d.close_wait_s = 5.0
    for name, value in attributes.items():
        setattr(d, name, value)
    d.set_rig(K, SIZE, *MOUNTS)
    return d


def _within(seconds, call):
    """Run `call` in a thread; fail if it has not returned in time (a hang must fail the test, not stall it)."""
    out = []
    thread = threading.Thread(target=lambda: out.append(call()), daemon=True)
    thread.start()
    thread.join(seconds)
    assert not thread.is_alive(), f'{call} did not return within {seconds} s'
    return out[0]


def _in_this_process(jobs):
    """The worker's own loop (`depth_map_worker.serve`) fed from a list instead of a pipe."""
    mapper, done = Mapper(), []
    feed = [dict(K=K, size=SIZE, T_body_left=MOUNTS[0], T_body_right=MOUNTS[1], min_range=mapper.range_min,
                 resolution=mapper.voxel_resolution, map_range=mapper.range_max), *jobs, None]

    class Conn:
        def recv(self):
            return feed.pop(0)

        def send(self, message):
            if message[0] == 'query':
                feed.insert(0, mapper.stored_evidence(message[1]))
            elif message[0] == 'done':
                done.append(message[1])
    depth_map_worker.serve(Conn())
    return done


def test_the_worker_process_gives_what_the_same_code_gives_here(tmp_path):
    jobs = [_job(1), _job(2), _job(3)]
    here = [r for r in _in_this_process(jobs) if r is not None]
    assert here, 'the synthetic pairs gave no rays: the comparison would be empty'
    d = _input(tmp_path)
    for job in jobs:
        d.enqueue(*job)
    _within(60.0, d.drain)
    assert d.mapper.joined == []                                # worked and parked: the worker writes no map
    assert d.join_ready() == len(here)
    assert d.count['error'] == 0 and d.count['worker_gone'] == 0 and d.count['added'] == len(here)
    for (centres, evidence, origin), (c, e, _, o) in zip(d.mapper.joined, here):
        assert centres.tobytes() == c.tobytes() and evidence.tobytes() == e.tobytes() and origin.tobytes() == o.tobytes()
    assert _within(20.0, d.close) == 0
    assert d._process.poll() == 0


def test_the_map_is_written_only_by_join_ready_and_never_by_closing(tmp_path):
    # the run tools require the octree at shutdown to be the last published map: what is worked after the last
    # keyframe's map block must stay out of the map, and be counted
    jobs = [_job(1), _job(2), _job(3)]
    with_rays = sum(r is not None for r in _in_this_process(jobs))
    d = _input(tmp_path)
    for job in jobs[:2]:
        d.enqueue(*job)
    _within(60.0, d.drain)
    joined_in_the_block = d.join_ready()                        # a keyframe's map block
    written = len(d.mapper.joined)
    d.enqueue(*jobs[2])                                         # the last keyframe's pair: after its publication
    _within(60.0, d.drain)
    assert len(d.mapper.joined) == written
    assert _within(20.0, d.close) == with_rays - joined_in_the_block
    assert len(d.mapper.joined) == written


def test_a_worker_that_does_not_start_turns_it_off_and_nothing_hangs(tmp_path):
    d = _input(tmp_path, command=[sys.executable, '-c', 'import sys; sys.exit(3)'])
    d.enqueue(*_job(1))
    _within(20.0, d.drain)
    assert d.count['worker_gone'] == 1 and d.count['added'] == 0 and d.count['error'] == 0
    assert d.keyframe(SimpleNamespace()) is False               # off: not even picked
    assert d.count['worker_gone'] == 2
    d.enqueue(*_job(2))
    _within(20.0, d.drain)
    assert d.count['worker_gone'] == 3
    _within(20.0, d.close)


def test_a_worker_that_dies_midway_turns_it_off(tmp_path):
    d = _input(tmp_path)
    d.enqueue(*_job(1))
    _within(60.0, d.drain)
    d._process.kill()
    d._process.wait()
    d.enqueue(*_job(2))
    d.enqueue(*_job(3))
    _within(20.0, d.drain)
    assert d.count['worker_gone'] == 2
    _within(20.0, d.close)


def test_a_pair_that_fails_is_counted_and_the_next_ones_are_worked(tmp_path):
    d = _input(tmp_path)
    for job in (_job(1, black=True), _job(2), _job(3), _job(4)):
        d.enqueue(*job)
    _within(60.0, d.drain)
    assert d.count['error'] == 1 and d.count['worker_gone'] == 0
    assert d.join_ready() >= 1
    assert d._process.poll() is None                            # the worker is still there
    _within(20.0, d.close)


def test_an_interrupt_for_the_nodes_group_is_not_the_workers_and_leaves_no_traceback(tmp_path):
    d = _input(tmp_path)
    d.enqueue(*_job(1))
    _within(60.0, d.drain)
    pid = d._process.pid
    assert os.getsid(pid) != os.getsid(0) and os.getpgid(pid) != os.getpgid(0)
    os.kill(pid, signal.SIGINT)                                 # and one sent to it directly is ignored
    d.enqueue(*_job(2))
    d.enqueue(*_job(3))
    _within(60.0, d.drain)
    assert d.count['worker_gone'] == 0 and d.count['error'] == 0
    _within(20.0, d.close)
    assert d._process.poll() == 0
    assert b'Traceback' not in (tmp_path / 'worker.stderr').read_bytes()


def test_closing_ends_a_worker_that_hangs(tmp_path):
    d = _input(tmp_path, close_wait_s=1.0)
    d.enqueue(*_job(1))
    _within(60.0, d.drain)
    os.kill(d._process.pid, signal.SIGSTOP)
    d.enqueue(*_job(2))
    time.sleep(0.5)                                             # the worker thread is waiting on the stopped process
    t0 = time.monotonic()
    _within(20.0, d.close)
    assert time.monotonic() - t0 < 10.0
    assert d._process.poll() is not None                        # killed and reaped


@pytest.mark.parametrize('black_first', [False, True])
def test_the_parent_gone_ends_the_worker_quietly(tmp_path, black_first):
    d = _input(tmp_path)
    d.enqueue(*_job(1, black=black_first))
    _within(60.0, d.drain)
    d._conn.close()                                             # as if the node had died: the pipe closes
    assert _within(20.0, lambda: d._process.wait()) == 0
    assert b'Traceback' not in (tmp_path / 'worker.stderr').read_bytes()
    d._gone = True
    _within(20.0, d.close)
