"""The arithmetic of `depth_map_input.DepthMapInput` in a process of its own.

The stereo matching, the noise model, the rays and their evidence are a second or so of Python and numpy for each
pair. In a thread of the node they hold the interpreter the keyframe processing needs (server run at recording
speed, 12-23: keyframe processing 1.17 s -> 1.54 s, the node fell behind). Here they run in another interpreter;
the node keeps only what touches the octree: one read of it in the middle (`query`) and the insert at the end.

Started by `DepthMapInput` as `python -m stonefish_slam.core.depth_map_worker <fd>`: a fresh interpreter, in a
session of its own, on one end of a pipe. It does not run the node, but importing this package imports the node's
modules (`core/__init__.py` reads slam.py, so rclpy and gtsam are loaded here too).

    node -> worker   setup dict, then pairs (left, right, motion, T_nav_camera, T_world_camera), then None to end
    worker -> node   ('ready',) once, after the setup
                     ('query', voxel centres)   answered with their stored probabilities, or with None when the
                                                node could not read them
                     ('done', None | (centres, evidence, rays used, origin), seconds dict)
                     ('error', traceback text)  this pair failed; the worker goes on with the next

It ends on None, and without a word when the pipe closes (the node is gone). An interrupt sent to the node's
process group does not reach it (own session) and one sent to it directly is ignored: the node ends it.
"""
import signal
import sys
import time
import traceback
from multiprocessing.connection import Connection

import numpy as np

from stonefish_slam.core import camera_ism
from stonefish_slam.core.stereo_depth import RunningNoise, StereoDepth


def serve(conn):
    setup = conn.recv()
    stereo = StereoDepth(np.asarray(setup['K'], float).reshape(3, 3), tuple(setup['size']),
                         np.asarray(setup['T_body_left'], float), np.asarray(setup['T_body_right'], float),
                         min_range=setup['min_range'])
    noise = RunningNoise(stereo)
    previous = [None]                       # navigation <- left camera of the last pair
    conn.send(('ready',))

    def stored_of(centres):
        conn.send(('query', centres))
        stored = conn.recv()
        if stored is None:
            raise RuntimeError('the node could not read the map for this pair')
        return stored

    def one(left, right, motion, T_nav_camera, T_world_camera):
        t0 = time.perf_counter()
        match = stereo.match(left, right, motion)
        T_previous_current = None if previous[0] is None else np.linalg.inv(previous[0]) @ T_nav_camera
        previous[0] = T_nav_camera
        rays = noise.update(match, T_previous_current)
        t1 = time.perf_counter()
        result = None
        if rays is not None:
            result = camera_ism.frame_evidence(rays, T_world_camera, stereo.max_range(), setup['resolution'],
                                               setup['map_range'], stored_of)
        return 'done', result, {'depth_s': t1 - t0, 'evidence_s': time.perf_counter() - t1}

    while True:
        job = conn.recv()
        if job is None:
            return
        try:
            reply = one(*job)
        except (EOFError, OSError):
            raise
        except Exception:  # noqa: BLE001 — one bad pair (a black image has no disparities) must not end the rest
            reply = ('error', traceback.format_exc())
        conn.send(reply)


if __name__ == '__main__':
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        with Connection(int(sys.argv[1])) as connection:
            serve(connection)
    except (EOFError, OSError):             # the node closed the pipe or is gone: end quietly
        pass
