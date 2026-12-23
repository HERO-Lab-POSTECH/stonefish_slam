"""Stereo depth of each keyframe into the published 3D map: node parameter `depth_map.enable`, off by default.

To turn it on: `depth_map.enable: true`, with the 3D map on the C++ octree (built from this source: the octree
needs `query_cells`), loop closure on and its camera source on the stereo method (`loop.camera.method: stereo`).
Where one of those is missing the node says so once at start and runs with this off.

The map is the sonar's. After a keyframe's sonar image has gone in, the stereo pair nearest the keyframe gives
depth rays (`stereo_depth.StereoDepth`, noise model fitted while driving by `RunningNoise`), and
`SonarMapping3D.process_depth_rays` adds their evidence where the sonar has evidence and holds the rest until the
sonar gets there. So the evidence can arrive late: the keyframe thread only picks the pair and its poses
(`keyframe`); a worker thread hands them, oldest first, to a worker process (`depth_map_worker`) that does the
matching and the ray arithmetic, and itself does only what touches the octree. Late is not free of
effect — the octree's saturation limits and free-to-occupied protection make the result depend somewhat on the
order (see `process_depth_rays`). Nothing is dropped while the node runs; pairs still waiting or parked when it
stops are counted (`close`).

Only the keyframe thread writes the octree. The worker thread reads it once for each pair (under `map_lock`, which
the node holds around its 3D map block) and parks the pair's evidence; the node's map block takes what is parked
(`join_ready`) after the keyframe's sonar image and before it publishes. So depth evidence reaches the map one
keyframe late at the earliest, every published map holds everything that was in the octree at that moment, and
nothing is written after the last publication: evidence still parked when the node stops is not in the map and is
counted (`close`). (Writing from the worker thread, as a first version did, left the octree at shutdown different
from the last published map.)
The arithmetic is in another process because in a thread it held the interpreter the keyframe processing needs
(see `depth_map_worker`). That process is started by the worker thread at its first pair, never by the keyframe
thread, in a session of its own (an interrupt for the node's process group is not for it). If it does not come
up, or ends, the node says so once and goes on with this off (`worker_gone` counts the pairs that then go
nowhere); it is not started again. A pair that fails inside it is counted and the next one is worked.

The images, stamps, navigation poses and gyro are the loop camera source's (`CameraLoopInput`, stereo method):
this module opens no subscription and leaves that source's counters alone. It uses no GPU (OpenCV SGBM).
"""
import multiprocessing
import subprocess
import sys
import threading
import time
import traceback
from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation


class DepthMapInput:
    command = [sys.executable, '-m', 'stonefish_slam.core.depth_map_worker']    # + the pipe's file descriptor
    popen_options = {}                      # more arguments for the worker's Popen (tests capture its stderr)
    # How long closing waits for the pair in work, and then for the worker process to end, before the process
    # is killed (s). It bounds the shutdown; nothing in the map depends on it.
    close_wait_s = 10.0

    def __init__(self, mapper, camera_loop=None, log=None):
        """
        Args:
            mapper: `SonarMapping3D` with the C++ octree.
            camera_loop: `CameraLoopInput` of the stereo method, or None when pairs are handed in (`enqueue`).
            log: logger with .info / .warn, or None.
        """
        self.mapper, self.source, self.log = mapper, camera_loop, log
        self.map_lock = threading.Lock()
        self.T_bc = None                    # body <- left camera, body <- right camera
        self._rig = None                    # what the worker process is set up with
        self._process = self._conn = None   # the worker process and the pipe to it
        self._gone = False                  # the worker process did not come up, or ended: this is off
        self._deadline = None               # closing: until when the pair in work is waited for
        self.count = dict(keyframes=0, queued=0, added=0, no_rig=0, no_image=0, no_right=0, no_pose=0, no_model=0,
                          error=0, worker_gone=0)
        self.rows = []                      # what each worked pair did (seconds, voxels)
        self._jobs = deque()
        self._ready = deque()               # evidence of worked pairs, parked for the keyframe thread to join
        self._wake = threading.Condition()
        self._busy = False
        self._stop = False
        self._thread = threading.Thread(target=self._work, name='depth_map', daemon=True)
        self._thread.start()

    # ---- the keyframe thread -------------------------------------------------------------------------------
    def set_rig(self, K, size, T_body_left, T_body_right):
        """The stereo rig. Starts nothing: the worker thread starts the process at its first pair."""
        self.T_bc = (np.asarray(T_body_left, float), np.asarray(T_body_right, float))
        self._rig = dict(K=np.asarray(K, float), size=tuple(size), T_body_left=self.T_bc[0],
                         T_body_right=self.T_bc[1], min_range=self.mapper.range_min,
                         resolution=self.mapper.voxel_resolution, map_range=self.mapper.range_max)

    def keyframe(self, kf) -> bool:
        """Queue the stereo pair of keyframe `kf` (call after its sonar image went into the map). Never raises:
        the camera must not take the SLAM callback down (as `CameraLoopInput.keyframe`)."""
        self.count['keyframes'] += 1
        if self._gone:
            self.count['worker_gone'] += 1
            return False
        try:
            job = self._pick(kf)
        except Exception as e:  # noqa: BLE001 — module boundary: count, log, keep the node alive
            self.count['error'] += 1
            if self.log:
                self.log.warn(f"[DEPTHMAP] keyframe error {type(e).__name__}: {e}")
            return False
        if job is None:
            return False
        waiting = self.enqueue(**job)
        if self.log:
            self.log.info(f"[DEPTHMAP] queued waiting={waiting} count={self.count}")
        return True

    def enqueue(self, left, right, motion, T_nav_camera, T_world_camera) -> int:
        """Queue one pair; the number waiting, this one included.

        Args:
            left, right: images (grey or BGR).
            motion: body at the right stamp in the body at the left stamp (4x4).
            T_nav_camera: left camera in the navigation frame at the instant the left image shows (4x4): two of
                these give the camera's motion between pairs, for the depth consistency of the noise model.
            T_world_camera: the same camera in the map frame (4x4).
        """
        with self._wake:
            self._jobs.append((left, right, motion, T_nav_camera, T_world_camera))
            self.count['queued'] += 1
            self._wake.notify_all()
            return len(self._jobs)

    def _pick(self, kf):
        from stonefish_slam.core.camera_loop_input import _gray, nearest_covered
        src = self.source
        if self.T_bc is None:
            rig = getattr(getattr(src.recognition, 'backend', None), 'rig', None)
            if rig is None or len(rig.T_bc) < 2:
                self.count['no_rig'] += 1
                return None
            self.set_rig(rig.K, (rig.width, rig.height), rig.T_bc[0], rig.T_bc[1])
        t_kf = kf.time.sec + kf.time.nanosec * 1e-9
        with src._lock:
            images, right = list(src.images), list(src.right)
        # the left image nearest the keyframe's content instant that the navigation covers there
        # (as CameraLoopInput._stereo_input)
        pick = nearest_covered(images, t_kf - src.tau, lambda s: src._pose(s + src.tau))
        if pick is None:
            self.count['no_image'] += 1
            return None
        t_l, msg_l, T_content = pick
        # its right partner: the right image nearest the left stamp, within half the left image period
        # (CameraLoopInput._right_partner's rule, without its counters)
        gaps = np.diff([t for t, _ in images])
        period = float(np.median(gaps)) if len(gaps) and np.median(gaps) > 0 else None
        partner = min(right, key=lambda e: abs(e[0] - t_l)) if right else None
        if partner is None or period is None or abs(partner[0] - t_l) > 0.5 * period:
            self.count['no_right'] += 1
            return None
        t_r, msg_r = partner
        T_l, T_r, T_key = src._pose(t_l), src._pose(t_r), src._pose(t_kf)
        if T_l is None or T_r is None or T_key is None:
            self.count['no_pose'] += 1
            return None
        motion = np.linalg.inv(T_l) @ T_r
        with src._lock:
            R = src.gyro.rotation(t_l, t_r)
        if R is not None:
            motion[:3, :3] = R
        # the keyframe's pose as the map uses it, carried to the content instant by the navigation
        p = self.mapper.keyframe_pose_dict(kf)
        T_wb = np.eye(4)
        T_wb[:3, :3] = Rotation.from_quat([p['orientation'][k] for k in 'xyzw']).as_matrix()
        T_wb[:3, 3] = [p['position'][k] for k in 'xyz']
        T_nav_camera = T_content @ self.T_bc[0]
        return dict(left=_gray(msg_l), right=_gray(msg_r), motion=motion, T_nav_camera=T_nav_camera,
                    T_world_camera=T_wb @ np.linalg.inv(T_key) @ T_nav_camera)

    # ---- the worker thread ---------------------------------------------------------------------------------
    def _work(self):
        while True:
            with self._wake:
                while not self._jobs and not self._stop:
                    self._wake.wait()
                if self._stop:
                    return
                job = self._jobs.popleft()
                self._busy = True
            try:
                if self._gone:
                    self.count['worker_gone'] += 1
                else:
                    self._one(*job)
            except (EOFError, OSError) as e:    # the worker process is not there (any more)
                self._gone = True
                self.count['worker_gone'] += 1
                rc = None if self._process is None else self._process.poll()
                if self.log:
                    self.log.error(f"[DEPTHMAP] the worker process is gone ({type(e).__name__}: {e}; exit code "
                                   f"{rc}): stereo depth is off for the rest of the run, the node goes on\n"
                                   f"{traceback.format_exc()}")
            except Exception as e:  # noqa: BLE001 — the worker must outlive one bad pair
                self.count['error'] += 1
                if self.log:
                    # The first failure is an error with its traceback: when every pair fails the same way (the
                    # C++ octree not rebuilt, so `query_cells` is missing) the run would otherwise look fine.
                    # Two calls on two lines: an rclpy logger refuses a second severity from the same line
                    # ("Logger severity cannot be changed between calls"), which here would end this thread.
                    text = (f"[DEPTHMAP] worker error {type(e).__name__}: {e} (failed pairs so far "
                            f"{self.count['error']})\n{traceback.format_exc()}")
                    if self.count['error'] == 1:
                        self.log.error(text)
                    else:
                        self.log.warn(text)
            with self._wake:
                self._busy = False
                self._wake.notify_all()

    def _one(self, left, right, motion, T_nav_camera, T_world_camera):
        t0 = time.perf_counter()
        locked = [0.0]                      # seconds this thread held the octree
        if self._conn is None:
            self._start()
        self._conn.send((left, right, motion, T_nav_camera, T_world_camera))
        failed = None
        while True:
            reply = self._recv()
            if reply[0] != 'query':
                break
            try:
                stored = self.mapper.stored_evidence(reply[1], self.map_lock, locked)
            except Exception as e:  # noqa: BLE001 — the worker process waits for an answer: give it one
                stored, failed = None, e
            self._conn.send(stored)
        if failed is not None:
            raise failed
        if reply[0] == 'error':
            raise RuntimeError('the pair failed in the worker process:\n' + reply[1])
        _, result, seconds = reply
        row = {'camera': result is not None, **seconds}
        if result is None:
            self.count['no_model'] += 1
        else:
            centres, evidence, rays, origin = result
            row.update(rays=rays, voxels=len(evidence), read_held_s=locked[0])
        row['total_s'] = time.perf_counter() - t0
        self.rows.append(row)
        if result is not None:
            with self._wake:
                self._ready.append((centres, evidence, origin, row))
        if self.log:
            self.log.info(f"[DEPTHMAP] worked {({k: (round(v, 3) if isinstance(v, float) else v) for k, v in row.items()})} "
                          f"waiting={len(self._jobs)}")

    def join_ready(self) -> int:
        """Put the parked evidence into the map; the number of pairs joined. For the keyframe thread, inside its
        map block (the caller holds `map_lock`), after the sonar image and before the map is published. Never
        raises."""
        joined = 0
        while True:
            with self._wake:
                if not self._ready:
                    return joined
                centres, evidence, origin, row = self._ready.popleft()
            t = time.perf_counter()
            try:
                out = self.mapper.join_depth_evidence(centres, evidence, origin)
            except Exception as e:  # noqa: BLE001 — module boundary: count, log, keep the node alive
                self.count['error'] += 1
                if self.log:
                    self.log.error(f"[DEPTHMAP] join error {type(e).__name__}: {e}\n{traceback.format_exc()}")
                continue
            joined += 1
            self.count['added'] += 1
            row.update(joined=len(out['joined_evidence']), held=out['held'], join_s=time.perf_counter() - t)
            if self.log:
                self.log.info(f"[DEPTHMAP] joined {({k: (round(v, 3) if isinstance(v, float) else v) for k, v in row.items()})}")

    def _start(self):
        """Start the worker process: a fresh interpreter (not a fork of the node), its own session, one pipe."""
        ours, theirs = multiprocessing.Pipe()
        try:
            self._process = subprocess.Popen(self.command + [str(theirs.fileno())], pass_fds=[theirs.fileno()],
                                             start_new_session=True, **self.popen_options)
        finally:
            theirs.close()                  # with our copy closed, a worker that ends reads here as end-of-file
        self._conn = ours
        self._conn.send(self._rig)
        ready = self._recv()
        if ready != ('ready',):
            raise OSError(f'unexpected first word from the worker process: {ready!r}')

    def _recv(self):
        """The worker process's next message. Raises EOFError when the process has ended, and TimeoutError when
        the node is closing and the wait for the pair in work is over."""
        while not self._conn.poll(0.2):
            if self._process.poll() is not None and not self._conn.poll(0):
                raise EOFError('the worker process ended')
            if self._deadline is not None and time.monotonic() > self._deadline:
                raise TimeoutError('closing: the worker process did not answer in time')
        return self._conn.recv()

    # ---- ends ----------------------------------------------------------------------------------------------
    def drain(self):
        """Wait until every queued pair has been worked (tests, fixed-input replays)."""
        with self._wake:
            while self._jobs or self._busy:
                self._wake.wait()

    def close(self) -> int:
        """Stop after the pair in work; the number of pairs that did not reach the map (still queued, or worked
        but parked: nothing is written to the map here, so it stays what was last published). Always returns: the
        pair in work and then the worker process are each waited for `close_wait_s` at most, after which the
        process is killed."""
        with self._wake:
            left = len(self._jobs)
            self._stop = True
            self._deadline = time.monotonic() + self.close_wait_s
            self._wake.notify_all()
        self._thread.join(self.close_wait_s + 1.0)
        if self._process is not None:
            try:
                if not self._thread.is_alive():     # the pipe is this thread's now
                    self._conn.send(None)
                self._process.wait(timeout=self.close_wait_s)
            except Exception:  # noqa: BLE001 — closing: a worker that is gone or stuck is ended, not waited for
                pass
            if self._process.poll() is None:
                self._process.kill()
                if self.log:
                    self.log.warn("[DEPTHMAP] the worker process did not end and was killed")
            self._process.wait()                    # reaped: no zombie
            try:
                self._conn.close()
            except OSError:
                pass
        with self._wake:
            parked = len(self._ready)
        if self.log:
            held = next((row['held'] for row in reversed(self.rows) if 'held' in row), 0)
            self.log.info(f"[DEPTHMAP] closed: pairs worked into the map {self.count['added']}, failed "
                          f"{self.count['error']}, not worked {left + parked} (queued {left}, worked but not joined "
                          f"before the last publication {parked}); voxels with depth evidence the sonar never "
                          f"reached (kept, not published) {held}; count={self.count}")
        return left + parked
