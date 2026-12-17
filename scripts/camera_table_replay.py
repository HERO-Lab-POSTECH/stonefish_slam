#!/usr/bin/env python3
"""Replay a loop-closure dump with the camera's registrations looked up in a precomputed stereo table.

The offline experiment's solver replay (camstereo/bin3/s3_run.py, tracks/camera-stereo-loop.md §9.1) on this
package's ``scripts/loop_closure_offline.py``: that script builds the camera loop source from the per-keyframe
camera inputs (``--camera CAM.pkl``) as usual; this wrapper replaces two of its camera object's methods by lookups of
the table's registrations — nothing else of the solver changes (retrieval, significance, chi-square gate, precision,
PCM, insertion). The table is ``{(i, j): dict(ok, n, z, cov, ...)}`` (camstereo/bin2/s2_pairs.py): keyframe i later,
j earlier, z the pose of i in j's keyframe frame, cov its covariance before the scale and the D term.

  * ``add_null(i, keys)``: the module's own draw (each pair once, the count joins the pool) with the registration
    looked up — a failed pair is 0 inliers, a pair the table lacks is skipped and recorded;
  * ``measure(i, j)``: ``(z, scale x cov + d_covariance(i, j, z), n)``, ``None`` for a failed or missing pair;
  * the package's null prior is switched off: the run's own draws only (V00).

The two-image rule and the table are the experiment's; this script computes nothing from images. It is E0 of
tracks/stereo-loop-module-design.md — the base reproduction, run on the PR's base commit (09efee0) and the
experiment's inputs — and nothing else: it tests no port of the stereo module. E3 (the module computing the pairs
itself on request, no table) is the package's own path, not this script.

The table is a pickle: it is read with pickle.load, so only a file made by the experiment's own pairs script
(camstereo/bin2/s2_pairs.py) may be given — a pickle from elsewhere can run code.

usage: camera_table_replay.py --table TABLE.pkl --scale S [--req-out REQ.pkl] [--base-scripts DIR] DUMP OUT.npz
           [every loop_closure_offline.py option: --camera CAM.pkl --nav-bias MODE:K --nav-dr TRAJ.npz --log ...]
  --scale        the covariance multiplier (loop.camera.stereo_cov_scale)
  --req-out      write the sorted (i, j) pairs the run asked for and the table lacked
  --base-scripts the directory whose loop_closure_offline.py is wrapped (default: this script's own); put the
                 checkout to test on PYTHONPATH (its stonefish_slam package)
"""
import argparse
import os
import pickle
import sys

import gtsam
import numpy as np


def main():
    # -h shows this wrapper's options (the usage above); the solver's own are loop_closure_offline.py -h
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--table', required=True)
    ap.add_argument('--scale', type=float, required=True)
    ap.add_argument('--req-out', default='')
    ap.add_argument('--base-scripts', default=os.path.dirname(os.path.abspath(__file__)))
    mine, rest = ap.parse_known_args()
    sys.path.insert(0, os.path.abspath(mine.base_scripts))
    import loop_closure_offline as base
    with open(mine.table, 'rb') as fh:
        table = pickle.load(fh)     # trusted input only (see the module doc): a pickle can run code
    requested = set()
    original = base.camera_source

    def camera_source(a, kfs, nav, sig):
        cam, cal = original(a, kfs, nav, sig)
        cam.use_null_prior(None)          # V00: the run's own draws only

        def add_null(i, keys):
            n = 0
            for j in keys:
                if i in cam.entries and j in cam.entries and (i, j) not in cam.drawn:
                    t = table.get((int(i), int(j)))
                    if t is None:
                        requested.add((int(i), int(j)))
                        continue
                    cam.drawn.add((i, j))
                    cam.null.append(int(t['n']) if t['ok'] else 0)    # a failed pair is 0 inliers
                    n += 1
            return n

        def measure(i, j):
            if i not in cam.entries or j not in cam.entries:
                return None
            t = table.get((int(i), int(j)))      # the table's keys are ints, as in add_null
            if t is None:
                requested.add((int(i), int(j)))
                return None
            if not t['ok']:
                return None
            zk = gtsam.Pose2(*[float(v) for v in t['z']])
            cov = mine.scale * np.asarray(t['cov']) + cam.d_covariance(i, j, zk)
            return zk, 0.5 * (cov + cov.T), int(t['n'])

        cam.add_null, cam.measure = add_null, measure
        return cam, cal

    base.camera_source = camera_source
    sys.argv = [sys.argv[0]] + rest
    try:
        base.main()
    finally:
        if mine.req_out:
            with open(mine.req_out, 'wb') as fh:
                pickle.dump(sorted(requested), fh)
        print('REQUESTS_MISSING', len(requested), flush=True)


if __name__ == '__main__':
    main()
