#!/usr/bin/env python3
"""Pool the camera calibration of several recordings (scripts/loop_closure_offline.py --camera-calibrate
CAMCAL.json each) into the camera loop source's numbers — no ground truth.

usage: camera_calibration_pool.py CAMCAL.json [CAMCAL.json ...] [--prior-out camera_null_prior.npz]

The recordings' null draws are pooled; the critical inlier count at their alpha decides which consecutive
records and which camera candidates count. Prints loop.camera.scale_sigma and loop.camera.covariance_scale
(core/camera_place_recognition.fit_camera_covariance) and writes the pooled draws as the null prior
(loop.camera.null_prior: the pool candidates are tested against until a run's own holds null_min).
"""
import argparse
import json

import numpy as np

from stonefish_slam.core.camera_place_recognition import fit_camera_covariance


def pool(cals):
    """(scale_sigma, cov_scale, critical count, pooled null draws) of loaded CAMCAL dicts."""
    alpha = {c['alpha'] for c in cals}
    assert len(alpha) == 1, f'recordings calibrated at different levels: {alpha}'
    null = [v for c in cals for v in c['null_draws']]
    sk, k, crit, steps = fit_camera_covariance([r for c in cals for r in c['records']],
                                               [x for c in cals for x in c['candidates']], null, alpha.pop())
    return sk, k, crit, steps, null


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cal', nargs='+')
    ap.add_argument('--prior-out', default='')
    a = ap.parse_args()
    cals = [json.load(open(p)) for p in a.cal]
    sk, k, crit, steps, null = pool(cals)
    out = dict(scale_sigma=sk, covariance_scale=k, critical=crit, steps=steps, null_draws=len(null),
               recordings=[dict(file=p, null=len(c['null_draws']), records=len(c['records']),
                                candidates=len(c['candidates'])) for p, c in zip(a.cal, cals)])
    print('POOLED', json.dumps(out), flush=True)
    if a.prior_out:
        np.savez(a.prior_out, null=np.asarray(null, np.int32))


if __name__ == '__main__':
    main()
