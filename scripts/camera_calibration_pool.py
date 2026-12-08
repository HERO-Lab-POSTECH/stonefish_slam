#!/usr/bin/env python3
"""Pool the camera calibration of several recordings (scripts/loop_closure_offline.py --camera-calibrate
CAMCAL.json each) into the camera loop source's numbers — no ground truth.

usage: camera_calibration_pool.py CAMCAL.json [CAMCAL.json ...] [--prior-out camera_null_prior.npz]

The recordings' null draws are pooled; the critical inlier count at their alpha decides which consecutive
records and which camera candidates count. Prints loop.camera.scale_sigma and loop.camera.covariance_scale
(core/camera_place_recognition.fit_camera_covariance) and writes the pooled draws, with the conditions they
were drawn under, as the null prior (loop.camera.null_prior: the pool candidates are tested against until a
run's own holds null_min; a run under other conditions refuses it). The recordings must share the level
(alpha, confidence) and the null's conditions (inlier gate — the ground sigma —, top_k, vocabulary, ORB
feature count, bird's-eye grid, camera mount); a fit with too few values or no solution stops with its reason.
"""
import argparse
import json
import sys

import numpy as np

from stonefish_slam.core.camera_place_recognition import fit_camera_covariance, save_null_prior


def pool(cals):
    """(scale_sigma, cov_scale, critical count, steps, pooled null draws, conditions) of loaded CAMCAL dicts."""
    for key in ('alpha', 'confidence', 'conditions'):
        missing = [i for i, c in enumerate(cals) if key not in c]
        if missing:
            raise ValueError(f'recordings {missing} have no {key!r}: calibrate them again (--camera-calibrate)')
        values = {json.dumps(c[key], sort_keys=True) for c in cals}
        if len(values) != 1:
            raise ValueError(f'recordings differ in {key}: {sorted(values)}')
    null = [v for c in cals for v in c['null_draws']]
    sk, k, crit, steps = fit_camera_covariance([r for c in cals for r in c['records']],
                                               [x for c in cals for x in c['candidates']], null,
                                               cals[0]['alpha'], cals[0]['confidence'])
    return sk, k, crit, steps, null, cals[0]['conditions']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cal', nargs='+')
    ap.add_argument('--prior-out', default='')
    a = ap.parse_args()
    cals = [json.load(open(p)) for p in a.cal]
    sk, k, crit, steps, null, conditions = pool(cals)
    out = dict(scale_sigma=sk, covariance_scale=k, critical=crit, steps=steps, null_draws=len(null),
               conditions=conditions,
               recordings=[dict(file=p, null=len(c['null_draws']), records=len(c['records']),
                                candidates=len(c['candidates'])) for p, c in zip(a.cal, cals)])
    print('POOLED', json.dumps(out), flush=True)
    if not (np.isfinite(sk) and np.isfinite(k)):
        sys.exit(f"camera calibration failed: {steps.get('failed', 'no numbers')}")
    if a.prior_out:
        save_null_prior(a.prior_out, null, conditions)


if __name__ == '__main__':
    main()
