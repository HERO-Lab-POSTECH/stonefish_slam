#!/usr/bin/env python3
"""V5 table: SLAM and its dead-reckoning input against ground truth for each replay (evaluation only).

Shared yardstick `stonefish_slam.eval.trajectory` (first-pose alignment, 1 s grid) and its
`improvement_over_reference` (1 - mean position error / DR's). Trajectories come from the
replay's traj.npz (extract_sim.py: t, x, y, z, yaw per topic).

usage: v5_metrics.py <runs_dir> <tag> [<tag> ...]     (writes <runs_dir>/v5_metrics.json)
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
from stonefish_slam.eval.trajectory import evaluate, improvement_over_reference  # noqa: E402

KEYS = ('N1_final_over_gtlen_pct', 'N2_mean_pct', 'rte_10', 'ate_rmse', 'ate_mean', 'yaw_rmse_deg',
        'Rloc_0.25', 'Rloc_1.0', 'len_gt')


def main():
    runs, tags = sys.argv[1], sys.argv[2:]
    out = {}
    for tag in tags:
        z = np.load(f'{runs}/{tag}/traj.npz')
        gt = z['bluerov2__odometry']
        slam, dr = z['stonefish_slam__slam__odom'], z['dead_reck__odom']
        t0 = max(slam[:, 0].min(), dr[:, 0].min(), gt[:, 0].min())
        t1 = min(slam[:, 0].max(), dr[:, 0].max(), gt[:, 0].max())
        ms = evaluate(slam, gt, t0, t1)['first']
        md = evaluate(dr, gt, t0, t1)['first']
        row = {'slam': {k: ms[k] for k in KEYS}, 'dr': {k: md[k] for k in KEYS},
               'improvement_over_dr': improvement_over_reference(ms, md), 'window_s': [t0, t1]}
        out[tag] = row
    json.dump(out, open(f'{runs}/v5_metrics.json', 'w'), indent=1)
    print('tag'.ljust(12), 'src'.ljust(5), ' '.join(k[:11].rjust(11) for k in KEYS), 'impr_vs_dr')
    for tag, row in out.items():
        for name in ('slam', 'dr'):
            r = row[name]
            extra = f"{row['improvement_over_dr']:10.3f}" if name == 'slam' else ''
            print(tag.ljust(12), name.ljust(5), ' '.join(f'{r[k]:11.4f}' for k in KEYS), extra)


if __name__ == '__main__':
    main()
