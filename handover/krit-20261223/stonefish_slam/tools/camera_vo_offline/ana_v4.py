#!/usr/bin/env python3
"""Break the V4 scores down by angular rate, at image-time offsets tau (evaluation only).

usage: ana_v4.py <db3> <eval_vo_bag.json> [tau ...]
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from scene_gt import Db3, GtTrack  # noqa: E402
from eval_vo_bag import VARIANTS, gt_increment  # noqa: E402


def main():
    db_path, js = sys.argv[1:3]
    taus = [float(x) for x in sys.argv[3:]] or [0.0]
    gt = GtTrack(Db3(db_path))
    P = json.load(open(js))['pairs']
    for tau in taus:
        for key in VARIANTS:
            rows = []
            for r in P:
                s = r[key]
                if not s['ok']:
                    continue
                e = np.array(s['xyyaw']) - gt_increment(gt, r['ta'] + tau, r['tb'] + tau)
                e[2] = (e[2] + np.pi) % (2 * np.pi) - np.pi
                rows.append((np.degrees(np.linalg.norm(r['w_body'])), e @ np.linalg.solve(np.array(s['cov']), e),
                             np.linalg.norm(e[:2]), abs(np.degrees(e[2]))))
            a = np.array(rows)
            parts = []
            for lo, hi in ((0, 1), (1, 5), (5, 1e9)):
                b = a[(a[:, 0] >= lo) & (a[:, 0] < hi)]
                parts.append('w%g-%g n%d NEES %.1f terr %.3f yaw %.3f' % (lo, hi, len(b), np.median(b[:, 1]),
                                                                          np.median(b[:, 2]), np.median(b[:, 3])))
            # covariance scale that makes the median NEES the chi2(3) median (2.366)
            print('tau %+.3f %-12s all NEES med %.2f -> alpha %.2f | %s' % (
                tau, key, np.median(a[:, 1]), np.median(a[:, 1]) / 2.366, ' | '.join(parts)))


if __name__ == '__main__':
    main()
