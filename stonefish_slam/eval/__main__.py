"""Command line: score recorded trajectories against ground truth read from a bag.

    python3 -m stonefish_slam.eval RUN_BAG \\
        --est /stonefish_slam/slam/odom --ref /lig_nav \\
        --gt /vehicle_synced/dynamics/odometry --t0 1782158268 --out metrics.json

Every --est / --ref topic is scored against --gt (several of each allowed).
--gt-bag reads ground truth from another bag (e.g. the original data bag).
A summary table goes to stdout, the full result (all alignments) to --out.
"""
import argparse
import json
import sys

from stonefish_slam.eval.bag_io import read_trajectories
from stonefish_slam.eval.trajectory import evaluate

SUMMARY = ('N1_final_over_gtlen_pct', 'ate_rmse', 'final_err', 'yaw_rmse_deg', 'rte_10', 'rte_50',
           'N2_mean_pct', 'N3_mean_err_over_dist_pct', 'Rloc_0.25', 'Rloc_0.5', 'Rloc_1.0', 'Rloc_2.0')


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog='python3 -m stonefish_slam.eval', description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag', help='bag holding the estimated trajectories')
    ap.add_argument('--est', action='append', default=[], help='estimated trajectory topic')
    ap.add_argument('--ref', action='append', default=[],
                    help='input-navigation topic scored the same way (e.g. /lig_nav)')
    ap.add_argument('--gt', required=True, help='ground-truth topic')
    ap.add_argument('--gt-bag', default=None, help='bag holding --gt (default: the same bag)')
    ap.add_argument('--storage', default='sqlite3')
    ap.add_argument('--t0', type=float, default=None, help='window start (s, header time)')
    ap.add_argument('--t1', type=float, default=None, help='window end (s, header time)')
    ap.add_argument('--out', default=None, help='write the full result as JSON')
    args = ap.parse_args(argv)

    topics = args.est + args.ref
    if not topics:
        ap.error('give at least one --est or --ref topic')
    if args.gt_bag:
        trajs = read_trajectories(args.bag, topics, args.storage)
        trajs[args.gt] = read_trajectories(args.gt_bag, [args.gt], args.storage)[args.gt]
    else:
        trajs = read_trajectories(args.bag, topics + [args.gt], args.storage)
    gt = trajs[args.gt]
    if len(gt) < 2:
        print(f'ground truth {args.gt}: {len(gt)} messages', file=sys.stderr)
        return 2

    result = {'bag': args.bag, 'gt': args.gt, 'counts': {t: int(len(v)) for t, v in trajs.items()},
              'scores': {}}
    for topic in topics:
        if len(trajs[topic]) < 2:
            print(f'{topic}: {len(trajs[topic])} messages — skipped', file=sys.stderr)
            continue
        result['scores'][topic] = evaluate(trajs[topic], gt, args.t0, args.t1)

    print('alignment=first  ' + '  '.join(SUMMARY))
    for topic, r in result['scores'].items():
        print(f'{topic}  n={r["n_grid"]}  ' + '  '.join(f'{r["first"][k]:.4g}' for k in SUMMARY))
    if args.out:
        with open(args.out, 'w') as fh:
            json.dump(result, fh, indent=1)
    return 0


if __name__ == '__main__':
    sys.exit(main())
