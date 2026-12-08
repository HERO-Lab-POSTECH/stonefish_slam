#!/usr/bin/env python3
"""Record or check the golden replay (see stonefish_slam/test/golden_replay.py).

    record  run the slice through the current code and save the outputs as the golden
    check   run it again and compare against a saved golden, tolerance per quantity
            (bit-identical expected: the replay is pinned to one core, see _pin_to_one_core)

    --set KEY=VALUE   ROS parameter override. `--set nssm.enable=false` replays without the
                      loop-closure search; the default (nssm on, nssm.min_st_sep 4) includes it.
                      Both are deterministic when pinned: record and check each separately.

The sonar slice (`golden_input.npz`, ~6 MB) is not in git: it is cut from the
2026-09-02 tilt30 sim bag by extract_golden_input.py and kept beside the golden.

    PYTHONPATH=<repo root> python3 scripts/golden_replay.py record --input I.npz --out G.npz
    PYTHONPATH=<repo root> python3 scripts/golden_replay.py check  --input I.npz --gold G.npz

One CPU-bound process (ICP, FFT, 3D map); run it through the krit offline wrapper (light.sh).
"""
import argparse
import os
import sys


def _pin_to_one_core():
    """Re-exec on the lowest allowed CPU so the numbers do not depend on the core type.

    Found 2026-12-08: libpointmatcher's ICP returns two different (both valid) transforms for the
    SAME input depending on which core the process runs on -- on the i7-14700 (8 P-cores = CPUs
    0-15, 12 E-cores = CPUs 16-27) every process on CPUs 0-15 gave one result and every process on
    16-27 the other, 12/12 each, and a process pinned with `taskset` was repeatable.  An unpinned
    replay therefore lands on either result and looks "nondeterministic".  Goldens are recorded
    and checked on the lowest allowed CPU (a P-core here).  Re-exec, not just sched_setaffinity:
    the choice is made when the process starts.
    """
    if os.environ.get('KRIT_GOLDEN_PINNED') == '1' or not hasattr(os, 'sched_setaffinity'):
        return
    os.sched_setaffinity(0, {min(os.sched_getaffinity(0))})
    os.environ['KRIT_GOLDEN_PINNED'] = '1'
    os.execv(sys.executable, [sys.executable] + sys.argv)


_pin_to_one_core()

from stonefish_slam.test import golden_replay as gr  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mode', choices=['record', 'check'])
    ap.add_argument('--input', required=True)
    ap.add_argument('--out')
    ap.add_argument('--gold')
    ap.add_argument('--max-frames', type=int)
    ap.add_argument('--set', action='append', default=[], metavar='KEY=VALUE',
                    help='ROS parameter override, e.g. nssm.enable=false (repeatable)')
    a = ap.parse_args()
    overrides = dict(kv.split('=', 1) for kv in a.set)

    rec = gr.collect(gr.replay(a.input, overrides=overrides, max_frames=a.max_frames))
    print('keyframes', int(rec['n_keyframes']), 'instr', dict(map(tuple, rec['instr'])))
    if a.mode == 'record':
        gr.save(rec, a.out)
        print('saved', a.out)
        return 0
    import numpy as np
    rows = gr.compare(rec, np.load(a.gold, allow_pickle=True))
    for name, ok, detail in rows:
        print(f"{'PASS' if ok else 'FAIL'}  {name:14s} {detail}")
    return 0 if all(ok for _, ok, _ in rows) else 1


if __name__ == '__main__':
    sys.exit(main())
