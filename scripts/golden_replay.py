#!/usr/bin/env python3
"""Record or check the golden replay (see stonefish_slam/test/golden_replay.py).

    record  run the slice through the current code and save the outputs as the golden
    check   run it again and compare against a saved golden, tolerance per quantity
            --set nssm.enable=false  -> the STRICT replay: bit-identical run to run (tolerance 1e-6)
            default (nssm on) + --loose -> coarse check; NSSM makes two runs of the same code
            differ (poses up to 0.5 m), see golden_replay.LOOSE
    repeat  run it twice in two fresh processes' worth of state and report the spread
            (a golden is only meaningful if the code reproduces itself)

The sonar slice (`golden_input.npz`, ~6 MB) is not in git: it is cut from the
2026-09-02 tilt30 sim bag by extract_golden_input.py and kept beside the golden.

    PYTHONPATH=<repo root> python3 scripts/golden_replay.py record --input I.npz --out G.npz
    PYTHONPATH=<repo root> python3 scripts/golden_replay.py check  --input I.npz --gold G.npz

Run it under the heavy-job lock; it is one CPU-bound process (ICP, FFT, 3D map).
"""
import argparse
import sys

from stonefish_slam.test import golden_replay as gr


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mode', choices=['record', 'check', 'repeat'])
    ap.add_argument('--input', required=True)
    ap.add_argument('--out')
    ap.add_argument('--gold')
    ap.add_argument('--max-frames', type=int)
    ap.add_argument('--set', action='append', default=[], metavar='KEY=VALUE',
                    help='ROS parameter override, e.g. nssm.enable=false (repeatable)')
    ap.add_argument('--loose', action='store_true',
                    help='coarse comparison, for the replay with loop-closure search on (nondeterministic)')
    a = ap.parse_args()
    overrides = dict(kv.split('=', 1) for kv in a.set)

    node = gr.replay(a.input, overrides=overrides, max_frames=a.max_frames)
    rec = gr.collect(node)
    print('keyframes', int(rec['n_keyframes']), 'instr', dict(map(tuple, rec['instr'])))
    if a.mode == 'record':
        gr.save(rec, a.out)
        print('saved', a.out)
        return 0
    if a.mode == 'check':
        import numpy as np
        gold = np.load(a.gold, allow_pickle=True)
        rows = (gr.compare_loose if a.loose else gr.compare)(rec, gold)
        for name, ok, detail in rows:
            print(f"{'PASS' if ok else 'FAIL'}  {name:14s} {detail}")
        return 0 if all(ok for _, ok, _ in rows) else 1
    # repeat: second replay in the same process (rclpy stays initialised; a new node is built)
    node.destroy_node()
    rec2 = gr.collect(gr.replay(a.input, overrides=overrides, max_frames=a.max_frames))
    rows = gr.compare(rec2, rec)
    for name, ok, detail in rows:
        print(f"{'PASS' if ok else 'FAIL'}  {name:14s} {detail}")
    return 0 if all(ok for _, ok, _ in rows) else 1


if __name__ == '__main__':
    sys.exit(main())
