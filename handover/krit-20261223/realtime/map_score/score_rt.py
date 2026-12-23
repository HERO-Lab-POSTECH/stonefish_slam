"""EVALUATION ONLY (reads the reference chart). Score octree columns with the handover's map scorer, unchanged.

The scorer is mapping/tools/map_d/score.py of the handover copy: imported, not edited, not copied. It aligns the run
by its first pose (score.alignment) and applies cell_metrics.score per region (`br6`: the B rectangle x -7..8,
y 3..18 m, which is also the central 15 x 15 m). This wrapper only relabels the output so an octree value cannot be
mistaken for the posterior map's value, and removes the fields that have no meaning for an octree (mean_p /
reliability / acc3_predicted when `p` is only a shown flag; acc3_predicted always).

usage: score_rt.py REFERENCE_NPZ REC RUN_DIR COLUMNS_NPZ OUT_JSON READING
       RUN_DIR = the replay's run folder (loop_dump.pkl, bag/bag_0.db3), or `gt` for a map already in the truth frame
"""
import json
import os
import sys

H = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))    # the kit folder
MEANING = {
    'P': '발행한 옥트리 바이트의 점유 칸으로 읽음: 기둥에서 가장 얕은 점유 칸의 중심',
    'T': 'P 와 같은 칸의 윗면',
    'Q': '점유 확률 0.7(운영자 설정 min_probability) 이상인 칸으로 읽음: 가장 얕은 칸의 중심',
    'Q_clip': 'Q 에서 깊이 13.2 m 아래 · −1.2 m 위 칸을 먼저 버림(12-19 격자)',
    'Q_points_clip': '12-19 측정과 같은 추출: 잎마다 점 하나(합쳐진 잎은 한 칸으로 줄어듦), 0.7, 12-19 격자',
}
FLAG_ONLY = ('mean_p', 'reliability')


def load_scorer(reference):
    os.environ['KRIT_MAP_REFERENCE'] = reference
    path = H + '/mapping/tools/map_d'
    if path not in sys.path:
        sys.path.insert(0, path)
    import score
    return score


def relabel(raw, reading, p_is_probability):
    rows = raw['regions'].pop('PSC')
    for row in rows.values():
        row.pop('acc3_predicted', None)                      # the octree predicts no height error
        if p_is_probability:
            if 'reliability' in row:                         # P(occupied) bins against the hit rate: not a calibration
                row['hit_by_occupancy_probability'] = row.pop('reliability')
            if 'mean_p' in row:
                row['mean_occupancy_probability'] = row.pop('mean_p')
        else:
            for k in FLAG_ONLY:
                row.pop(k, None)
    raw['regions'] = {f'OCTREE_{reading}': rows}
    raw['reading'] = reading
    raw['meaning'] = MEANING[reading]
    raw['p_is'] = ('occupancy probability of the voxel read — not P(|error| <= 0.3 m)' if p_is_probability
                   else 'shown flag only')
    raw['not_comparable_with'] = 'posterior-map PSC rows: another map and another shown rule (REGISTRATION §6)'
    return raw


def main(reference, rec, run, columns, out, reading, transform=None):
    import numpy as np
    score = load_scorer(reference)
    raw_path = out + '.raw'
    score.score(rec, run, columns, raw_path, transform)
    with np.load(columns) as z:
        p = z['p']
        p_is_probability = bool(np.isfinite(p).any() and np.nanmin(p) < 1.0)
    result = relabel(json.loads(open(raw_path).read()), reading, p_is_probability)
    with open(out, 'x') as fh:
        json.dump(result, fh, indent=2, allow_nan=False)
    return result


if __name__ == '__main__':
    if len(sys.argv) != 7:
        raise SystemExit(__doc__)
    main(*sys.argv[1:])
