"""EVALUATION ONLY. One real-time run folder -> octree columns -> the unchanged scorer -> one table.

Definitions: REGISTRATION_DRAFT.md (fixed 2026-12-22 22:48:10 KST, sha256 da400e4f...). This file adds none.
Inputs (OUTPUT_SPEC.md of the run): RUN/map/final.bin, RUN/map/final.json (same_snapshot), RUN/map/tree.json
(num_leaf_nodes), RUN/map/final_leaves.npy (optional), RUN/loop_dump.pkl, RUN/bag/bag_0.db3.

Stops without a score (REGISTRATION §9) when the bytes do not parse, the leaf count differs from tree.json while
same_snapshot is true, or the alignment cannot be made. With same_snapshot false only P and T are scored.

usage: score_run.py RUN_DIR OUT_DIR(new) [REC=br6]
"""
import json
import os
import sys

for _k in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS', 'VECLIB_MAXIMUM_THREADS'):
    os.environ[_k] = '1'
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
import bt  # noqa: E402
import octree_columns as oc  # noqa: E402
import score_rt  # noqa: E402

REFERENCE = os.environ['KRIT_MAP_REFERENCE']
RES = 0.3
ROW = ('cells', 'shown', 'coverage', 'hit', 'MAE', 'abs_err_p50', 'abs_err_p90', 'signed_p50_up')


def load_json(path):
    return json.load(open(path)) if os.path.exists(path) else None


def above_split(score, rec, run, npz):
    """Hit rate of the shown columns of reading P by what the published bytes say about the voxel just above."""
    sr = score.sr
    geom = sr.Geometry(REFERENCE)
    truth = sr.read_truth(REFERENCE, geom)
    mask = sr.regions(geom, truth, rec)['plan']
    ts = truth['t_star'].reshape(-1)
    rotation, shift = score.alignment(run)
    xy = np.stack(np.meshgrid(*geom.column_centers(), indexing='ij'), -1).reshape(-1, 2)
    out = {}
    with np.load(npz) as z:
        ix = score.indices(z, xy, rotation, shift)
        med = np.where(ix >= 0, z['med'][ix], np.nan)
        above = np.where(ix >= 0, z['above'][ix], 0)
    for name, code in (('free_above', 1), ('unknown_above', 2)):
        m = mask & (above == code) & np.isfinite(med)
        out[name] = dict(columns=int(m.sum()),
                         hit=float((np.abs(med[m] - ts[m]) <= 0.3).mean()) if m.any() else None)
    return out


def main(run, out, rec='br6'):
    os.mkdir(out)
    final = load_json(f'{run}/map/final.json') or {}
    tree = load_json(f'{run}/map/tree.json') or {}
    same = bool(final.get('same_snapshot', False))
    notes = dict(run=run, rec=rec, same_snapshot=same, final_json=final, tree_json=tree,
                 summary_json=load_json(f'{run}/map/summary.json'))
    leaves = bt.read(open(f'{run}/map/final.bin', 'rb').read())
    notes['leaves_parsed'] = len(leaves)
    want = tree.get('num_leaf_nodes')
    if same and want is not None and int(want) != len(leaves):
        json.dump(notes, open(f'{out}/STOPPED.json', 'x'), indent=1, default=str)
        raise SystemExit(f'STOP: parsed {len(leaves)} leaves, tree.json says {want} (same_snapshot true)')
    leaf_path = f'{run}/map/final_leaves.npy'
    use_leaves = same and os.path.exists(leaf_path)
    notes['extract'] = oc.extract(f'{run}/map/final.bin', f'{out}/columns', RES, leaf_path if use_leaves else None)
    score = score_rt.load_scorer(REFERENCE)
    table = {}
    for reading in notes['extract']['readings']:
        r = score_rt.main(REFERENCE, rec, run, f'{out}/columns_{reading}.npz', f'{out}/octree_{reading}.json', reading)
        table[reading] = r['regions'][f'OCTREE_{reading}']
    notes['P_above_split_plan'] = above_split(score, rec, run, f'{out}/columns_P.npz')
    lines = ['| 읽기 | 영역 | 적중 (표시 기둥 가운데 30 cm 이내) | 덮음 (표시 ÷ 영역 기둥) | 평균 절대오차 m | '
             '|오차| 중앙 · 90 % m | 부호 있는 오차 중앙 m (+ = 지도가 위) |', '|:--|:--|--:|--:|--:|:--|--:|']
    for reading, rows in table.items():
        for region in ('plan', 'plan15', 'R_all'):
            r = rows[region]
            if region == 'plan15' and r['cells'] == rows['plan']['cells']:
                continue                                     # the rectangle is already the central 15 x 15 m
            if 'hit' not in r:
                lines.append(f'| {reading} | {region} | 표시 없음 | 0 / {r["cells"]} | | | |')
                continue
            hits = round(r['hit'] * r['shown'])
            lines.append(f'| {"**P (주)**" if reading == "P" else reading} | {region} | {hits} / {r["shown"]} '
                         f'({100 * r["hit"]:.2f} %) | {r["shown"]} / {r["cells"]} ({100 * r["coverage"]:.2f} %) | '
                         f'{r["MAE"]:.3f} | {r["abs_err_p50"]:.3f} · {r["abs_err_p90"]:.3f} | {r["signed_p50_up"]:+.3f} |')
    open(f'{out}/table.md', 'x').write('\n'.join(lines) + '\n')
    json.dump(notes, open(f'{out}/notes.json', 'x'), indent=1, default=str)
    print('\n'.join(lines))
    print(json.dumps({k: notes[k] for k in ('same_snapshot', 'leaves_parsed', 'P_above_split_plan')}, indent=1))
    print(json.dumps({k: v for k, v in notes['extract'].items() if k != 'readings'}, indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:])
