"""Evaluation only. Read truth after the native-frame map has been written."""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'replay'))
import score_regions as sr
import smr_score as ss
import smr_score_v2 as v2

sr.PLAN['wr2'] = (-12., 12., -7., 19.)
sr.PLAN['wr3'] = (-16., 16., -12., 24.)


def alignment(run):
    if run == 'gt':
        return np.eye(2), np.zeros(2)
    db = f'{run}/bag/bag_0.db3'
    t, _, _ = ss.read_dump(f'{run}/loop_dump.pkl')
    poses, missing, _ = ss.node_final_of(db, len(t))
    if poses is None:
        raise ValueError(missing)
    return align_final(db, t, poses)


def align_final(db, t, poses):
    truth = ss.read_odom(db, '/bluerov2/odometry')
    ref = v2.align_first_pose(t, poses, truth)
    angle = ref['G'][0, 2] - poses[0, 2]
    c, s = np.cos(angle), np.sin(angle)
    rotation = np.array([[c, -s], [s, c]])
    shift = ref['G'][0, :2] - rotation @ poses[0, :2]
    np.testing.assert_allclose(poses[:, :2] @ rotation.T + shift, ref['A'], atol=1e-10, rtol=0.)
    return rotation, shift


def indices(z, xy, rotation, shift):
    native = (xy - shift) @ rotation
    ij = np.floor(native / float(z['resolution'])).astype(int) - z['key_min']
    inside = np.all((ij >= 0) & (ij < z['shape']), axis=1)
    return np.where(inside, ij[:, 0] * z['shape'][1] + ij[:, 1], -1)


def score(rec, run, path, output, transform=None):
    with np.load(path) as z:
        rotation, shift = alignment(run) if transform is None else transform
        sm = sr.sm
        geom = sm.hp.first_geom(sm.IN)
        truth = sm.hp.truth(sm.IN, geom)
        masks = sr.regions(geom, truth, rec)
        xy = np.stack(np.meshgrid(*geom.column_centers(), indexing='ij'), -1).reshape(-1, 2)
        ix = indices(z, xy, rotation, shift)
        def get(k):
            return np.where(ix >= 0, z[k][ix], np.nan)
        data = dict(source=str(path), run=run, rotation=rotation.tolist(), shift=shift.tolist(),
                    rect=sr.PLAN[rec], regions={})
        for arm in ('', 'ps_'):
            if arm+'med' not in z:
                continue
            vals = [get(arm+k) for k in ('med', 'p', 'e')]
            rows = data['regions']['PS' if arm else 'PSC'] = {}
            for key, mask in masks.items():
                rows[key] = sr.prs.score(*vals, truth['t_star'].reshape(-1), mask)
                if not arm and 'I_s' in z:
                    use = mask & (vals[1] >= .5)
                    a, b = [get(k)[use].sum() for k in ('I_s', 'I_c')]
                    rows[key].update(sonar_share=a/(a+b) if a+b else None,
                                     I_s=a, I_c=b, sonar_decided=float((get('ps_p')[use] >= .5).mean())
                                     if use.any() else None)
                if key in ('plan', 'plan15'):
                    print(arm or 'PSC', key, {k:v for k,v in rows[key].items() if k != 'reliability'})
        Path(output).write_text(json.dumps(data, indent=2, default=float, allow_nan=False))


if __name__ == '__main__':
    score(*sys.argv[1:])
