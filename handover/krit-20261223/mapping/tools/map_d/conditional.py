"""Offline sensor contributions at fixed PSC neighbours. Not a sonar-only fit."""
import json
from pathlib import Path
import sys

import numpy as np
from scipy.special import log_softmax

WT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(WT/'scripts'))
import height_posterior_map as hm


def decompose(sonar, stereo, start):
    """Both likelihoods are already raised to their fitted powers, in log space."""
    support = np.arange(sonar.shape[1])[None, :] >= start[:, None]
    ls = log_softmax(np.where(support, sonar, -np.inf), axis=1)
    lc = log_softmax(np.where(support, sonar + stereo, -np.inf), axis=1)
    qs, qc = np.exp(ls), np.exp(lc)
    ls = np.where(support, ls, 0.)
    lc = np.where(support, lc, 0.)
    prior_log_size = np.log(support.sum(axis=1))
    return qs, qc, (qs * ls).sum(axis=1) + prior_log_size, (qc * (lc - ls)).sum(axis=1)


def extract(d, tag):
    base = d/'fits'/f'{tag}_native'
    info = json.loads((base/'PSC.json').read_text())
    hp, _, rays, geom, _, g = hm.load_rays(d/f'{tag}_native.npz', 'file')
    with rays, np.load(base/'PSC.npz') as z:
        origins = np.concatenate([(rays['poses'] @ geom.T_base_sonar)[:, :3, 3], rays['cam_origin']])
        cols = z['cols']
        lo = hp.sensor_min_height(g, origins)[cols]
        out = {key:z[key] for key in ('shape','resolution','key_min','med','p','e')}
        for key, val in zip(('ps_med','ps_p','ps_e'), hp.summaries(np.full(g.n_h,1/g.n_h),g)):
            out[key] = np.full(g.n_cols, val[0])
        out.update(I_s=np.zeros(g.n_cols), I_c=np.zeros(g.n_cols))
        son, cam, q = z['son'], z['cam'], z['q']
        different, largest = 0, 0.
        for i in range(0,len(cols),1024):
            idx = slice(i,i+1024)
            cells = cols[idx]
            qs, qc, ison, icam = decompose(son[idx]*info['k_s_used'], cam[idx]*info['k_c_used'], lo[idx])
            # Keep PS and both information terms exactly as in V. Reproduce the
            # original normalization order for the independent float32 check.
            delta = np.abs(qc.astype(np.float32)-q[idx])
            different += int(np.count_nonzero(delta))
            largest = max(largest,float(np.max(delta)))
            support = np.arange(g.n_h)[None,:] >= lo[idx,None]
            ll = son[idx]*info["k_s_used"] + cam[idx]*info["k_c_used"]
            exact = np.stack([hp.posterior(row) for row in np.where(support,ll,-np.inf)])
            np.testing.assert_array_equal(exact.astype(np.float32),q[idx])
            out['I_s'][cells], out['I_c'][cells] = ison, icam
            for key, values in zip(('ps_med','ps_p','ps_e'), hp.summaries(qs,g)):
                out[key][cells] = values
        assert np.isfinite(out['I_s']).all() and np.isfinite(out['I_c']).all()
        print(tag, "exp(log_softmax) different entries and maximum discrepancy", different, largest)
        np.savez_compressed(base/'conditional.npz', **out)
        print(tag, len(cols), 'conditional PSC posteriors reproduced in float32')


if __name__ == '__main__':
    extract(Path(sys.argv[1]), sys.argv[2])
