import numpy as np

PB = [(0.5, 0.6), (0.6, 0.7), (0.7, 0.8), (0.8, 0.9), (0.9, 1.0 + 1e-12)]


def score(t, p, e, ts, R):
    shown = R & np.isfinite(p) & (p >= 0.5)
    r = dict(cells=int(R.sum()), shown=int(shown.sum()), coverage=float(shown.sum() / R.sum()))
    if not shown.any():
        return r
    err = np.abs(t[shown] - ts[shown])
    zref = float(ts[shown].max())
    hit = err <= 0.3
    r.update(acc3=float(1 - err.sum() / (zref - ts[shown]).sum()), MAE=float(err.mean()), hit=float(hit.mean()),
             mean_p=float(p[shown].mean()), abs_err_p50=float(np.median(err)), abs_err_p90=float(np.percentile(err, 90)),
             signed_p50_up=float(np.median(ts[shown] - t[shown])))
    r['acc3_predicted'] = float(1 - e[shown].sum() / (float(t[shown].max()) - t[shown]).sum())
    rel = {}
    for lo, hi in PB:
        m = (p[shown] >= lo) & (p[shown] < hi)
        if m.any():
            mp = float(p[shown][m].mean())
            n = int(m.sum())
            rel[f'{lo:.1f}-{min(hi, 1):.1f}'] = dict(n=n, mean_p=mp, hit=float(hit[m].mean()),
                                                     two_se=float(2 * np.sqrt(mp * (1 - mp) / n)))
    r['reliability'] = rel
    return r


