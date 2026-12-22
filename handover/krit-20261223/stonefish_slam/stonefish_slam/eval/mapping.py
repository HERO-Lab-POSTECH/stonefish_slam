"""Map metrics: the yardstick for goal 2 (PLAN §2.2).

Maps come in as arrays, not as ROS messages, so the camera, sonar and fused
maps are all scored by the same functions:

    points / voxels   (N, 3) float array of occupied-voxel centres (or surface
                      samples), metres, any common frame
    voxel_size        edge length (m) of the voxels those centres stand for

Metrics

    M1 volume accuracy   1 - |V_est - V_true| / V_true per object, then the mean
                         (project document "실제 부피 대비 추정 부피 오차"). Not clipped:
                         a value below 0 means the estimate is more than twice too big.
    F-score@tau          precision = share of estimate within tau of the reference,
                         recall = share of reference within tau of the estimate,
                         F = 2PR / (P + R)   (Knapitsch et al., Tanks and Temples, TOG 2017)
    Chamfer              mean nearest-neighbour distance each way; ``chamfer`` is the
                         average of the two directions (the variant is named because
                         papers differ — sum vs mean, squared vs not)
    volumetric IoU       |A ∩ B| / |A ∪ B| over voxel keys at one resolution

T1 (shape ground truth) passes mesh surface samples as the reference; T2 (pose
ground truth) passes the map the same mapper built from ground-truth poses —
`compare_maps` does both. Pure numpy + scipy.spatial.cKDTree.
"""
from __future__ import annotations

from typing import Dict, Iterable, Sequence

import numpy as np
from scipy.spatial import cKDTree


def _as_points(p) -> np.ndarray:
    p = np.asarray(p, dtype=float)
    if p.ndim != 2 or p.shape[1] != 3:
        raise ValueError(f"expected an (N, 3) array, got shape {p.shape}")
    return p


def voxel_keys(points, voxel_size: float) -> np.ndarray:
    """Integer voxel index of every point: floor(p / voxel_size), one row per point."""
    return np.floor(_as_points(points) / voxel_size).astype(np.int64)


def occupied_volume(voxels, voxel_size: float) -> float:
    """Volume (m^3) of the distinct voxels the points fall in."""
    keys = voxel_keys(voxels, voxel_size)
    return float(len(np.unique(keys, axis=0)) * voxel_size ** 3) if len(keys) else 0.0


def in_box(points, box_min: Sequence[float], box_max: Sequence[float]) -> np.ndarray:
    """Boolean mask of points inside an axis-aligned box (bounds inclusive)."""
    p = _as_points(points)
    return np.all((p >= np.asarray(box_min)) & (p <= np.asarray(box_max)), axis=1)


def volume_accuracy(est_volume: float, true_volume: float) -> float:
    """M1 for one object: 1 - |V_est - V_true| / V_true."""
    if true_volume <= 0:
        raise ValueError("true volume must be positive")
    return 1.0 - abs(est_volume - true_volume) / true_volume


def volume_accuracy_by_box(voxels, voxel_size: float, objects: Iterable[dict]) -> dict:
    """M1 over objects given as boxes: each object's estimated volume is the
    occupied-voxel volume inside its box.

    Args:
        voxels: (N, 3) occupied-voxel centres.
        objects: dicts with ``name``, ``box_min``, ``box_max`` (m) and
            ``true_volume`` (m^3).

    Returns:
        ``{'M1': mean, 'objects': {name: {'est_volume', 'true_volume', 'accuracy'}}}``.
    """
    per = {}
    for obj in objects:
        inside = _as_points(voxels)[in_box(voxels, obj['box_min'], obj['box_max'])]
        v = occupied_volume(inside, voxel_size) if len(inside) else 0.0
        per[obj['name']] = {'est_volume': v, 'true_volume': float(obj['true_volume']),
                            'accuracy': volume_accuracy(v, obj['true_volume'])}
    m1 = float(np.mean([o['accuracy'] for o in per.values()])) if per else float('nan')
    return {'M1': m1, 'objects': per}


def nn_distances(src, dst) -> np.ndarray:
    """Distance from every point of `src` to its nearest point of `dst`."""
    dst = _as_points(dst)
    if len(dst) == 0:
        return np.full(len(_as_points(src)), np.inf)
    return cKDTree(dst).query(_as_points(src), k=1)[0]


def fscore(est, ref, tau: float) -> Dict[str, float]:
    """Precision, recall and F-score at distance threshold `tau` (m)."""
    d_er, d_re = nn_distances(est, ref), nn_distances(ref, est)
    p = float(np.mean(d_er <= tau)) if len(d_er) else 0.0
    r = float(np.mean(d_re <= tau)) if len(d_re) else 0.0
    f = 2.0 * p * r / (p + r) if p + r > 0 else 0.0
    return {'precision': p, 'recall': r, 'fscore': f}


def chamfer(est, ref) -> Dict[str, float]:
    """Mean nearest-neighbour distance each way (m) and their average."""
    d_er, d_re = nn_distances(est, ref), nn_distances(ref, est)
    a, b = float(np.mean(d_er)), float(np.mean(d_re))
    return {'est_to_ref': a, 'ref_to_est': b, 'chamfer': 0.5 * (a + b)}


def volumetric_iou(a, b, voxel_size: float) -> float:
    """|A ∩ B| / |A ∪ B| of the voxel sets the two point sets occupy."""
    ka = {tuple(k) for k in voxel_keys(a, voxel_size)}
    kb = {tuple(k) for k in voxel_keys(b, voxel_size)}
    union = ka | kb
    return float(len(ka & kb) / len(union)) if union else float('nan')


def compare_maps(est, ref, voxel_size: float, taus: Sequence[float] = (0.3, 0.5, 1.0)) -> dict:
    """Every shape metric of one map against a reference map or surface sample.

    T1: ``ref`` = ground-truth surface samples. T2: ``ref`` = the map the same
    mapper built from ground-truth poses (evaluation only).
    """
    out = {'n_est': int(len(_as_points(est))), 'n_ref': int(len(_as_points(ref))),
           'iou': volumetric_iou(est, ref, voxel_size), **chamfer(est, ref)}
    for tau in taus:
        out[f'f@{tau:g}'] = fscore(est, ref, tau)
    return out
