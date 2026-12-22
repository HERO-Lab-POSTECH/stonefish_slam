"""Map metrics (stonefish_slam/eval/mapping.py) on synthetic voxel sets with known answers."""
import numpy as np
import pytest

REL = "stonefish_slam/eval/mapping.py"


@pytest.fixture
def mp(load_module):
    return load_module(REL, "eval_mapping_under_test")


def _cube(size=1.0, step=0.1, origin=(0.0, 0.0, 0.0)):
    """Voxel centres filling [origin, origin + size)^3 at `step` spacing."""
    c = (np.arange(int(round(size / step))) + 0.5) * step
    g = np.stack(np.meshgrid(c, c, c, indexing='ij'), -1).reshape(-1, 3)
    return g + np.asarray(origin)


def test_occupied_volume_counts_distinct_voxels(mp):
    pts = _cube(1.0, 0.1)                                   # 1000 voxels of 1e-3 m^3
    assert mp.occupied_volume(pts, 0.1) == pytest.approx(1.0)
    assert mp.occupied_volume(np.vstack([pts, pts]), 0.1) == pytest.approx(1.0)


@pytest.mark.parametrize("est,true,acc", [(0.9, 1.0, 0.9), (1.2, 1.0, 0.8), (2.5, 1.0, -0.5)])
def test_volume_accuracy_formula(mp, est, true, acc):
    assert mp.volume_accuracy(est, true) == pytest.approx(acc)


def test_volume_accuracy_by_box(mp):
    vox = np.vstack([_cube(1.0, 0.1), _cube(1.0, 0.1, origin=(5, 0, 0))])
    objects = [
        {'name': 'a', 'box_min': (0, 0, 0), 'box_max': (1, 1, 1), 'true_volume': 1.0},
        {'name': 'b', 'box_min': (5, 0, 0), 'box_max': (6, 1, 1), 'true_volume': 1.25},
    ]
    r = mp.volume_accuracy_by_box(vox, 0.1, objects)
    assert r['objects']['a']['accuracy'] == pytest.approx(1.0)
    assert r['objects']['b']['accuracy'] == pytest.approx(0.8)     # 1 - 0.25 / 1.25
    assert r['M1'] == pytest.approx(0.9)


def test_fscore_and_chamfer_under_a_shift(mp):
    ref = _cube(4.0, 1.0)                                    # 1 m spacing
    est = ref + np.array([0.2, 0.0, 0.0])                    # nearest neighbour stays the shifted twin
    f = mp.fscore(est, ref, 0.3)
    assert (f['precision'], f['recall'], f['fscore']) == (1.0, 1.0, 1.0)
    assert mp.fscore(est, ref, 0.1)['fscore'] == 0.0
    c = mp.chamfer(est, ref)
    assert c['est_to_ref'] == pytest.approx(0.2)
    assert c['ref_to_est'] == pytest.approx(0.2)
    assert c['chamfer'] == pytest.approx(0.2)


def test_fscore_with_missing_part(mp):
    ref = _cube(2.0, 1.0)                                    # 8 points
    est = ref[:4]                                            # half of them, exact
    f = mp.fscore(est, ref, 0.01)
    assert f['precision'] == 1.0
    assert f['recall'] == 0.5
    assert f['fscore'] == pytest.approx(2 * 0.5 / 1.5)


def test_volumetric_iou(mp):
    a = np.array([[0.5, 0.5, 0.5], [1.5, 0.5, 0.5]])         # keys (0,0,0), (1,0,0)
    b = np.array([[1.5, 0.5, 0.5], [2.5, 0.5, 0.5]])         # keys (1,0,0), (2,0,0)
    assert mp.volumetric_iou(a, b, 1.0) == pytest.approx(1 / 3)
    assert mp.volumetric_iou(a, a, 1.0) == 1.0


def test_compare_maps_keys(mp):
    ref = _cube(2.0, 0.5)
    out = mp.compare_maps(ref, ref, 0.5, taus=(0.3,))
    assert out['iou'] == 1.0
    assert out['chamfer'] == 0.0
    assert out['f@0.3']['fscore'] == 1.0


def test_bad_shape_is_rejected(mp):
    with pytest.raises(ValueError):
        mp.occupied_volume(np.zeros((4, 2)), 0.1)
