"""core/learned_features.py — U6 of tracks/stereo-loop-module-design.md: what the front end does when torch, CUDA or
the weights are missing, and (quality review S7) what its extract / match hand to SuperPoint and LightGlue and
give back, checked against fake `torch` and `lightglue` modules (no model, no GPU, no network).
"""
import contextlib
import os
import sys
import types
from types import SimpleNamespace

import numpy as np
import pytest

REL = 'stonefish_slam/core/learned_features.py'
SEEN = {}


class _T:
    """A host 'tensor': an ndarray with the methods the front end calls on torch tensors."""

    def __init__(self, a):
        self.a = np.asarray(a)

    def float(self):
        return _T(self.a.astype(np.float32))

    def div(self, x):
        return _T(self.a / x)

    def to(self, device):
        return self

    def cpu(self):
        return self

    def numpy(self):
        return self.a

    def __getitem__(self, i):
        return _T(self.a[i])


class _Net:
    def __init__(self, **conf):
        self.conf = conf

    def eval(self):
        return self

    def to(self, device):
        self.device = device
        return self


class _SuperPoint(_Net):
    """extract(image (1, 1, H, W) in [0, 1], resize=) -> SEEN['n_kp'] keypoints, as upstream's dict of batched arrays."""

    def extract(self, img, resize=None):
        SEEN['extract'] = dict(shape=img.a.shape, max=float(img.a.max()), dtype=img.a.dtype, resize=resize)
        n, (h, w) = SEEN['n_kp'], img.a.shape[2:]
        return dict(keypoints=_T(np.arange(2 * n, dtype=np.float32).reshape(1, n, 2) + 0.5),
                    descriptors=_T(np.ones((1, n, 256), np.float32)),
                    image_size=_T(np.array([[w, h]], np.float32)))


class _LightGlue(_Net):
    """data['image0'], data['image1'] -> the first min(Na, Nb) keypoints matched in order, scores 0.9."""

    def __call__(self, data):
        SEEN['match'] = {k: {kk: (v.a.shape, v.a.dtype) for kk, v in data[k].items()} for k in ('image0', 'image1')}
        SEEN['match_keys'] = list(data)
        SEEN['match_first'] = data['image0']['keypoints'].a[0, :1]
        k = min(data['image0']['keypoints'].a.shape[1], data['image1']['keypoints'].a.shape[1])
        return dict(matches=[_T(np.c_[np.arange(k), np.arange(k)].astype(np.int64))],
                    scores=[_T(np.full(k, 0.9, np.float32))])


def _fake_modules(monkeypatch, cuda=True, n_kp=5):
    torch = types.ModuleType('torch')
    log, hub = {'threads': None, 'dir': None}, {}
    SEEN.clear()
    SEEN['n_kp'] = n_kp
    torch.set_num_threads = lambda n: log.update(threads=n)
    torch.cuda = SimpleNamespace(is_available=lambda: cuda)
    torch.hub = SimpleNamespace(set_dir=lambda d: hub.update(dir=d) or log.update(dir=d),
                                get_dir=lambda: hub.get('dir') or '/nonexistent/torch/hub')
    torch.device = lambda d: d
    torch.from_numpy = _T
    torch.inference_mode = contextlib.nullcontext
    lg = types.ModuleType('lightglue')
    lg.SuperPoint, lg.LightGlue = _SuperPoint, _LightGlue
    monkeypatch.setitem(sys.modules, 'torch', torch)
    monkeypatch.setitem(sys.modules, 'lightglue', lg)
    return log


def _weights(tmp_path, m, body=b'weights'):
    ck = tmp_path / 'checkpoints'
    ck.mkdir(exist_ok=True)
    (ck / m.SUPERPOINT_FILE).write_bytes(body)
    (ck / m.LIGHTGLUE_FILE).write_bytes(body + b'-lg')
    return str(tmp_path)


def _front(load_module, monkeypatch, tmp_path, n_kp=5, **kw):
    m = load_module(REL, 'learned_features_under_test')
    _fake_modules(monkeypatch, n_kp=n_kp)
    return m, m.LearnedFrontEnd(device='cuda', weights_dir=_weights(tmp_path, m), **kw)


def test_no_torch_is_an_import_error_not_a_crash_at_import_time(load_module, monkeypatch):
    m = load_module(REL, 'learned_features_under_test')             # the module itself needs neither torch nor LightGlue
    monkeypatch.setitem(sys.modules, 'torch', None)
    with pytest.raises(ImportError):
        m.LearnedFrontEnd()


def test_auto_device_without_cuda_is_refused_and_cpu_must_be_asked_for(load_module, monkeypatch, tmp_path):
    m = load_module(REL, 'learned_features_under_test')
    _fake_modules(monkeypatch, cuda=False)
    w = _weights(tmp_path, m)
    with pytest.raises(RuntimeError, match='CUDA'):
        m.LearnedFrontEnd(device='auto', weights_dir=w)
    assert m.LearnedFrontEnd(device='cpu', weights_dir=w).device == 'cpu'


def test_missing_weights_are_a_file_not_found_naming_them_and_nothing_is_downloaded(load_module, monkeypatch, tmp_path):
    m = load_module(REL, 'learned_features_under_test')
    _fake_modules(monkeypatch)
    with pytest.raises(FileNotFoundError) as e:
        m.LearnedFrontEnd(weights_dir=str(tmp_path))
    assert m.SUPERPOINT_FILE in str(e.value) and m.LIGHTGLUE_FILE in str(e.value)
    (tmp_path / 'checkpoints').mkdir()
    (tmp_path / 'checkpoints' / m.SUPERPOINT_FILE).write_bytes(b'x')
    with pytest.raises(FileNotFoundError) as e:
        m.LearnedFrontEnd(weights_dir=str(tmp_path))
    assert m.LIGHTGLUE_FILE in str(e.value) and m.SUPERPOINT_FILE not in str(e.value)


def test_a_front_end_reports_its_settings_and_a_hash_of_its_weights(load_module, monkeypatch, tmp_path):
    m = load_module(REL, 'learned_features_under_test')
    log = _fake_modules(monkeypatch)
    w = _weights(tmp_path, m)
    fe = m.LearnedFrontEnd(device='cuda', max_keypoints=1500, resize=800, weights_dir=w, torch_threads=3)
    assert log['threads'] == 3 and log['dir'] == w
    assert fe.sp.conf == dict(max_num_keypoints=1500) and fe.lg.conf == dict(features='superpoint')
    c = fe.conditions()
    assert c == dict(detector='superpoint', matcher='lightglue', max_keypoints=1500, resize=800,
                     weights=m.weights_digest([tmp_path / 'checkpoints' / m.SUPERPOINT_FILE,
                                               tmp_path / 'checkpoints' / m.LIGHTGLUE_FILE]))
    other = m.LearnedFrontEnd(device='cuda', weights_dir=_weights(tmp_path, m, b'other')).conditions()
    assert other['weights'] != c['weights']


def test_the_front_end_changes_no_process_setting_but_torchs_thread_count(load_module, monkeypatch, tmp_path):
    """Quality review S1: no cv2.setNumThreads, no OMP_NUM_THREADS — the sonar's and camera_vo's OpenCV work in the
    same process must not become single-threaded because the stereo loop is on."""
    cv2 = pytest.importorskip('cv2')
    monkeypatch.delenv('OMP_NUM_THREADS', raising=False)
    monkeypatch.setattr(cv2, 'setNumThreads', lambda n: pytest.fail('cv2.setNumThreads called'))
    m = load_module(REL, 'learned_features_under_test')
    log = _fake_modules(monkeypatch)
    m.LearnedFrontEnd(device='cuda', weights_dir=_weights(tmp_path, m), torch_threads=2)
    assert log['threads'] == 2 and 'OMP_NUM_THREADS' not in os.environ
    assert not hasattr(m, 'cv2') and 'cv_threads' not in m.LearnedFrontEnd.__init__.__code__.co_varnames


def test_extract_hands_superpoint_a_unit_range_image_at_the_configured_resize_and_returns_host_arrays(
        load_module, monkeypatch, tmp_path):
    m, fe = _front(load_module, monkeypatch, tmp_path, resize=800, n_kp=7)
    gray = np.full((48, 64), 255, np.uint8)
    f = fe.extract(gray)
    seen = SEEN['extract']
    assert seen['shape'] == (1, 1, 48, 64) and seen['max'] == 1.0 and seen['dtype'] == np.float32
    assert seen['resize'] == 800
    assert isinstance(f, m.Feats)
    assert f.kp.shape == (7, 2) and f.kp.dtype == np.float64                # keypoints: host float64 pixels
    assert f.desc.shape == (7, 256) and f.desc.dtype == np.float32
    assert f.size.dtype == np.float32 and f.size.tolist() == [64.0, 48.0]    # (width, height)
    np.testing.assert_array_equal(f.kp[0], [0.5, 1.5])


def test_match_gives_lightglue_both_images_with_the_image_size_key_and_returns_int32_pairs(
        load_module, monkeypatch, tmp_path):
    m, fe = _front(load_module, monkeypatch, tmp_path, n_kp=6)
    gray = np.zeros((48, 64), np.uint8)
    fa, fb = fe.extract(gray), fe.extract(gray)
    fb = m.Feats(fb.kp[:4], fb.desc[:4], fb.size)
    matches, scores = fe.match(fa, fb)
    assert SEEN['match_keys'] == ['image0', 'image1']
    for k, n in (('image0', 6), ('image1', 4)):
        shapes = SEEN['match'][k]
        assert set(shapes) == {'keypoints', 'descriptors', 'image_size'}, shapes     # LightGlue needs image_size
        assert shapes['keypoints'] == ((1, n, 2), np.float32) and shapes['descriptors'] == ((1, n, 256), np.float32)
        assert shapes['image_size'] == ((1, 2), np.float32)
    assert SEEN['match_first'].dtype == np.float32
    assert matches.shape == (4, 2) and matches.dtype == np.int32
    assert scores.shape == (4,) and scores.dtype == np.float32


def test_a_frame_with_no_keypoints_extracts_and_matches_to_nothing_without_an_error(load_module, monkeypatch, tmp_path):
    m, fe = _front(load_module, monkeypatch, tmp_path, n_kp=0)
    f = fe.extract(np.zeros((48, 64), np.uint8))
    assert f.kp.shape == (0, 2) and f.desc.shape == (0, 256)
    matches, scores = fe.match(f, f)
    assert matches.shape == (0, 2) and matches.dtype == np.int32 and scores.shape == (0,)


def test_the_learned_features_file_names_no_url_it_could_download_from():
    """The weights are read from disk only; the file carries no URL (the missing-weights test pins the behaviour,
    this the text). Ground-truth topics are the parametrised no-ground-truth test's."""
    import ast
    from pathlib import Path
    src = Path(__file__).resolve().parents[2] / 'stonefish_slam' / 'core' / 'learned_features.py'
    strings = {n.value for n in ast.walk(ast.parse(src.read_text())) if isinstance(n, ast.Constant)
               and isinstance(n.value, str)}
    assert not any('http' in s for s in strings), strings
