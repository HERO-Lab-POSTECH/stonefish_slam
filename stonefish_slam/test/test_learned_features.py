"""core/learned_features.py — U6 of tracks/stereo-loop-module-design.md: what the front end does when torch, CUDA or
the weights are missing, checked against fake `torch` and `lightglue` modules (no model, no GPU, no network).
"""
import os
import sys
import types
from types import SimpleNamespace

import pytest

pytest.importorskip('cv2')

REL ='stonefish_slam/core/learned_features.py'


class _Net:
    def __init__(self, **conf):
        self.conf = conf

    def eval(self):
        return self

    def to(self, device):
        self.device = device
        return self


@pytest.fixture(autouse=True)
def _omp_threads_unset(monkeypatch):
    """The front end sets OMP_NUM_THREADS when unset; start unset and give the process its value back."""
    monkeypatch.setenv('OMP_NUM_THREADS', 'keep')
    monkeypatch.delenv('OMP_NUM_THREADS')


def _fake_modules(monkeypatch, cuda=True):
    torch = types.ModuleType('torch')
    log, hub = {'threads': None, 'dir': None}, {}
    torch.set_num_threads = lambda n: log.update(threads=n)
    torch.cuda = SimpleNamespace(is_available=lambda: cuda)
    torch.hub = SimpleNamespace(set_dir=lambda d: hub.update(dir=d) or log.update(dir=d),
                                get_dir=lambda: hub.get('dir') or '/nonexistent/torch/hub')
    torch.device = lambda d: d
    lg = types.ModuleType('lightglue')
    lg.SuperPoint, lg.LightGlue = _Net, _Net
    monkeypatch.setitem(sys.modules, 'torch', torch)
    monkeypatch.setitem(sys.modules, 'lightglue', lg)
    return log


def _weights(tmp_path, m, body=b'weights'):
    ck = tmp_path / 'checkpoints'
    ck.mkdir(exist_ok=True)
    (ck / m.SUPERPOINT_FILE).write_bytes(body)
    (ck / m.LIGHTGLUE_FILE).write_bytes(body + b'-lg')
    return str(tmp_path)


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
    assert log['threads'] == 3 and log['dir'] == w and os.environ['OMP_NUM_THREADS'] == '1'
    assert fe.sp.conf == dict(max_num_keypoints=1500) and fe.lg.conf == dict(features='superpoint')
    c = fe.conditions()
    assert c == dict(detector='superpoint', matcher='lightglue', max_keypoints=1500, resize=800,
                     weights=m.weights_digest([tmp_path / 'checkpoints' / m.SUPERPOINT_FILE,
                                               tmp_path / 'checkpoints' / m.LIGHTGLUE_FILE]))
    other = m.LearnedFrontEnd(device='cuda', weights_dir=_weights(tmp_path, m, b'other')).conditions()
    assert other['weights'] != c['weights']


def test_the_learned_features_file_names_no_ground_truth_and_no_download():
    """The file reads no ground-truth topic, and the only network it could touch (torch.hub download) is avoided by
    checking the weight files first."""
    import ast
    from pathlib import Path
    src = Path(__file__).resolve().parents[2] / 'stonefish_slam' / 'core' / 'learned_features.py'
    strings = {n.value for n in ast.walk(ast.parse(src.read_text())) if isinstance(n, ast.Constant)
               and isinstance(n.value, str)}
    assert not any('http' in s or 'odometry' in s for s in strings), strings
