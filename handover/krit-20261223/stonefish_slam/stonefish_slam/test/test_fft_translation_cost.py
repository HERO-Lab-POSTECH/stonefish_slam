# SPDX-FileCopyrightText: 2025 Seungmin Kim
#
# SPDX-License-Identifier: GPL-3.0-or-later

"""FFT 시드 병진 경로의 계산을 줄인 두 곳이 숫자를 바꾸지 않는지 고정한다.

키프레임 시간의 약 87 % 가 병진 후보(회전 가설 K = 9 마다 1044x1445 위상상관)다(krit 작업
폴더 tracks/throughput.md). 두 곳을 줄였다.

  1. 이긴 회전 가설의 위상상관을 다시 하지 않는다 — 점수를 매긴 상관면을 들고 있다가 보간만
     한다. 같은 상관을 다시 하면 같은 면이 나오므로 결과는 같고 위상상관은 K + 1 → K 번이다.
  2. 저역통과 경로는 마스크가 남기는 칸(0.5 에서 약 20 %)에서만 교차 스펙트럼을 만들고 정규화한다.
     버리는 칸은 마스크를 곱하면 어차피 0 이다. 남기는 칸의 값은 numpy 1.25 미만에서 비트 같고, 그
     이상에서는 마지막 자리가 다를 수 있다(옛 식의 피연산자 순서 탓 — 아래 첫 시험).

모듈은 패키지가 아니라 파일 경로로 불러 ROS 없는 CI 에서도 돈다.
"""
import sys
import types

import numpy as np
import pytest

# Loaded before the fixture snapshots sys.modules, so its teardown does not drop them.
sfft = pytest.importorskip("scipy.fft")
pytest.importorskip("scipy.interpolate")
pytest.importorskip("scipy.ndimage")

REL = "stonefish_slam/core/localization_fft.py"


@pytest.fixture
def fft_module(load_module):
    preexisting = set(sys.modules)
    for name in ("stonefish_slam", "stonefish_slam.utils", "stonefish_slam.utils.sonar"):
        if name not in sys.modules:
            sys.modules[name] = types.ModuleType(name)
    if "stonefish_slam.utils.sonar" not in preexisting:          # a stub of ours, not the real module
        sys.modules["stonefish_slam.utils.sonar"].OculusProperty = object
    try:
        yield load_module(REL, "localization_fft_translation_cost")
    finally:
        for name in set(sys.modules) - preexisting:
            del sys.modules[name]


def _bare(module, lowpass=0.5):
    """compute_phase_correlation 이 읽는 속성만 가진 인스턴스."""
    f = module.FFTLocalizer.__new__(module.FFTLocalizer)
    f.trans_lowpass = lowpass
    f.periodic_decomp_enable = False
    f._lp_cache = {}
    return f


def _old_surface(module, f, img1, img2):
    """고치기 전의 저역 경로 — 전체 스펙트럼에 마스크를 곱하고 전체를 정규화한다."""
    w = module._fft_workers()
    F1, F2 = sfft.fft2(img1, workers=w), sfft.fft2(img2, workers=w)
    cp = F1 * np.conj(F2)
    cp = cp * f._lowpass_mask(cp.shape)
    cps = cp / (np.abs(cp) + 1e-10)
    return np.fft.fftshift(np.abs(sfft.ifft2(cps, workers=w))), cps


def test_the_lowpass_surface_matches_the_full_product(fft_module):
    """전제 — 남기는 칸만 셈한 상관면이 옛 전체 식의 상관면과 반올림 크기 안에서 같다(직교영상 패딩 뒤 크기).

    numpy 1.25 미만(노드 이미지 numpy 1.23)에서는 비트까지 같고, 그것은 전체 녹화 재생이 판정했다
    (krit tracks/throughput.md §10). numpy 1.25 이상(CI)에서는 남기는 칸의 약 30 % 에서 마지막 자리가 다르다:
    옛 식 `F1 * np.conj(F2)` 은 큰 배열에서 numpy 가 오른쪽 임시 배열을 제자리로 다시 써 실제로는
    `conj(F2) * F1` 순서로 셈하고, 1.25 부터의 SIMD 복소 곱은 두 순서가 비트로 같지 않다(맥 numpy 1.26 에서
    옛 식 == `conj(F2) * F1`, != `F1 * conj(F2)` 를 확인). 그래서 여기서는 반올림 크기 안에서 같음을 본다.
    8 eps 는 손으로 고른 여유다(관측 최대 2.3 eps).
    """
    rng = np.random.default_rng(1)
    img1 = rng.random((1044, 1445))
    img2 = np.roll(img1, (7, -3), axis=(0, 1)) + 0.05 * rng.random((1044, 1445))
    f = _bare(fft_module)
    pcm, cps = f.compute_phase_correlation(img1, img2, return_cross_power=True,
                                           apply_periodic_decomp=False, lowpass=True)
    pcm_old, cps_old = _old_surface(fft_module, f, img1, img2)
    eps = np.finfo(np.float64).eps
    assert np.abs(pcm - pcm_old).max() <= 8 * eps * pcm_old.max()
    assert np.abs(cps - cps_old).max() <= 8 * eps          # |cps| <= 1; 버리는 칸은 둘 다 0


def test_the_lowpass_path_reads_only_the_bins_it_keeps(fft_module):
    """버리는 칸의 값은 결과에 닿지 않는다 — 거기를 NaN 으로 채워도 0 으로 채운 것과 같다.

    전체 식은 NaN × 0 = NaN 을 만들어 상관면 전체가 NaN 이 된다. 곧 버리는 칸까지 셈하고 있었다.
    """
    rng = np.random.default_rng(2)
    img1, img2 = rng.random((48, 64)), rng.random((48, 64))
    f = _bare(fft_module)
    F1 = sfft.fft2(img1)
    dropped = f._lowpass_mask(F1.shape) == 0.0
    assert dropped.any()
    nan_f1, zero_f1 = F1.copy(), F1.copy()
    nan_f1[dropped] = np.nan
    zero_f1[dropped] = 0.0
    kw = dict(apply_periodic_decomp=False, lowpass=True)
    pcm_nan = f.compute_phase_correlation(img1, img2, f1=nan_f1, **kw)
    pcm_zero = f.compute_phase_correlation(img1, img2, f1=zero_f1, **kw)
    assert np.isfinite(pcm_nan).all(), "버리는 칸을 셈에 넣고 있다"
    assert np.array_equal(pcm_nan, pcm_zero)


def test_the_unfiltered_path_is_the_full_product(fft_module):
    """저역통과가 꺼진 경로(회전 상관)는 그대로 전체 식이다 — 반올림 크기 안에서 본다.

    비트 같음으로 보지 않는 까닭: 맥 numpy 1.26(arm64)에서는 48x64 의 `F1 * np.conj(F2)` 를 같은 입력으로
    다시 셈해도 비트가 달라질 때가 있다(독립 검토: 한 프로세스 안 3000 번 중 230 번, 다시 재니 5 번. 피연산자의
    메모리 정렬을 16 바이트씩 바꿔도 같아 정렬 탓은 아니고, 원인은 밝히지 못했다). 곱 자체가 그 플랫폼에서 결정적이지
    않아 비트 같음 시험은 30 판 중 3–6 판이 실패했다. 저역 마스크를 잘못 걸면 차이는 반올림 크기를 훨씬
    넘으므로 이 시험이 보려는 것(마스크 없는 전체 식)은 그대로 잡힌다. 8 eps 는 첫 시험과 같은 여유다.
    """
    rng = np.random.default_rng(3)
    img1, img2 = rng.random((48, 64)), rng.random((48, 64))
    f = _bare(fft_module, lowpass=0.0)
    pcm = f.compute_phase_correlation(img1, img2, apply_periodic_decomp=False, lowpass=True)
    w = fft_module._fft_workers()
    F1, F2 = sfft.fft2(img1, workers=w), sfft.fft2(img2, workers=w)
    cp = F1 * np.conj(F2)
    expect = np.fft.fftshift(np.abs(sfft.ifft2(cp / (np.abs(cp) + 1e-10), workers=w)))
    eps = np.finfo(np.float64).eps
    assert np.abs(pcm - expect).max() <= 8 * eps * expect.max()


def _localizer(module, candidates):
    """실제 병진 경로를 가진 FFTLocalizer. 회전 추정과 극→직교 변환만 대체한다."""
    f = module.FFTLocalizer(
        types.SimpleNamespace(tilt_angle_deg=30.0, tilt_angle_rad=np.radians(30.0)),
        trans_erosion_iterations=2, trans_gaussian_sigma=2.0, trans_gaussian_truncate=3.0,
        dft_refinement_enable=False, periodic_decomp_enable=False,
        rotation_candidates=len(candidates), trans_lowpass=0.5, trans_clahe=False,
        trans_window='hann', verbose=False)
    f.cart_range_resolution = 0.08
    f.apply_range_min_mask = lambda img: img
    f.polar_to_cartesian = lambda img: img
    f.estimate_rotation = lambda a, b: {
        'rotation': candidates[0][0], 'peak_value': candidates[0][1],
        'variance_theta': candidates[0][2], 'success': True, 'candidates': candidates}
    return f


def _scene(seed):
    """바닥 반사처럼 흩어진 밝은 점들 — 두 번째는 몇 픽셀 옮기고 잡음을 더한 것."""
    rng = np.random.default_rng(seed)
    img = np.zeros((90, 120))
    rows, cols = rng.integers(10, 80, 60), rng.integers(10, 110, 60)
    img[rows, cols] = rng.uniform(80, 255, 60)
    img2 = np.roll(img, (3, -2), axis=(0, 1)) + rng.uniform(0, 10, img.shape)
    return img, img2


def test_the_chosen_hypothesis_is_correlated_once(fft_module):
    """후보 셋이면 위상상관 셋 — 이긴 가설을 다시 상관하지 않는다. 결과는 옛 방식과 비트 같다.

    옛 방식: 가설마다 `estimate_translation(refine=False)` 로 채점한 뒤 이긴 가설을
    `estimate_translation(refine=True)` 로 처음부터 다시 풀었다(위상상관 넷).
    """
    pytest.importorskip("cv2")
    cands = [(0.0, 0.9, 0.01), (2.0, 0.8, 0.02), (-3.0, 0.7, 0.03)]
    img1, img2 = _scene(4)

    f = _localizer(fft_module, cands)
    calls = []
    real = f.compute_phase_correlation

    def counted(*a, **k):
        calls.append(1)
        return real(*a, **k)
    f.compute_phase_correlation = counted
    out = f.estimate_transform(img1, img2)
    assert len(calls) == len(cands), f"위상상관 {len(calls)} 번 — 이긴 가설을 다시 상관했다"

    g = _localizer(fft_module, cands)                # 옛 방식으로 같은 쌍을 푼다
    prep = g.prepare_translation(img1, img2)
    best_rot, best_score = None, -np.inf
    for rot, _, _ in cands:
        score = g.estimate_translation(img1, img2, rot, refine=False, prep=prep)['peak_value']
        if score > best_score:
            best_rot, best_score = rot, score
    old = g.estimate_translation(img1, img2, best_rot, refine=True, prep=prep)
    assert out['rotation'] == best_rot  # floor_geometry: 바닥 격자 열 이동이 곧 요각(1b 가 yaw_from_bearing 을 지움)
    assert out['translation'] == old['translation']
    assert out['trans_peak'] == old['peak_value']
    assert out['covariance'][0, 0] == old['variance_x']
    assert out['covariance'][1, 1] == old['variance_y']
