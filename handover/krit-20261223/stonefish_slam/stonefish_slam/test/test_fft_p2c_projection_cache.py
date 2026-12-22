"""FFT 직교변환 캐시는 투영 규약과 고도가 바뀌면 다시 지어져야 한다.

`polar_to_cartesian` 은 cv2.remap 사상표를 한 번 짓고 `p2c_cache` 에 넣는다.
사상표는 경사거리 r 을 어떤 좌표로 그릴지(`oculus.projection`)와, altitude
모드에서는 고도 h 에 통째로 의존한다. 키 비교 없이 재사용하면 고도가 바뀐 뒤에도
옛 사상표로 remap 해 픽셀 거리와 `cart_range_resolution` 이 어긋나고, 그 결과가
그대로 병진(m)이 된다 — 조용히 틀린다.

같은 결함군의 mapping_2d 쪽 가드는 test_mapping_2d_p2c_cache.py 에 있다.
"""
import sys
import types

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

REL = "stonefish_slam/core/localization_fft.py"


@pytest.fixture
def localizer(load_module):
    """polar_to_cartesian 이 읽는 속성만 가진 FFTLocalizer."""
    preexisting = set(sys.modules)
    for name in ("stonefish_slam", "stonefish_slam.utils", "stonefish_slam.utils.sonar"):
        if name not in sys.modules:
            sys.modules[name] = types.ModuleType(name)
    sys.modules["stonefish_slam.utils.sonar"].OculusProperty = object
    try:
        module = load_module(REL, "localization_fft_p2c")

        def make(projection="legacy", altitude=None, tilt_deg=30.0):
            f = module.FFTLocalizer.__new__(module.FFTLocalizer)
            f.verbose = False
            f.p2c_cache = None
            f.cart_range_resolution = None
            f.oculus = types.SimpleNamespace(
                range_max=40.0,
                horizontal_fov=np.radians(130.0),
                tilt_angle_rad=np.radians(tilt_deg),
                projection=projection,
                altitude_m=altitude,
            )
            return f

        yield make
    finally:
        for name in set(sys.modules) - preexisting:
            del sys.modules[name]


def _polar(rows=100, cols=64):
    img = np.zeros((rows, cols), dtype=np.uint8)
    img[rows // 2, cols // 2] = 255
    return img


def test_projection_change_rebuilds_the_maps(localizer):
    """legacy 와 inv_cos_tilt 는 직교영상 크기부터 달라야 한다."""
    f = localizer("legacy")
    legacy = f.polar_to_cartesian(_polar())
    f.oculus.projection = "inv_cos_tilt"
    inv = f.polar_to_cartesian(_polar())
    assert inv.shape[0] > legacy.shape[0], (
        f"투영을 바꿨는데 사상표가 그대로다 (legacy {legacy.shape} → inv {inv.shape})"
    )
    # C = r/cos(tau) 대 r·cos(tau) 이므로 세로 길이 비는 1/cos²(tau)
    assert inv.shape[0] / legacy.shape[0] == pytest.approx(
        1.0 / np.cos(np.radians(30.0)) ** 2, rel=0.02)


def test_altitude_change_rebuilds_the_maps(localizer):
    """고도가 달라지면 사상표도 달라져야 한다 — 캐시 키에 고도가 들어 있다."""
    f = localizer("altitude", altitude=4.0)
    shallow = f.polar_to_cartesian(_polar())
    f.oculus.altitude_m = 20.0
    deep = f.polar_to_cartesian(_polar())
    assert deep.shape[0] < shallow.shape[0], (
        f"고도를 {4.0}→{20.0} m 로 바꿨는데 직교영상 크기가 그대로다 "
        f"({shallow.shape} → {deep.shape})"
    )


def test_the_same_altitude_reuses_the_cache(localizer):
    """같은 고도면 사상표를 다시 짓지 않는다."""
    f = localizer("altitude", altitude=4.55)
    f.polar_to_cartesian(_polar())
    first = f.p2c_cache["map_x"]
    f.oculus.altitude_m = 4.55
    f.polar_to_cartesian(_polar())
    assert f.p2c_cache["map_x"] is first, "같은 고도로 사상표를 다시 지었다"


@pytest.mark.parametrize("before", [4.88, 5.12])
def test_the_tables_depend_on_the_altitude_not_on_the_keyframe_before(localizer, before):
    """같은 고도 4.99 m 는 앞 키프레임의 고도와 상관없이 같은 표를 받는다.

    예전 키는 0.25 m 칸 번호였고 표는 그 칸에 처음 들어온 고도로 지었다 — 4.88 · 4.99 · 5.12 는
    같은 칸이라 4.99 가 4.88 이나 5.12 의 표를 썼다(krit tracks/sonar-tilt-geometry.md 11, 노드 순서로
    다시 돌리면 로그의 FFT 시드를 85–88 % 쌍에서 0.01° 안으로 재현하고, 쌍마다 새로 돌리면 65–68 % 다).
    직교영상(`polar_to_cartesian`)과 회전의 바닥 극격자(`_floor_polar_maps`) 둘 다다.
    """
    fresh = localizer("altitude", altitude=4.99)
    fresh.p2f_cache = None
    want_c = fresh.polar_to_cartesian(_polar())
    want_f = fresh._floor_polar_maps((100, 64), 4.99)["map_x"]

    f = localizer("altitude", altitude=before)
    f.p2f_cache = None
    f.polar_to_cartesian(_polar())
    f._floor_polar_maps((100, 64), before)
    f.oculus.altitude_m = 4.99
    got_c = f.polar_to_cartesian(_polar())
    got_f = f._floor_polar_maps((100, 64), 4.99)["map_x"]
    assert got_c.shape == want_c.shape and np.array_equal(got_c, want_c), "직교영상 표가 앞 고도에 따라 다르다"
    assert got_f.shape == want_f.shape and np.array_equal(got_f, want_f), "바닥 극격자 표가 앞 고도에 따라 다르다"


def test_altitude_without_altimeter_falls_back_to_inv_cos_tilt(localizer):
    """고도계 값이 없으면 점군과 같은 inv_cos_tilt 로 물러나야 한다.

    `feature_extraction._project_range` 는 altitude 모드에서 고도가 없으면
    ``range_m * self._inv_cos_tilt`` 를 낸다. 여기가 legacy(r·cos tau)로
    떨어지면 시드는 0.866 배, 점군은 1.155 배라 tau=30° 에서 1.333 배가
    어긋난 채 로그는 proj=altitude 라고 정직하게 찍힌다 — 조용히 틀린다.
    """
    f = localizer("inv_cos_tilt")
    expected = f.polar_to_cartesian(_polar()).shape

    f = localizer("altitude", altitude=None)
    actual = f.polar_to_cartesian(_polar()).shape

    assert actual == expected, (
        f"고도계 없는 altitude 가 inv_cos_tilt {expected} 가 아니라 {actual} 로 갔다"
    )
