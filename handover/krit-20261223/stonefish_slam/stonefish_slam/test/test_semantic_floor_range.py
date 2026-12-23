#!/usr/bin/env python3
"""표지 측정의 바닥 평면 투영 — `core/semantic.floor_bearing_range`.

두 가지를 본다. (1) 기하: 바닥의 한 점을 기울어진 소나가 재는 (빔 방위, 경사거리) 를
넣으면 그 점의 수평면 방위와 수평거리가 돌아온다. (2) `feature_extraction` 이 점에 쓰는
식과 같은 값이다 — 그 모듈은 `cv_bridge` 를 끌어와 `load_module` 로 열 수 없으므로
`_project_ranges` · `_beam_azimuths` 의 식을 여기 오라클로 다시 적는다(식이 갈리면 깨진다).
"""

import numpy as np
import pytest

REL = "stonefish_slam/core/semantic.py"
TILT = np.radians(30.0)          # config/slam.yaml sonar.sonar_tilt_deg


@pytest.fixture
def sem(load_module):
    return load_module(REL, "stonefish_slam_semantic")


def _beam_measurement(x, y, h, tilt):
    """수평 (x 전방, y 측방) · 낙차 h 의 바닥 점을 하향 틸트 tilt 의 소나가 재는 (빔 방위, 경사거리).

    센서 x 축은 수평에서 tilt 만큼 아래를 본다: x_s = x·cos(tilt) + h·sin(tilt), y_s = y.
    """
    return np.arctan2(y, x * np.cos(tilt) + h * np.sin(tilt)), np.sqrt(x * x + y * y + h * h)


def _feature_extraction_oracle(bearing, slant, h, tilt):
    """`_project_ranges`(altitude) 와 `_beam_azimuths` 를 그대로 옮긴 것."""
    proj = np.sqrt(slant * slant - h * h)
    t = np.tan(bearing)
    b = t * np.cos(tilt)
    c = t * h * np.sin(tilt) / proj
    return np.arcsin(np.clip(c / np.hypot(1.0, b), -1.0, 1.0)) + np.arctan(b), proj


@pytest.mark.parametrize("x,y,h", [(8.0, 0.0, 5.0), (8.0, 3.0, 5.0), (8.0, -3.0, 5.0),
                                   (20.0, 12.0, 6.5), (4.0, -6.0, 3.0)])
def test_floor_point_is_recovered(sem, x, y, h):
    bearing, slant = _beam_measurement(x, y, h, TILT)
    azimuth, horizontal = sem.floor_bearing_range(bearing, slant, h, TILT)
    assert horizontal == pytest.approx(np.hypot(x, y), abs=1e-9)
    assert azimuth == pytest.approx(np.arctan2(y, x), abs=1e-9)


def test_same_values_as_the_point_projection(sem):
    for bearing in np.radians([-60.0, -20.0, 0.0, 35.0, 64.0]):
        for slant, h in ((10.0, 5.0), (25.0, 6.0), (6.0, 5.5)):
            azimuth, horizontal = sem.floor_bearing_range(bearing, slant, h, TILT)
            want_az, want_h = _feature_extraction_oracle(bearing, slant, h, TILT)
            assert azimuth == pytest.approx(want_az, abs=1e-12)
            assert horizontal == pytest.approx(want_h, abs=1e-12)


def test_slant_range_overstates_the_ground_distance_by_the_documented_amount(sem):
    """틸트 30° 로 10 m 앞을 볼 때 낙차는 5 m 이고, 경사거리 그대로는 1.34 m 길다."""
    _azimuth, horizontal = sem.floor_bearing_range(0.0, 10.0, 10.0 * np.sin(TILT), TILT)
    assert 10.0 - horizontal == pytest.approx(10.0 * (1.0 - np.cos(TILT)), abs=1e-9)
    assert 1.3 < 10.0 - horizontal < 1.4


def test_left_and_right_keep_their_side(sem):
    left = sem.floor_bearing_range(np.radians(-30.0), 12.0, 5.0, TILT)
    right = sem.floor_bearing_range(np.radians(30.0), 12.0, 5.0, TILT)
    assert left[0] < 0 < right[0]
    assert left[0] == pytest.approx(-right[0]) and left[1] == pytest.approx(right[1])


def test_no_horizontal_component_gives_no_measurement(sem):
    assert sem.floor_bearing_range(0.1, 4.0, 5.0, TILT) is None
    assert sem.floor_bearing_range(0.1, 5.0, 5.0, TILT) is None


@pytest.mark.parametrize("drop", [None, 0.0, -1.0])
def test_unknown_drop_falls_back_like_the_points(sem, drop):
    """고도를 모르면 점들은 r / cos(tilt) 와 빔 방위 그대로를 쓴다(`_project_ranges` 의 물러남)."""
    azimuth, horizontal = sem.floor_bearing_range(0.3, 10.0, drop, TILT)
    assert azimuth == pytest.approx(0.3)
    assert horizontal == pytest.approx(10.0 / np.cos(TILT))
