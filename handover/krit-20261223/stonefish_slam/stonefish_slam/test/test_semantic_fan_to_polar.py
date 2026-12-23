#!/usr/bin/env python3
"""부채꼴 영상의 검출을 극좌표 영상 상자로 옮기는 변환 — 역변환과 좌우 부호.

부호가 틀리면 표지 인자는 그대로 들어가면서 좌우가 뒤집힌 측정이 된다(오류도
경고도 없다). 그래서 부채꼴 영상을 **만드는 쪽의 식**(KNU `raw_to_fan`: 2차원 격자로
다시 놓고, 90° 반시계로 돌리고, 좌우를 뒤집는다 — `core/sonar_detection.FanGeometry`
가 따르는 그 식)을 여기 오라클로 다시 적어, 극좌표 영상의 한 화소가 부채꼴 영상을
거쳐 제자리로 돌아오는지 본다.
"""

import math

import numpy as np
import pytest

SEM = "stonefish_slam/core/semantic.py"
DET = "stonefish_slam/core/sonar_detection.py"

NUM_BINS, NUM_BEAMS = 500, 512
RANGE_MIN, RANGE_MAX, FOV_DEG = 0.5, 40.0, 130.0
GEOMETRY = (NUM_BINS, NUM_BEAMS, RANGE_MIN, RANGE_MAX, FOV_DEG)


@pytest.fixture
def sem(load_module):
    return load_module(SEM, "stonefish_slam_semantic")


@pytest.fixture
def fan(load_module):
    return load_module(DET, "stonefish_slam_sonar_detection").DEFAULT_FAN


def _fan_pixel_of_polar_pixel(row, col, fan):
    """극좌표 화소 (row, col) 가 KNU 부채꼴 영상에서 놓이는 (col, row).

    KNU 식: 영상을 위아래로 뒤집어(가까운 거리가 0행) 격자 z[y칸, x칸] 에 놓는다.
    x = rmin + x칸·(rmax−rmin)/(W−1), y = −yr + y칸·2yr/(H−1), 격자점은 극좌표의
    u = (θ+half)/(2half)·(빔−1), v = (r−rmin)/(rmax−rmin)·(칸−1) 을 읽는다.
    그 뒤 `fliplr(rot90(z))`: 부채꼴 행 = (W−1) − x칸, 부채꼴 열 = (H−1) − y칸.
    """
    width, height = fan.shape                       # (300, 551): W = 거리축, H = 측방축
    half = math.radians(fan.half_fov_deg)
    yr = fan.rmax_m * math.sin(half)
    r = fan.rmin_m + (NUM_BINS - 1 - row) / (NUM_BINS - 1) * (fan.rmax_m - fan.rmin_m)
    theta = col / (NUM_BEAMS - 1) * 2 * half - half
    x, y = r * math.cos(theta), r * math.sin(theta)
    x_bin = (x - fan.rmin_m) / (fan.rmax_m - fan.rmin_m) * (width - 1)
    y_bin = (y + yr) / (2 * yr) * (height - 1)
    return (height - 1) - y_bin, (width - 1) - x_bin


def test_pixel_conversion_is_the_exact_inverse(sem):
    rows, cols = np.meshgrid(np.linspace(0, NUM_BINS - 1, 7), np.linspace(0, NUM_BEAMS - 1, 9))
    bearing, rng = sem.pixel_to_bearing_range(rows, cols, *GEOMETRY)
    back_row, back_col = sem.bearing_range_to_pixel(bearing, rng, *GEOMETRY)
    np.testing.assert_allclose(back_row, rows, atol=1e-9)
    np.testing.assert_allclose(back_col, cols, atol=1e-9)


@pytest.mark.parametrize("row,col", [(120, 40), (120, 470), (350, 255.5), (60, 300), (430, 100)])
def test_polar_pixel_returns_through_the_fan_image(sem, fan, row, col):
    """극좌표 화소 → KNU 부채꼴 화소 → 이 변환 → 같은 극좌표 화소. 좌우가 뒤집히면 col 이 511 − col 로 온다."""
    fan_col, fan_row = _fan_pixel_of_polar_pixel(row, col, fan)
    x_m, y_m = fan.pixel_to_sonar_xy(fan_col, fan_row)
    x1, y1, x2, y2 = sem.beam_plane_box([x_m], [y_m], *GEOMETRY)
    assert x1 == x2 and y1 == y2
    assert abs(x1 - col) < 1e-6 and abs(y1 - row) < 1e-6


def test_starboard_side_of_the_fan_is_the_high_beam_side(sem, fan):
    """부채꼴 영상의 왼쪽 열(+y) 은 극좌표 영상의 큰 빔 번호 쪽이고, `extract_features` 점의 +y 쪽이다."""
    x_m, y_m = fan.pixel_to_sonar_xy(fan.origin_col - 100.0, 150.0)
    assert y_m > 0
    x1, _y1, _x2, _y2 = sem.beam_plane_box([x_m], [y_m], *GEOMETRY)
    assert x1 > (NUM_BEAMS - 1) / 2
    bearing, _rng = sem.pixel_to_bearing_range(0.0, x1, *GEOMETRY)
    assert bearing > 0          # extract_features: y = r·sin(bearing) > 0


def test_box_encloses_every_vertex(sem, fan):
    cols = np.array([200.0, 230.0, 230.0, 200.0])
    rows = np.array([100.0, 100.0, 140.0, 140.0])
    x_m, y_m = fan.pixel_to_sonar_xy(cols, rows)
    x1, y1, x2, y2 = sem.beam_plane_box(x_m, y_m, *GEOMETRY)
    for xv, yv in zip(x_m, y_m):
        px1, py1, _, _ = sem.beam_plane_box([xv], [yv], *GEOMETRY)
        assert x1 - 1e-9 <= px1 <= x2 + 1e-9 and y1 - 1e-9 <= py1 <= y2 + 1e-9
