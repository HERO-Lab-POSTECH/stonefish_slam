# 매핑(2D·3D OctoMap)

stonefish_slam의 매핑은 소나 극좌표 이미지를 두 가지 표현으로 누적한다. 2D 점유 그리드(`mapping_2d.py`)는 polar→cartesian 변환 후 `world_ned`로 정렬해 overlay max()로 덮어 쌓고, 3D OctoMap(`mapping_3d.py` + `ray_processor.cpp` + `octree_mapping.cpp`)은 ray별 DDA traversal로 free space를 비우고 hit voxel을 점유로 갱신한다. 이 페이지는 두 경로의 알고리즘, 3가지 OctoMap 업데이트법(`log_odds`/`weighted_avg`/`iwlo`), IWLO 가중 수식, 그리고 P4a 버그 수정을 설명한다. 파라미터 기본값은 [파라미터 레퍼런스](../parameters/mapping.md)를 참조한다.

## 2D 점유 그리드 (`mapping_2d.py`)

2D 매핑은 소나 극좌표 이미지를 cartesian 평면에 누적해 top-down 점유 이미지를 만든다. 처리 순서는 polar→cartesian 변환(`cv2.remap`, 변환 맵 캐시), sonar frame 정렬, `world_ned`로의 변환(소나 틸트 고려), keyframe pose 기준 재정렬, 그리고 overlay max()로 기존 맵 위에 덮어 쌓는 단계로 이어진다. 결과 맵은 `0.1` m/pixel 해상도의 `4000×4000` 픽셀 그리드로, 실제 `400×400` m 영역을 표현한다. Stonefish 시뮬레이터의 진실 반사율(ground-truth reflectivity)을 입력으로 사용한다.

```mermaid
flowchart TD
    A["소나 polar 이미지(512×500)"] --> B["polar→cartesian(cv2.remap 캐시)"]
    B --> C["sonar frame 정렬"]
    C --> D["world_ned 변환(틸트 고려)"]
    D --> E["keyframe pose 재정렬"]
    E --> F["overlay max() 누적"]
    F --> G["map_2d_image(0.1 m/px, 400×400m)"]
```

overlay 누적은 max() 연산이므로 한 셀에 여러 관측이 들어오면 더 강한 반사가 보존된다. 관련 파라미터는 `map_2d_resolution`(`0.1`), `map_size`(`[4000,4000]`), `map_update_interval`(`1`), `intensity_threshold`(`10`)이다.

## 3D OctoMap (`mapping_3d.py`)

키프레임의 소나 극좌표 영상 한 장을 3D 점유 격자(OctoMap)의 증거로 바꾼다. 실행 경로는 C++ 확장이다(`cpp/ray_processor.cpp` + 관측 모형 `cpp/cell_model.h` + `cpp/octree_mapping.cpp`, `use_cpp_backend`=true, `use_cpp_ray_processor`=true).

### 관측 모형 (C++ 경로)

영상 한 장은 복셀 하나에 증거를 **많아야 한 번** 준다. 시야를 둘러싼 복셀 상자를 돌며 복셀마다 다음 둘 가운데 하나를 정한다.

- **빈 칸(miss)**: 복셀을 3×3×3 작은 칸으로 나누고, 작은 칸 중심이 「그 빔의 첫 반사보다 가까운 곳」(영상의 빈 부분)에 있으면 본 것으로 적는다. 적은 것은 영상 사이에 OR 로 쌓이고 줄지 않는다(`RayProcessor` 의 `free_cover_`, 복셀당 27비트). 빈 증거 `log_odds_free` 는 **지금까지 합쳐 27 개가 모두 찼고, 이 영상이 그 가운데 하나라도 비었다고 본** 복셀에 한 번 준다. 따라서 27 개가 다 차기 전에는 깎이지 않고, 한 번 다 찬 복셀은 그 뒤로 작은 칸 하나만 다시 보여도 빈 증거를 받는다. 빈 증거가 먼저다 — 그 영상에서 복셀 중심이 반사 화소에 놓여 있어도 반사 증거는 주지 않는다.

    !!! warning "잘못 다 찬 덮개는 되돌릴 길이 없다"
        표면을 품은 복셀의 아래쪽 작은 칸은 자세가 정확하면 「비었다」 로 적히지 않는다. 자세 오차 · 거리 칸 반올림 · 빔 수직 가장자리에서 늦게 잡히는 첫 반사 때문에 한 번씩 잘못 적힌 것이 쌓여 27 개가 다 차면, 그 복셀은 이후 빈 증거만 받고 반사 증거는 버려진다(표면이 한 칸 깊게 읽히는 쪽). B64 고정 입력에서 이렇게 버려진 반사는 반사 후보의 1.0 % 였다. 그것이 표면에 몰려 있는지는 재지 않았다.
- **반사(return)**: 복셀 중심이 세기 문턱(`intensity_threshold`)을 넘는 화소에 떨어지면 반사 증거를 준다. 소나는 수직 방향(개구 `vertical_fov`)을 가리지 못하므로 그 화소의 반사는 같은 방위 · 거리의 수직 호 위 어느 복셀에서 왔는지 모른다. 그래서 호의 다른 복셀들이 그 반사를 설명할 가능성만큼 증거를 줄인다:

\[ \mathrm{LR}_i = \frac{1-(1-p_{fa})(1-p_d)\,Q_i}{1-(1-p_{fa})\,Q_i}, \qquad Q_i=\prod_{j\ne i}\bigl(1-p_d\,p_j\bigr) \]

  \(p_j\) 는 호의 다른 복셀 j 의 점유 확률로, 옥트리에 저장된 증거에 복셀 하나의 사전 점유 확률 \(p_0\) = `voxel_resolution` ÷ `range_max` 를 얹어 읽는다(한 번도 관측하지 않은 복셀은 \(p_0\)). \(p_d\), \(p_{fa}\) 는 새 설정이 아니라 두 증분에서 나온다: 호에 후보가 하나뿐일 때 빈 증거가 `log_odds_free`, 반사 증거가 `log_odds_occupied` 가 되도록 \(p_d = 1-e^{\texttt{log\_odds\_free}}\), \(p_{fa} = p_d/(e^{\texttt{log\_odds\_occupied}}-1+p_d)\).
- 첫 반사보다 먼 화소도 문턱을 넘으면 반사 증거를 준다. 첫 반사 뒤의 **문턱을 못 넘는** 화소(그림자)에 중심이 떨어진 복셀은 증거를 받지 않는다. 반사가 하나도 없는 빔은 최대 거리까지 빈 것으로 읽는다.
- 두 증거 모두 거리 가중 \(e^{-\lambda r/r_{max}}\)(`use_range_weighting`, `lambda_decay`)을 곱한 뒤 옥트리에 넘긴다. 갱신법(`update_method`)과 `adaptive_update` 는 옥트리 쪽에서 그대로 적용된다 — 처음 보는 복셀의 양의 증거는 `adaptive_max_ratio` 만큼만 들어간다.

방위는 `bearing_step`(`4`) 개마다 하나를 쓴다(512 → 128). OctoMap 은 `map_3d_voxel_size`(`0.3` m), 읽기 문턱 `min_probability`(`0.7`).

!!! warning "저장된 확률은 보정된 확률이 아니다"
    옥트리에 쌓이는 값은 사전 대비 증거다. 수직 호의 모호성은 풀리지 않으므로 「0.7 이상」 은 「반사가 지지했고 빈 것으로 확인되지 않은 복셀」 이라는 뜻이다. 기본 설정(`adaptive_update` 켬, `log_odds_occupied` 2.0)에서는 영상 한 장의 반사만으로 `min_probability` 0.7 을 넘지 않는다(증거 한 번 2.0 × 처음 보는 복셀 보호 0.3 = 0.6, 확률 0.65).

### 지도에 넣는 자세

키프레임 자세는 `SonarMapping3D.keyframe_pose_dict` 가 만든다: x · y · 요는 SLAM 의 2D 자세, z · 롤 · 피치는 키프레임의 3D 자세(`Keyframe.pose3`, 소나 시각의 항법 자세)에서 읽고 회전은 \(R_z(\text{yaw})R_y(\text{pitch})R_x(\text{roll})\) 이다. 기울기 1° 를 빼면 소나가 본 점이 거리 × 0.017 만큼 어긋난다 — 6–12 m 에서 0.1–0.2 m, 40 m 에서 0.7 m. 의미 표지 역투영(`label_voxels_from_keyframe`)도 같은 자세를 쓴다.

### 지도를 비울 때

`free_cover_` 는 지도의 일부다. 옥트리를 비우는 곳(`_reset_map_if_frame_limit`)에서 `clear_free_cover()` 를 함께 부른다.

!!! warning "Python 경로는 다른 모형이다"
    C++ 확장이 없거나 꺼져 있으면 `mapping_3d.py` 의 Python 광선 경로로 떨어지는데, 이 경로는 **옮겨지지 않았다**: 광선마다 점을 뿌리는 예전 모형(DDA 로 빈 공간, 수직 Gaussian 가중 `enable_gaussian_weighting` · `gaussian_sigma_factor`, 방위 전파 `enable_propagation` · `propagation_radius` · `propagation_sigma`)이다. 두 경로가 만드는 지도는 다르고 채점한 것은 C++ 경로뿐이다. Python 경로로 떨어지면 시작할 때 경고를 한 번 찍는다(`PYTHON_RAY_PATH_NOTE`). CONVENTIONS §2.9 의 「fallback 동기화」 는 이 모듈에서 지켜지지 않은 상태다. `update_method: weighted_avg` 는 C++ 모형이 지원하지 않는다(저장 값을 로그 오즈 증거로 읽는데 그 방식은 세기 평균을 저장한다 — 시작 때 경고). C++ 광선 처리기가 읽는 설정은 `range_*`, `vertical_fov`, `horizontal_fov`, `log_odds_occupied`, `log_odds_free`, `use_range_weighting`, `lambda_decay`, `voxel_resolution`, `bearing_step`, `intensity_threshold`, `update_method` 이고 위 Gaussian · 전파 키는 읽지 않는다. 시작 때 찍히는 `[Backend]` 의 `running:` 줄이 실제로 도는 옥트리와 모형 이름이다(`requested:` 줄은 설정 값).

모형 안에 설정이 아닌 값으로 박혀 있는 것: 작은 칸 3×3×3(0.3 m 복셀 · 0.079 m 거리 칸에 맞춘 값, 복셀 크기를 따라가지 않음), 시야 상자를 잡는 표본 65 × 9 와 여유 ±1 복셀, 수직 호를 세는 표본 간격 0.5 복셀.

## 업데이트법 3종 비교

OctoMap voxel의 점유 확률 갱신은 `update_method` 파라미터로 선택하며 세 가지 방식이 있다. 기본값은 `iwlo`이다.

| 방법 | 갱신식 | 강도(intensity) 반영 | 특징 |
|:---|:---|:---|:---|
| `log_odds` | \( L_{new} = L_{old} + \Delta L \) | 무시 | 고전적 OctoMap 확률론적 갱신. 강도 정보를 쓰지 않음 |
| `weighted_avg` | EMA(지수이동평균) | intensity 가중 | intensity로 가중한 이동평균 누적 |
| `iwlo` | \( L_{new} = L_{old} + \Delta L \cdot w(I) \cdot \alpha(n) \) | intensity 가중 + 관찰 감쇠 | P4 신규. 강도 가중과 학습률 감쇠를 결합 |

log-odds clamp 범위는 업데이트법마다 별도 config로 정의된다. IWLO는 `[-20, 10]`(`log_odds_min`=`-20.0`, `log_odds_max`=`10.0`)로 clamp한다.

## IWLO (Intensity-Weighted Log-Odds)

IWLO는 P4에서 추가된 기본 업데이트법으로, log-odds 증분 \( \Delta L \)에 두 개의 보정 인자를 곱한다. 강도 가중 \( w(I) \)와 관찰 횟수 감쇠 \( \alpha(n) \)이다.

\[ L_{new} = L_{old} + \Delta L \cdot w(I) \cdot \alpha(n) \]

강도 가중 \( w(I) \)는 sigmoid 함수로, 강도가 중심값을 넘으면 0.5보다 커진다(강한 echo → 1.0에 근접). 실제 구현(`ray_processor.cpp:429-434`)은 다음과 같다:

\[ w(I) = \frac{1}{1 + e^{-x}}, \qquad x = \frac{I - I_{mid}}{\text{sharpness}\cdot\text{scale}} \]

여기서 sigmoid의 중심 \( I_{mid} = \)`intensity_max`\(/2 = 127.5\), 스케일 \(\text{scale} = \)`intensity_max`\(/5 = 51.0\)이다. `sharpness`(`0.1`)는 **분모**에 들어가 작을수록 전이가 급격해진다. 별도의 `intensity_threshold`(`35`)는 이 가중과 무관하게 관찰을 채택할지 거르는 하한이다.

관찰 감쇠 \( \alpha(n) \)은 같은 voxel을 여러 번 관찰할수록 갱신 폭을 줄이는 학습률 감쇠로, 첫 관찰에서는 1.0, 관찰이 누적될수록 `min_alpha`(`0.3`)로 수렴한다:

\[ \alpha(n) = \text{min\_alpha} + (1 - \text{min\_alpha}) \cdot \exp(-\text{decay} \cdot n) \]

여기서 `decay_rate`(`0.1`)는 감쇠율이다. IWLO 전용 log-odds 상수는 `log_odds_occupied`(`2.0`), `log_odds_free`(`-6.0`, strong clearing)로, free 갱신이 occupied보다 강하게 적용되어 빈 공간을 빠르게 비운다.

!!! tip "IWLO를 쓰는 이유"
    `log_odds`는 강도를 무시하므로 약한 반사와 강한 반사를 동일하게 취급한다. IWLO는 \( w(I) \)로 강한 echo에 더 큰 신뢰를 부여하고, \( \alpha(n) \)으로 충분히 관찰된 voxel의 과도한 누적을 억제한다. adaptive 갱신(`adaptive_update`=true, `adaptive_threshold`=`0.5`, `adaptive_max_ratio`=`0.3`)도 함께 동작한다.

## P4a 버그 수정

P4a에서 3D 매핑 경로의 두 가지 좌표/스케일 버그가 수정되었다.

| 버그 | 수정 전 | 수정 후 | 효과 |
|:---|:---|:---|:---|
| octree leaf 크기 | resolution의 2× | `resolution + 1e-9`(≤resolution) | voxel이 의도한 해상도(`0.3` m)로 생성됨 |
| DDA traversal 시작점 | voxel corner | voxel center | ray가 셀 모서리가 아닌 중심을 통과해 bias 제거 |

!!! warning "버그 수정의 동작 변경 영향"
    이 두 수정은 매핑 결과를 의도적으로 바꾼다. octree leaf 2×→1× 수정으로 voxel이 더 촘촘해지고, DDA corner→center 수정으로 ray traversal 경로가 달라진다. 따라서 P4a 이전 맵과 직접 비교하면 동일하지 않다. 이 변경이 v0.4.0이 minor bump인 이유 중 하나다(의도적 동작 변경).

## 관련 페이지

- 파라미터 기본값 전체: [파라미터 레퍼런스](../parameters/mapping.md)
