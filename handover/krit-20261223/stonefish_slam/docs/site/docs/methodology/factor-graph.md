# 팩터 그래프(GTSAM)

이 페이지는 stonefish_slam이 GTSAM 팩터 그래프로 키프레임 포즈를 추정하는 방식 — 변수(`Pose2`), 4종 팩터(prior/odometry/ICP/loop closure), ISAM2 증분 최적화, 노이즈 모델, robust Cauchy 커널, PCM(Pairwise Consistency Maximization) 루프 검증 — 을 설명한다. 구현은 `core/factor_graph.py`와 `core/slam.py`에 있다.

## 그래프 구조 개요

SLAM 백엔드는 키프레임마다 하나의 변수 노드(`Pose2`, 평면 \((x, y, \theta)\))를 추가하고, 그 변수를 이웃 변수와 연결하는 팩터(제약)를 더한다. 변수가 추정 대상이고, 팩터는 측정값과 그 불확실성을 표현한다. 최적화는 ISAM2(`gtsam.ISAM2.update`)로 증분 수행된다.

```mermaid
flowchart LR
    X0(("Pose2 x0"))
    X1(("Pose2 x1"))
    X2(("Pose2 x2"))
    Xk(("Pose2 xk"))
    P["prior factor"] --> X0
    X0 -- "odometry / ICP" --> X1
    X1 -- "odometry / ICP" --> X2
    X2 -. "..." .-> Xk
    Xk -- "loop closure (robust)" --> X0
```

| 요소 | GTSAM 타입 | 추가 함수 | 근거 |
|-----|-----------|----------|------|
| 변수 | `Pose2` (keyframe) | — | factor_graph.py |
| prior 팩터 | `PriorFactorPose2` | `add_prior_factor` | factor_graph.py |
| odometry 팩터 | `BetweenFactorPose2` | `add_odometry_factor` | factor_graph.py |
| ICP 팩터 | `BetweenFactorPose2` | `add_icp_factor` | factor_graph.py |
| loop closure 팩터 | `BetweenFactorPose2` + `noiseModel.Robust` | `add_icp_factor`(robust) | factor_graph.py |
| 최적화 | `ISAM2.update` | `optimize` | factor_graph.py |

## 변수: Pose2 키프레임

각 변수는 평면 포즈 `Pose2` \((x, y, \theta)\)이며, 키프레임이 생성될 때마다 그래프에 추가된다. 키프레임 생성 조건은 `slam.yaml`에 정의되어 있다(`keyframe_duration` 1.0s, `keyframe_translation` 1.0m, `keyframe_rotation` 0.174533rad = 10°). 자세한 키프레임 결정 파라미터는 [localization-graph.md](../parameters/localization-graph.md)를 참조하라.

## 4종 팩터

### prior 팩터 (PriorFactorPose2)

그래프의 첫 변수를 고정하기 위한 절대 제약이다. `add_prior_factor`가 `PriorFactorPose2`를 추가한다. 노이즈는 `slam_prior_noise`([0.1, 0.1, 0.01], 각각 \(x_m, y_m, \theta_{rad}\))로 ICP와 함께 가장 타이트하다.

### odometry 팩터 (BetweenFactorPose2)

연속한 두 키프레임 사이의 상대 변환을 표현한다. `add_odometry_factor`가 `BetweenFactorPose2`를 추가한다. 노이즈는 `slam_odom_noise`([0.2, 0.2, 0.02])로 prior보다 느슨하다. odometry 팩터는 robust 처리하지 않는다(non-robust).

### ICP 팩터 (BetweenFactorPose2)

스캔 매칭(SSM, Sequential Scan Matching)으로 추정한 상대 변환을 표현한다. `add_icp_factor`가 `BetweenFactorPose2`를 추가하며, 노이즈는 `slam_icp_noise`([0.1, 0.1, 0.01])이다. SSM ICP 팩터는 robust 처리하지 않는다.

### loop closure 팩터 (robust)

오래 떨어진 키프레임 사이를 다시 잇는 루프 클로저 제약이다. 루프 모듈(`core/loop_closure.py`)이 후보를 찾고, `add_icp_factor`에 robust 옵션을 주어 `gtsam.noiseModel.Robust(Cauchy, base)`로 감싼 `BetweenFactorPose2`를 추가한다. **robust 커널은 루프 클로저 팩터에만 적용**되며, SSM/odometry 팩터는 non-robust로 둔다.

!!! note "어느 팩터가 robust인가"
    prior · odometry · SSM ICP 팩터는 모두 non-robust(`Diagonal.Sigmas`)다. robust Cauchy 커널은 루프 클로저 팩터에만 붙는다. 루프 클로저가 거짓 매칭일 가능성이 가장 크기 때문이다.

## 노이즈 모델 (Diagonal.Sigmas)

세 종류의 비-robust 팩터는 모두 대각 가우시안 노이즈 모델을 쓴다. 구현은 `gtsam.noiseModel.Diagonal.Sigmas(Point3(*noise))` 형태이며 slam.py:114-123에 있다. 시그마 벡터는 \((\sigma_x, \sigma_y, \sigma_\theta)\) 순서로, 앞 두 성분은 미터, 세 번째는 라디안이다.

| 노이즈 모델 | 파라미터 | 기본값 \((\sigma_x, \sigma_y, \sigma_\theta)\) | 적용 팩터 |
|-----------|---------|--------------------------------------------|----------|
| prior | `slam_prior_noise` | `[0.1, 0.1, 0.01]` | `PriorFactorPose2` |
| odometry | `slam_odom_noise` | `[0.2, 0.2, 0.02]` | odometry `BetweenFactorPose2` |
| ICP | `slam_icp_noise` | `[0.1, 0.1, 0.01]` | SSM ICP `BetweenFactorPose2` |

시그마가 작을수록 해당 측정을 더 신뢰한다. prior와 ICP가 가장 타이트하고, odometry가 상대적으로 느슨하다. 파라미터 정의 위치와 변경 영향은 [localization-graph.md](../parameters/localization-graph.md)를 참조하라.

## ISAM2 증분 최적화

새 변수와 팩터를 그래프에 더한 뒤 `gtsam.ISAM2.update`를 호출해 증분 최적화한다. 전체 그래프를 매번 처음부터 다시 푸는 대신, 영향을 받는 부분만 갱신하므로 키프레임이 누적되어도 비용이 완만하게 증가한다.

## Robust Cauchy 커널 (P4c)

루프 클로저 팩터의 잔차를 down-weight하기 위해 Cauchy M-estimator를 사용한다. 표준 가우시안 노이즈 모델 위에 robust 래퍼를 씌운 형태다:

\[
\text{Robust}\big(\text{Cauchy}(c),\ \text{base}\big)
\]

Cauchy 커널의 가중치 함수는 잔차 크기 \(x\)에 대해 다음과 같다:

\[
w(x) = \frac{1}{1 + \left(\dfrac{x}{c}\right)^2}
\]

여기서 \(c\)는 `slam_loop_robust_c`(기본 3.0, factor_graph.py:51의 `robust_loop_c` 기본값과 동일)다. \(c = 3.0\)일 때 잔차가 \(3\sigma\)인 지점에서 가중치는 다음과 같다:

\[
w(3) = \frac{1}{1 + (3/3)^2} = \frac{1}{2} \approx 0.5
\]

즉 \(3\sigma\) 거짓 매칭은 가중치 약 0.5로 절반만 반영된다. 이는 완전 기각(weight 0)이 아니라 down-weight로, 측정을 부드럽게 깎아내는 방식이다.

!!! tip "slam_loop_robust_c 조정"
    `slam_loop_robust_c`(기본 `3.0`)를 키우면 더 큰 잔차까지 신뢰하므로 거짓 루프에 둔감해지고, 줄이면 작은 불일치도 강하게 깎아 보수적이 된다. 이 커널은 루프 클로저 팩터에만 적용되므로, SSM/odometry 추정에는 영향이 없다.

!!! warning "robust는 PCM 통과 이후의 안전망"
    Cauchy 커널은 거짓 루프를 그래프에 넣은 뒤 그 영향을 줄이는 부드러운 방어선이다. 거짓 루프를 애초에 거르는 1차 방어선은 아래의 PCM이다. 두 메커니즘은 보완 관계로, robust 커널 하나만으로 큰 outlier 루프를 막을 수 없다.

## PCM: Pairwise Consistency Maximization

루프 후보를 그래프에 넣기 전에, 후보들끼리 서로 기하학적으로 일관되는지 검사해 거짓 루프를 거른다. `core/loop_closure.py` 가 수행한다(`run_pcm`).

PCM은 검증을 통과한 후보를 창에 모아 쌍별 consistency 를 잰다:

- 창 크기 = `loop.pcm_window`(20, `slam.yaml`). 실제 창은 max(이 값, k × `loop.source_frames`)다.
- 쌍 consistency 판정 = 두 루프의 측정 공분산과 두 경로 공분산을 모두 쓴 카이제곱 검정, 수준 `loop.confidence`(0.99, 자유도 3).
- 수용 조건 = 서로 consistent 한 후보의 최대 clique 가 k 개 이상. k 는 창과 신뢰수준에서 유도한다 — C(창, k)(1−신뢰수준)^k ≤ 1−신뢰수준 을 만족하는 가장 작은 k(기본 3). 같은 소스 데이터를 공유하는 연속 키프레임의 루프는 독립이 아니라서 창은 k × `source_frames` 보다 작아지지 않는다.

```mermaid
flowchart TD
    A["루프 후보<br/>(겹침 · 귀무 검정 · 카이제곱 검증 통과)"] --> B["창에 누적<br/>(loop.pcm_window)"]
    B --> C["쌍별 consistency 카이제곱 검정<br/>(loop.confidence)"]
    C --> D{"최대 clique<br/>≥ 유도된 k?"}
    D -- "예" --> E["loop closure 팩터 추가<br/>(robust Cauchy)"]
    D -- "아니오" --> F["후보는 창에 남아 기다린다"]
```

!!! warning "창은 k 를 정한다"
    `loop.pcm_window` 를 키우면 k 가 오르고(창 50 이면 k = 4) 수용이 깐깐해진다. 파라미터 표는 [localization-graph.md](../parameters/localization-graph.md) 에 있다.

## 루프 모듈 ↔ 팩터 그래프 흐름 정리

`LoopClosure.on_keyframe` 은 키프레임마다 호출된다. 적격한 과거 키프레임과 `loop.source_frames` 개 통합 클라우드를 정합해 후보를 만들고, 검증을 통과한 후보가 PCM 을 통과하면 robust Cauchy 커널을 씌운 `BetweenFactorPose2` 로 그래프에 들어가 ISAM2 가 증분 최적화한다. 인자를 넣다 예외가 나면 이미 넣은 인자를 되돌려, 같은 후보가 다음 PCM 에서 두 번 들어가지 않게 한다.

## 관련 페이지

- [localization-graph.md](../parameters/localization-graph.md) — 키프레임·노이즈·루프·PCM 파라미터 전체 레퍼런스
