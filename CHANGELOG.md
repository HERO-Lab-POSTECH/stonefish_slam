# Changelog

All notable changes to this project will be documented in this file.

## [Unreleased]

### Changed

- **키프레임 선택을 처리 시간에서 뗌 — 같은 입력이면 같은 키프레임 · 같은 루프 (`fix/run-spread`, 12-08 밤,
  `tracks/spread.md`)**. 통합 판 코드를 같은 편향 bag · 같은 낮은 부하로 두 번씩 돌리니 두 판이 첫 키프레임부터
  다른 프레임을 골라(키프레임 시각 공통 377 중 39, 382 중 68) 넣은 소나 루프가 18 · 8, 10 · 12 개였다. 같은
  덤프의 오프라인 재생은 비트 같다 — 루프 모듈의 무작위는 원인이 아니다. 원인 셋:
  - `filter.skip` 이 **받은 순서 번호** 다섯째 프레임만 특징을 뽑아, 받기 전에 프레임 하나가 사라지면 그 뒤
    키프레임 후보 전체가 밀렸다. → `filter.skip` 삭제(`slam.yaml` 5 · `real_bag_overrides.yaml` 2, 단독
    `feature_extraction_node` 선언도). 키프레임 판정(`Localization.is_keyframe(frame, last)`)을 **모든** 짝지은
    프레임에서 항법 자세로 먼저 하고, 고른 프레임만 특징을 뽑는다(점이 없으면 다음 프레임이 다시 후보). 기준은
    마지막으로 **고른** 키프레임이고 그래프는 읽지 않는다.
  - 키프레임 처리(FFT · 순차 정합 · 그래프 · 루프 · 지도 · 발행)가 소나 콜백 안에서 돌아, 그동안 읽기
    대기열(KEEP_LAST 20 = 1.1 s)이 넘쳐 판마다 270–1040 프레임이 다른 자리에서 사라졌고, 짝짓기 대기열(20 개)도
    66–74 개를 버렸다. → 처리를 자기 콜백 그룹(`keyframe_group`, 가드 조건 `_process_next_keyframe`)으로 옮겨
    소나 콜백은 짝짓기 · 판정 · 대기열 넣기만 한다. 실행기 스레드 3. 추정의 입력 셋(소나 · 항법 · 고도) 구독은
    RELIABLE · KEEP_ALL — 처리를 뗀 뒤에도 BEST_EFFORT 빈 구독자는 부하 4 에서 2593 프레임 중 3–5 를 놓쳤고
    RELIABLE 은 0(256 kB 영상의 조각 유실). 쓰는 원천은 모두 RELIABLE 을 낸다(시뮬 · 평가 bag 기록, QoS 기록 없는
    bag 의 `ros2 bag play` 기본, DR 노드 기본). BEST_EFFORT 원천은 맞물리지 않는다(ROS 2 가 incompatible QoS 경고).
    DR 노드의 DVL(전 KEEP_LAST 10) · IMU 구독도 같은 까닭으로 RELIABLE · KEEP_ALL — 부하 아래 DR 이 판마다 달랐다
    (같은 bag 의 DR 평균 0.262 대 1 CPU 0.249 m). 압력(깊이, 2D 결과에 안 들어감)은 그대로. `SonarNavPairer` 의
    개수 상한 `max_pending`(과 파라미터 `sync_queue_size`, v2.7 1000)을 항법 기록 지평(30 s, stamp)으로 바꿈 —
    DR 의 IMU 짝짓기(200)도 같은 규칙.
  - 고도는 그 순간 마지막에 받은 값을 썼다. → 표본을 stamp 와 함께 쌓고(항법 그룹에서 받음) 프레임마다 그 stamp
    이하 최신 표본을 쓴다(`_altitude_at`). 키프레임 처리(FFT · 루프 자국 · 계측 줄)는 키프레임이 실어 온 고도만 읽는다.
    그래도 그 표본이 **아직 도착하지 않았으면** 더 묵은 표본이 들어갔다(12-09: 1 CPU 판이 0.5 s 묵은 5.15 m 대
    5.08 m → FFT 시드 2 mm → 루프 z 수 cm; 같은 설정 4 CPU 두 판도 부하가 오른 판에서 갈림). → 짝지은 프레임은
    그 stamp 이하 표본이 더 올 수 없을 때 순서대로 나간다(`_release_paired_frames` · `_altitude_settled`, 소나 콜백
    스레드). 기준은 고도계 **메시지**(값이 무효여도)의 최신 stamp 다. 그 stamp 가 프레임 stamp 이상이면 나간다 —
    기동 때 첫 메시지도 기다린다. 무효 메시지(바닥 못 잡음)는 기다림을 풀고, 투영에는 마지막 유효 고도를 쓴다.
    고도계가 항법 기록 지평(30 s) 내내 — 마지막 메시지부터, 하나도 없었으면 항법 첫 표본부터 — 아무 메시지도
    내지 않았을 때만 마지막 유효 표본(없으면 없음)으로 놓는다. 새 상수 없음. 이 30 s 는 항법 기록 길이를 **빌린**
    값이지 끊김 길이에서 끌어낸 값이 아니고, 고도계가 다시 말하는 순간 근처의 프레임은 판마다 다를 수 있다(놓는
    순간이 스레드 시점에 달림, 검토 탐침 p2 의 3: 7–14 프레임). 먼저 둔 「평소 최대 lag + 주기를 넘으면 멈춘 것으로 봄」
    규칙(321b14b)은 지웠다 — 전달이 평소보다 늦은 순간 묵은 표본을 다시 넣었다(12-09 4 CPU · 1 CPU 판에서 0.46–2.27 s).
    **비용**: 끊김 동안 메시지를 아예 안 내는 고도계면 보정이 최대 30 s 늦게 실린다(항법 속도 출력은 그대로).
    평가 끊김 bag 은 고도가 계속 오고, 실기 드라이버가 끊김 중 무효 값을 내는지는 확인하지 않았다. 업그레이드 길
    (운영자 판단): 드라이버 상태 신호나 DR 의 DVL 유효성으로 그런 끊김에서 곧바로 놓기. `NavInbox.newest_ns`(항법 자료 시각)
    추가, `[INSTR] sync` 에 `alt_waiting` · `alt_stalled` · `alt_stall_wait_max` 를 붙임.
  - 함께: 의미 탐지 구독과 `camera_vo` 구독을 키프레임 그룹으로(그래프 · 버퍼를 한 스레드만 만짐, 둘 다 기본 꺼짐).
    `[INSTR] sync` 는 고른 순간의 값으로 처리 시작에 찍히고 `sel_lag`(고를 때 노드 시계 − stamp) · `kf_wait`(대기열에서
    기다린 s) · `kf_queue` 를 붙인다(`queue=` 칸은 빠짐). `[INSTR] counters` 의 `feat_frames` 는 이제 특징을 뽑은
    후보 프레임 수다.
  - 동작 차이: 키프레임이 5 프레임 격자가 아니라 조건을 처음 만족한 프레임이 된다. `mapping-only` 모드도 같은
    움직임 판정을 쓴다(12-09 고침 전에는 판정이 없어 18 Hz 모든 프레임 = 전의 다섯 배). 부하가 실시간을 넘으면
    프레임을 버리는 대신 키프레임 대기열이 길어진다(출력은 항법 속도 그대로, 보정이 늦게 실림; 실기 한도는 운영자
    판단, `ponytail`). 종료 때 대기열에 남은 키프레임은 처리하지 않는다 — `scripts/run_v2_7_scenario.sh` 는
    대기열이 빈 뒤에 멈춘다(12-09).
  - `scripts/fake_detection_publisher.py` 의 설명은 아직 `filter.skip` 을 말한다(고치지 않음).
  - **독립 검토(42d61eb, 「고친 뒤 병합」) 뒤 고침, 12-09.** 고치기 전에 실패하는 시험을 먼저 썼다(새 시험 16 개:
    15 개는 42d61eb 에서 실패, 1 개는 리눅스 전용 스크립트 시험; 바꾼 기존 시험 2 개도 42d61eb 에서 실패).
    - 시간 되돌림(같은 bag 을 노드 재시작 없이 다시 틂, 시뮬 리셋): 짝짓기 대기열의 넘침 규칙이 머리 프레임을
      **가장 새 프레임**과만 견줘, 앞 판 끝의 프레임이 머리에 남으면 다음 판은 한 프레임도 안 나갔다(탐침 p1:
      0/1000), 한 시간 뒤 stamp 프레임 하나가 뒤를 다 막았다(p4: 100/1001). 고도계는 `stamp <= 본 것` 을 다 버려
      새 판 프레임이 앞 판 고도를 받았다(p2 의 5: 546/546). → `PoseBuffer` 와 같은 규칙(전체 기록보다 뒤의 stamp 가
      둘 연속, 둘째가 더 새것 — 빈틈 없는 스트림에서 같고, 빈틈 뒤에는 PoseBuffer 는 남은 가장 오래된 표본 ·
      StreamClock 은 30 s 시간 창으로 재서 갈릴 수 있음)을 `StreamClock`(lignav.py) 으로 묶어 `NavInbox` 의 항법 자료 시각과 고도계에 씀;
      되돌림이면 고도 이력을 비움. 항법이 되돌면 짝짓기 대기 프레임을 버림(`dropped_timeback`), 고도 대기 중
      항법 최신보다 지평 넘게 앞선 프레임도 버림(`alt_dropped_timeback`). 들어온 소나 stamp 와 지평 넘게 떨어진
      대기 프레임은 양방향으로 버림(`dropped_overflow`). 뒤: p1 999/1000(점프 전 첫 프레임은 항법 둘째 표본 앞이라
      `dropped_old`), p4 1000/1001, 60 s 판 되돌림 1087/1091 이 새 판 고도 · 앞 판 고도 0(되돌림을 알기 전의
      몇 프레임은 고도 없음 — 그 수는 고도계 지연 · 스레드 시점에 달려 닫힘 확인 탐침에서 3–14, 이 판은 4). 소나
      stamp 한 장이 지평 넘게 과거로 튀면 그 순간 기다리던 프레임을 버린다(양방향 버림의 대가, 탐침 1000 → 994/1000). **한계**: 기록 지평(30 s)보다 짧은 되돌림(시작 30 s 안의 리셋, 30 s 이하 bag 다시
      틀기)은 `PoseBuffer` 처럼 늦은 메시지로 보고 옛 최신을 넘을 때까지 무시한다 — p2 의 5(30 s 판)는 그대로
      546/546(`ponytail`, 올릴 길: 원천의 리셋 신호).
    - 기동: 고도계 메시지가 아직 하나도 없으면 프레임이 곧바로 나가, 첫 프레임들의 고도가 스레드 시점에 달렸다
      (p2 의 2: 8 프레임). → 첫 메시지도 기다리고, 하나도 없으면 항법 첫 표본부터 지평(30 s)으로 끝냄. 고도계가
      없는 판은 첫 30 s 만큼 한 번 늦게 나가고, 그동안 `/slam/pose` · `/slam/odom` 도 나오지 않는다(항법 속도
      출력은 첫 키프레임 전에는 아무것도 내지 않음). 뒤: p2 의 2 0 프레임(t ≥ 10 s 전체).
    - 「최신 stamp + 관측 최단 간격」 절 삭제: 다음 stamp 의 상한이 아니다 — 들쭉날쭉한 stamp 에서 판이 갈렸다
      (p2 의 1 · p3: 3 프레임). 뒤 0. 녹화 끝에서는 이 절이 고도계 마지막 stamp 뒤 프레임을 놓아 주던 것이라,
      항법 · 고도계 메시지가 소나 그룹의 가드 조건(`_input_arrived`)을 깨워 짝짓기 · 놓기를 하게 함 — 마지막 소나
      프레임 뒤에 온 메시지로도 대기 프레임이 나간다. 단 고도계의 마지막 메시지보다 뒤 stamp 의 프레임은 나가지
      않는다(항법도 끝나 30 s 침묵 판정이 오지 않음, 판마다 같은 0–4 장 — 닫힘 확인 사소 1). 아래 `fx1c-r1` 의
      마지막 키프레임이 나가는 것도 그 stamp 가 녹화의 마지막 고도계 stamp 이하일 때다. 실제 판에서 난 일: 1 CPU `fx1c-r1`(42d61eb)이 4 CPU 판의
      마지막 키프레임(413 번째, 고를 때 짝짓기 대기 5)을 고르지 못했다 — 고른 412 개는 다 처리됐고(대기열 문제
      아님), 그 프레임이 흐름 끝에서 짝짓기나 고도 대기에 남았다. 시험(재생 끝, 항법 0.3 s · 고도계 0.5 s 늦음):
      남는 프레임 42d61eb 7 · 깨우기 없이 11 → 0.
    - `mapping-only` 움직임 판정: `is_keyframe` 를 모듈 함수로 꺼내(`Localization.is_keyframe` 은 그대로 부름)
      설정값 묶음(`keyframe_criteria`)으로 모든 모드에서 판정.
    - 종료: 대기 키프레임을 버리지 않게 스크립트가 마지막 `kf_queue=0` 과 `DRAIN_QUIET`(15 s, 옛 고정 배수 값) 동안
      새 키프레임 없음을 기다린 뒤 SIGINT(`DRAIN_TIMEOUT` 600 s). 노드 쪽 배수보다 단순: 노드가 하려면 SIGINT 를
      rclpy 에게서 넘겨받고 `ros2 launch` 의 SIGTERM 격상 전에 끝내야 한다. 서버 실주행 묶음(sp_run · camcov)은 자기
      멈춤을 쓴다 — 이 고침에 안 걸림. 기다리는 동안 노드가 죽거나 launch 가 끝나면 그 자리에서 실패한다(키프레임이
      남은 채 죽으면 `kf_queue=0` 이 오지 않아 `DRAIN_TIMEOUT` 을 다 기다렸다 — 닫힘 확인 사소 5, 시험
      `test_the_drain_fails_at_once_when_a_node_dies`).
    - stamp 0 고도계: 시간 되돌림 처리로 안 고쳐짐(같은 stamp 는 늦은 메시지) — `StreamClock` 이 경고를 한 번
      남기고 첫 값에 머문다(`ponytail`). 압력(DR 의 마지막 압력, BEST_EFFORT)은 이 갈래 밖 — 고치지 않음.
      `feature_extraction_node` 는 이제 모든 프레임에 CFAR(다섯 배); 쓰는 곳은 단독 launch 뿐이라 `ponytail` 만.
    - 입력 원천 수: 첫 키프레임(slam) · 첫 DR 걸음에서 소나 · 항법 · 고도 · IMU · DVL(· 압력)의 발행자 수와 이
      구독이 붙을 수 있는 수를 `[INSTR] inputs` 로 한 번 남김(`utils/topics.py publisher_counts`; 기동 직후엔 bag
      재생기가 아직 안 떠서 첫 키프레임에). 신뢰성 파라미터화는 운영자 판단 — 안 함.
    - 판정된 판의 수치(P5‴ 등)는 그 SHA(42d61eb)의 결과다 — 이 고침으로 다시 재지 않았다.
  - 시험: 새 `test_keyframe_choice.py`(특징이 앞서 받은 프레임 수와 무관 · 사이 프레임이 빠져도 같은 키프레임 ·
    소나 경로가 그래프에 닿지 않음 · 처리 그룹 · 가드 조건이 대기열을 순서대로 비움 · 고도 stamp 조회 · 처리 쪽은
    키프레임 고도만 · 늦게 오는 고도 표본을 기다림 · 평소보다 늦은 고도에도 묵은 표본 0 · 무효 고도 메시지는
    기다림을 풀고 마지막 유효 값 · 조용한 고도계는 다시 올 때까지 또는 지평까지 · 고도계 메시지가 없으면 지평 한 번
    기다린 뒤 감),
    `test_lignav.py` · `test_dead_reckoning_imu_pairing.py`(개수 → stamp 지평),
    `test_sync_pairing.py`(입력 셋 RELIABLE · KEEP_ALL · 파라미터 없음), `test_nav_rate_output.py`(그룹 둘 · 스레드 셋).
  - 카메라 루프(PR #34)와 합칠 때(`fix/run-spread-on-camera`):
    - 카메라 소스 `camera_loop.keyframe(...)` 은 키프레임 처리(`_process_keyframe`) 안, 루프 시도 바로 앞에 둔다.
    - 고도는 PR #34 의 `self.altitude_m`(그 순간 최신 도착값)이 아니라 키프레임 stamp 의 고도 `frame.altitude` 를 넘긴다. 소나 특징이 투영된 그 값이고, 조감도 축척이 여기에 달린다.
    - 실행기 스레드는 콜백 그룹마다 하나씩 3, 카메라가 켜지면 4 다(카메라 영상 전용 그룹).
    - `SonarNavPairer.pose_at` 은 이제 키프레임 처리 스레드에서 불린다. 그래서 항법 기록을 쓰는 `add_nav` 와 lock 을 나눈다.
    - 키프레임 처리가 항법 기록(30 s)보다 늦으면 그 키프레임의 영상은 자세를 못 찾는다(`no_pose`, ponytail).
    - 시험:
      - `test_lignav.py`: 읽는 도중 들어온 항법을 막음. lock 없이는 실패한다.
      - `test_keyframe_choice.py`: 카메라 소스가 `frame.altitude` 를 받음.
      - `test_nav_rate_output.py`: 스레드 3 / 4.
      - 카메라 시험의 `SonarNavPairer(..., max_pending=10)` 는 지운 인자라 뺐다.

### Removed

- **옛 루프 탐색(NSSM)과 옛 PCM 큐 삭제 — 새 루프 모듈로 바꿈 (통합 판 12-08, 운영자 승인 「지울것들 지워도 돼」 ·
  「루프는 켜야하지 않겠나」)**. 문은 `loop.enable` 하나이고 기본은 켬이다(아래 Added 첫 줄).
  - 코드: `SLAMNode.add_nonsequential_scan_matching`, `Localization.initialize_nonsequential_scan_matching`(SHGO 전역
    탐색 — numpy 전역 난수를 써서 재생을 비결정적으로 만들던 것)과 `nssm_params`, `FactorGraph` 의 `nssm_queue` ·
    `_trim_nssm_queue` · `add_loop_closure` · `verify_pcm` · `inflate_loop_cov` · `pcm_queue_size` · `min_pcm` ·
    `loop_along_sigma_scale` · `last_clique_size` · `last_pcm_rows`, `update_graph` 의 「대기 루프가 있으면 전체 갱신」
    분기(새 모듈은 루프를 넣은 뒤 모든 키프레임을 스스로 갱신한다). `find_cliques` · `create_robust_full_noise_model`
    · `robust_loop_c`(`slam_loop_robust_c`)는 새 모듈이 쓰므로 남김. SSM 의 SHGO 초기화는 그대로.
  - 파라미터: `nssm.*` 여덟 · `pcm_queue_size` · `min_pcm` · `slam_loop_along_sigma_scale`. 계수 줄의
    `nssm_attempted` · `nssm_init_ok` · `nssm_icp_ok` 와 `[INSTR] loop src=…` · `[INSTR] pcm` 줄도 함께 — 새 모듈은
    시도마다 `[LOOP]` 한 줄, 키프레임마다 `[INSTR] loop` 계수 줄을 남긴다. `pcm_accepted` 는 새 모듈이 센다.
  - 시험: `test_localization_nssm_bounds.py` · `test_loop_cov_inflation.py`, `test_factor_graph.py` 의
    `add_loop_closure` · `verify_pcm` · NSSM 큐 시험 여섯.
  - 근거: 평가 녹화 라이브 재생에서 옛 탐색이 받은 루프의 69–91 % 가 정답에서 1 m 넘게 어긋났다(A-r1 182 중 125,
    B-r1 89 중 81, 평가 전용). 실 bag 프로파일은 `nssm.cov_samples: 0` 이라 PCM 이 어떤 쌍도 견주지 못해 루프를
    받을 수 없었다.

- **옛 경로와 쓰이지 않던 스위치 삭제 (통합 판 12-08, 운영자 승인 「지울것들 지워도 돼」)** — 기본 동작은 그대로다.
  어떤 프로파일(`slam.yaml` · `real_bag_overrides.yaml` · `v2_7_scenario_overrides.yaml` · `sim_eval_fusion.yaml`)도
  아래 삭제 값을 기본과 다르게 설정하지 않아 **프로파일 동작 변경은 없다**(`sim_eval_fusion.yaml` 은 기본과 같은 세 줄만 걷음).
  - **교체 경로**: `ssm.fuse_odometry` 삭제. ICP 가 항법을 대체하는 분기(새 포즈를 target * ICP 로 넣던 `else`)가 없어지고
    융합(ICP 인자 + 항법 인자, 새 포즈는 항법 예측에서 시작)만 남는다.
  - **고정 ICP 노이즈 · 점-점 Hessian**: `ssm.icp_covariance`(fixed · point_to_point · point_to_line) 삭제 — 그래프는
    점-선 공분산만 쓴다. 점-점 Hessian 은 선택지에서만 빠지고 `[INSTR] kf` 의 `h` 칸(평가 도구가 읽는다)에는 남는다.
  - **고정 항법 노이즈**: `odom_covariance`(fixed · random_walk) 삭제 — 항법 증분 공분산은 메시지 공분산 또는
    `odom_noise_density`뿐이다. `odom_noise_density` 는 이제 항상 양수 셋이어야 한다(검증). `odom_heading_sigma` 가
    random_walk 를 요구하던 검사도 걷음.
  - **쓰이지 않던 스위치 셋**: `mapping.pose_source`(와 `DeadReckoningPoseView` · `mapping_keyframes` · 런치 인자
    `mapping_pose_source`), `mapping_2d.fusion_mode`(와 `SonarMapping2D` 의 max 분기 · 런치 인자 `map_fusion_2d`),
    `sonar.effective_range_max`(와 `utils/sonar.py` 의 `effective_range_geometry` · `crop_far_rows`, 특징 추출의 자르기,
    semantic 결합 금지 검사, 런치 인자 `effective_range`). `launch/slam.launch.py` 의 `PARAM_ARGS` 와
    `scripts/run_v2_7_scenario.sh` 의 `EFFECTIVE_RANGE` · `MAP_FUSION_2D` · `MAPPING_POSE_SOURCE` 도 걷음.
  - 시험: `test_effective_range.py` · `test_dead_reckoning_pose_view.py` 삭제, `test_mapping_2d_accumulation.py` 의 max 융합 시험
    넷 삭제, `test_fusion_default.py` · `test_scan_match_fusion.py` 는 삭제된 값 확인을 걷고 남은 배선(ICP 뒤 항법 인자가 새 포즈를 넣음)만 확인.
    `P4_FLAGS.md` 의 max 중복 셀 · 행→거리 모형 두 항목도 그 기능과 함께 걷음.
  - **지우지 못한 것**: `slam_odom_noise` · `slam_icp_noise` — 인자 노이즈 선택은 사라졌으나 이 두 값은 기본 경로에서 다른 역할로
    쓰인다(SSM 전역 초기화 탐색 창과 비용 척도, 빈 구간의 항법 모델, 점-선 공분산 퇴화 시 대체, SSM 표본 공분산 하한(`ssm.cov_samples` > 0)과 공분산 없는 ICP 인자의 모델).
    지우려면 그 역할을 새로 설계해야 해 기본 동작이 바뀐다. `yaml` 주석에 역할을 적음. 3D 지도의 파이썬 폴백도 그대로 —
    파이썬 경로를 고정하는 시험 다섯 파일이 확장 없이도 도는 시험이라 지우면 확장 없는 환경의 시험이 깨진다.

### Fixed

- **지도 부피 M1b 의 지도 해저면을 문서대로 굴림공으로 (채점 결함, 점수가 내려감 — lead 결정 12-08 「정직한 숫자가 먼저」)**
  (`eval/map_reference.seabed_from_top`). 문서(모듈 docstring, cam-b 설계 §4.1)는 「그 반경의 공이 표면 아래에서 굴러
  닿는 곳」 이라 적었으나 코드는 평평한 원판(최소 · 최대 필터)이었다. 원판은 기울기 · 굴곡을 못 따라가 평가 세계의 해저면
  (15 m 안에서 0.9 m 오르내림) 아래로 약 1 voxel 가라앉았고, **완벽한 voxel 지도를 0.64 로 매겼다**(정확한 해저면이면
  0.88, box_flat −0.03). 이제 반경 7.5 m(설계 §4.1 에서 결과 전에 정한 값 그대로, 새 매개변수 없음)의 구면 구조 요소로 연다.
  같은 완벽 지도가 0.82 다.
  - **점수 변화(fused 지도, 기지물 9 개 M1b 평균, 옛 → 새)**: A-r1 정답 자세 0.767 → 0.623 · 융합 SLAM 0.756 → 0.646,
    B-r1 0.792 → 0.756 · 0.773 → 0.707, A-r2 0.804 → 0.606 · 0.791 → 0.616(A-r2 의 SLAM 자세는 융합을 끈 판). 옛 값은 원판의 가라앉음이 지도 쪽 치우침
    (A 경로: 먼 스테레오 깊이 퍼짐으로 해저면 판 윗면이 1 voxel 높음, B 경로: 소나 빈 공간 증거가 둥근 물체 꼭대기를 깎아
    1 voxel 낮음)을 메운 값이었다. 지도 쪽 치우침은 다음 일이다(지도 다시 짓기 필요).
  - **M1b 의 두 한계를 docstring 에 적음**: (1) 2.5D — 칸마다 지도 꼭대기에서 지도 해저면까지 채우므로, 밑이 빈 물체
    (누운 관 · 구 · 누운 드럼)는 완벽한 지도도 크게 잡는다. 완벽 지도 상한은 이 해저면으로 0.82–0.85, 정확한 해저면으로
    0.87–0.89(칸 0.1–0.3 m), 구는 0.68–0.82. (2) 기지물과 지도의 대응은 정답 발자국(칸 중심이 물체 아래인 칸)으로 한다 —
    알려진 위치 · 모양이 칸을 고르고, 지도를 분할하지 않는다. 추정은 정답 높이를 읽지 않는다.
  - **한 장면 메시만 주는 평가(`evaluate --mesh`, 보관 bag)는 정답 해저면도 이 함수로 구하므로 정답 자체가 크게 바뀐다 —
    옛 `--mesh` 결과와 견줄 수 없다.** 공은 구조물 밑에서 반경 − √(반경² − w²)(w: 가장 가까운 해저면 칸까지 거리)만큼
    오르므로, 넓은 구조물일수록 참 부피가 준다. 보관 cam-b 명령(infrastructure 메시, 배율 1.5, 영역 ±7.5 m, 0.3 m
    격자)에서 구조물 17 → 8 개, 참 부피 합 147.9 → 47.9 m³, 가장 큰 구조물 129.0 m³(558 칸) → 37.7 m³(203 칸), 그 밑
    해저면이 최대 3.41 m 오름(독립 검토 12-08 측정). 정답과 추정이 같은 정의를 쓰므로 M1b 자체는 일관되나, cam-b 의
    `maps_1hz*` · `maps_smoke*` · `decomp_v1/v2` 등 옛 `--mesh` 결과는 다시 낼 수 없다.
  - **`--seabed-radius` 의 뜻도 바뀜**: 작은 반경은 이제 물체 안으로 깎아 든다(반경 2 m 면 폭 2 m 물체 밑에서 0.27 m
    오름, 원판은 0). 보관 `cam-b/new_a-r1/eval_center_r2.0_terraintruth` 는 같은 인자로 다시 낼 수 없다.
  - 시험: `test_perfect_map_on_undulating_seabed_scores_the_column_fill_ceiling` — 평가 세계만큼 굴곡진 합성 해저면에
    기지물 다섯, 완벽 voxel 지도의 M1b 가 정확한 해저면 상한(0.85)에서 0.07 안(0.81)이고 원판이면 0.15 넘게 떨어짐(0.63)을
    확인한다. 다음 채점 결함이 여기서 드러난다. `test_box_on_flat_seabed_volume_and_split` 는 공의 성질(상자 밖 해저면은
    그대로, 상자 밑은 활꼴 높이 안에서만 오름)로 고침.

### Added

- **자이로 나침반 돌리기 — 방위 편향 Θ 를 루프 전에 배움 (`feat/heading-bias-gyro`, 12-15, krit `tracks/cov-consistency-v2.md`
  §20–§23 · `cov-consistency.md` §4.16 · §4.17)**. 편향 상태(아래 항목)는 Θ 를 루프에서만 배워서, 첫 긴 루프 전에는 사전
  그대로(σ 0.30°)였다. 나침반 편차는 지자기 오차라 자이로에 안 보인다 — 키프레임 사이 「AHRS 방위 증분 − 자이로 적분 요
  증분」 이 편차의 변화와 자이로 자신의 오차의 합이므로 (B, C) 를 루프 없이 배울 수 있다. `heading_bias.gyro`(기본 false —
  끄면 IMU 를 구독하지 않고 아무것도 만들지 않아 모든 결과가 전과 같다, 비트까지; `heading_bias.enable` 필요) 하나로 켠다.
  - 새 모듈 `core/gyro_swing.py`: 별도 선형 가우스 칼만 필터(Joseph 꼴)가 y_k = h_k − G_k = ℓ_k + B sin h_k + C cos h_k + n_k 로
    (B, C) 를 배우고, 키프레임마다 그 주변 정보 증분 (ΔΛ, Δη) 을 `LinearContainerFactor(HessianFactor)` 로 Θ 에 넣는다
    (d 행은 0 — d 는 그래프 사전만). 넣은 인자의 합 = 필터의 주변이다. 자세 방위 사슬은 바꾸지 않는다.
  - 잡음 모형: IMU 틈은 브라운 다리 적분 분산 v_i = q_i Δ_i³/12 + σ_w² Δ_i²/2(손 문턱 없음), 자이로 바이어스는 FI200P
    0.5°/h 사전의 무작위 걸음(한 시간에 그만큼 퍼짐 — 걸음 세기는 가정). 상수마다 출처 등급(규격 · 데이터 · 가정)을 주석에 둠.
    자이로 척도 계수는 상태가 아니다(연 출처에 값이 없음).
  - `HessianFactor` 상수항 결함 고침: 상수항 0 이면 인자 오차가 최소 밖에서 음수라 GaussNewton 이 시작 오차 0 에서 곧바로
    멈춘다(T-G2 실패로 드러남). 상수항 gᵀG⁺g — 오차 ≥ 0, 최소에서 0.
  - 노드: `heading_bias.gyro` 가 켜지면 추측항법이 쓰는 `/{vehicle_name}/imu` 를 항법 그룹에서 구독해 `angular_velocity` 를
    쌓고(`GyroKeyframeFeed`), 키프레임 처리에서 그래프 갱신 직전(루프 시도 앞 — 재생과 같은 자리)에 필터에 먹여 Θ 증분
    인자를 더한다. 키프레임 stamp 앞뒤 IMU 표본 둘이 올 때까지 최대 1 s 기다리고(가정), 못 오면 그 키프레임은 증분 없이
    지나간다(다음 키프레임 간격이 이어 받음, 경고 줄). 재생(`loop_closure_offline.py --gyro`, 표는
    `scripts/gyro_keyframes_offline.py`)과 같은 `keyframe_table` · `GyroSwing` · `theta_increment_factor` 를 쓴다.
  - 설계 녹화 결과(오프라인 재생, r1 · r2 × K = 1 · 4, 시드 0; `cov-consistency-v2.md` §23): (G0) K0 · K1 거짓 식별 없음,
    (G1) 1 m 넘게 틀린 루프 네 판 모두 0(r1 K4 의 359→94 사라짐), (G2) K1 한도 안.

    | 덤프 | 굳힌 설계(켬) | 켬 + 자이로 | 항법 |
    |:--|:-:|:-:|:-:|
    | r1 K1 | 0.163 | **0.074** | 0.256 |
    | r2 K1 | 0.183 | **0.098** | 0.245 |
    | r1 K4 | 1.100(틀린 루프 1) | **0.266** | 1.123 |
    | r2 K4 | 1.074(루프 0) | **0.204** | 1.074 |

    첫 루프 전에도 항법보다 낫다(r1 K1 0.044 대 0.137, r2 K4 키 410 전 0.205 대 1.061). 인과 평균 오차, m.
  - **열린 실기 조건**(설계 녹화의 단서이기도 하다 — 편향 실현 하나, 추정 족 = 주입 족, 시뮬 자이로에 척도 오차 없음):
    ① 실기 추측항법 방위의 출처 — TRAX2 지자기인지 FI200P INS 인지 모른다(나침반 편차는 지자기 방위에만 있다),
    ② FI200P 의 원 자이로(`angular_velocity`) 가 따로 나오는지, 척도 계수 오차 · ARW(`IMU_RATE_SIGMA` 1.745e-5 rad/s 는
    시뮬 장면 값) · 출력 꼴(순간값/증분각)을 모른다 — 척도 계수를 같이 풀면 r2 K4 반폭이 0.54° 로 넓어졌다(§21.5),
    ③ 족 밖 편차(2 차 조화, 연철 · 수조의 자리별 자장 교란)와 DVL 요 어긋남을 넣지 않았다. 판정 입력(새 시드 · 새 녹화,
    `cov-consistency.md` §4.17 J1 · J2)은 아직 돌지 않았다. 노드 배선은 단위 시험과 재생 동등성으로만 확인했고 실시간 실행은
    아직이다. 노드는 추측항법과 같은 시각에 시작해야 한다(방위 기준 시각을 항법 첫 표본 stamp 로 잡음).

- **방위 편향 상태와 루프 문의 정직한 사전 (`feat/heading-bias-cov`, 12-14, krit `tracks/cov-consistency-design.md`
  §4 · §5)**. 추측항법이 규격의 4 배로 나쁜 판(`st3-r3k4`)에서 틀린 소나 루프 둘(1.83 · 2.23 m)이 χ² 문을 지났다. 문의
  사전이 계통 방위 편향을 모르고, 그 폭 0.16 m 의 대부분이 첫 자세 사전을 두 번 센 값이었다(결합 상대 0.055–0.066 m).
  `heading_bias.enable`(기본 false — 끄면 모듈을 만들지 않고 모든 길이 전과 같다) 하나로 켠다.
  - 새 모듈 `core/heading_bias.py`(편향을 다루는 유일한 곳): Θ = [B, C, d](나침반 편차 1 차 조화 + 방위 표류)를
    그래프 변수 하나(`b0`)로 두고 데이터시트 사전을 단다. 키프레임마다의 절대 방위 단항은 (X(k), Θ) 두 키 인자
    r = wrap(θ_k − ψ^m_k) + g_kᵀΘ 로 바뀐다(`LinearContainerFactor`, 파이썬 되부름 없음; Θ = 0 이면 지금 인자와 같다).
    DVL 척도는 상태가 아니라 문의 consider 항이다.
  - 루프 문의 사전 Σ_rel = T(Σ_odo + Σ_chain + Σ_s + G P_Θ Gᵀ)Tᵀ(i 틀): 노드가 넣은 증분 공분산 · 방위 사슬 · DVL 척도 ·
    편향을 키프레임 접두 합으로 쌍마다 O(1). 항법만 그래프의 `gtsam.Marginals` 결합 상대와 Frobenius 1e-4 안(T18).
    이 사전은 χ² 문 · E[ov] · 측정 공분산의 상자 상한에만 쓰고, 정합 탐색 단체와 귀무 탐색은 지금의 독립 합 그대로다
    (검토 F2: 기제는 「탐색이 못 갔다」 가 아니라 「갔는데 문이 막았다」).
  - 켬에서 `kf.cov` 는 Θ 로 조건부한 주변(Σ_xx − Σ_xΘ Σ_ΘΘ⁻¹ Σ_Θx)이라 단체 · 귀무 탐색 · 발행 공분산의 뜻이 오늘과
    같다. 파이썬 ISAM2 에 결합 주변이 없어 ISAM2 선형화 지점에서 `gtsam.Marginals` 를 키프레임마다 한 번 푼다
    (`ponytail:` 주석 — O(N), 실제 409 키프레임 그래프에서 키프레임당 0.8 → 7.7 ms). 그 풀이가 실패하면 ISAM2 의
    주변(Θ 몫을 담아 보수 쪽)을 쓰고 센다(경고 줄, `[HBIAS] … fallback=`).
  - **Θ 는 루프와 사전에서만 배운다 — 켬이면 연속 상대 운동 인자는 이동만(12-15, 코드 검토 R1 을 되돌림, lead 결정
    krit `cov-consistency.md` §4.8).** 12-14 에는 노드 그래프의 연속 ICP Pose2 인자(회전 포함)가 선회마다 루프 전에도
    B · C 를 알렸다(R1 「받아들임」). 진단에서 그 회전이 계통 오차를 가졌다: 잔디깎이 덤프 r1 · r2 K = 1, r1 K = 4 의 선회에서
    소나 ICP 는 참 회전의 88–90 % 만 재고(오차/σ 중앙 1.2–1.3, 가우스 0.67 — 정답은 채점에만), 정답 없이 덤프만으로도
    90° 남짓 선회마다 ICP 와 AHRS 방위 변화의 차가 중앙 9–10° 로 나침반 편차가 1σ 에서 설명할 수 있는 0.43° 의 20 배가
    넘는다. 켬의 Θ̂ 가 그 오차를 따라 참 편향의 2–5 배로 가서 돌아오는 줄 전체를 0.5–0.9° 돌렸다(r1 K = 1 루프 없는 재생:
    평균 위치 오차 끔 0.246 · 켬 0.546 m, 항법 0.256). 이제 켬이면 `FactorGraph.add_icp_factor` 의 순차 길(루프가 아닌
    것)과 카메라 VO(`CameraVOInput.factor(..., base_noise=)`, 노드가 넘김)가 `HeadingBiasModel.translation_only` 를
    쓴다 — 회전을 주변화한 이동 블록의 정밀도 Σ_tt⁻¹(x · y 상관 유지; 오도메트리의 `position_only_precisions` 는 대각만이라
    다시 쓰지 않음), 방위 행 · 열 0, Cauchy 핵은 그대로. 같은 키프레임 틀에서 잰 상대 이동이라 방위를 알리지 못한다. 루프
    인자는 회전을 그대로 둔다. 끔은 바뀌지 않는다(T1 골든). 그래서 「루프 전 Θ̂ = 0 · P_Θ = 사전」 이 노드 그래프에서도
    다시 성립한다(r1 K = 1 · K = 4 덤프, 루프 모듈 끔: Θ̂ 1e-16 대, 키별 켬 − 끔 xy 최대 10 · 11 mm, 평균 위치 오차 켬 0.257
    · 1.124 대 끔 0.246 · 1.114 m — K = 4 에서 R1 이 루프 전에 주던 0.733 m 는 이 경로 · 시드의 우연이라 버림).
    `kf.cov` 는 끔과 1e-9 로 같지는 않으나(끔은 ICP 회전을 담음) 같은 크기다. `[HBIAS]` 줄은 그대로 — 이제 루프가 Θ̂ 를
    옮기는 때를 보여 준다.
    - 덤프: 방위가 빠진 인자는 `[[Σ_tt, 0], [0, inf]]` 로 적는다(`loop_closure.translation_only_record`; `robust_parts`
      는 Cauchy 상수도 그대로 읽음). 재생(`scripts/loop_closure_offline.py`)은 무한 방위 분산을 보면 같은 인자를 다시
      짓고, `--heading-bias state` 이면 끔 덤프의 연속 인자(연속 키, 2 차원 공분산: 소나 ICP · 카메라 VO)를 같은 꼴로
      바꾼다. 켬 덤프를 `--heading-bias` 없이 재생해도 그 인자는 이동만이다(회전이 덤프에 없음).
    - 시험: `test_search_cov_with_icp_rotations`(T28-ICP)는 이 결정을 단언하도록 바꿈 — 켬의 연속 ICP 인자의 방위 정보 0,
      루프 없이 Θ̂ = 0 · P_Θ = 사전 · 키프레임 방위 = 항법 방위. 새 불변식 `test_icp_rotation_bias_does_not_move_theta`
      (편차 없는 항법 + 선회를 88 % 만 재는 ICP: 켬의 Θ̂ 는 사전 평균, 자세는 끔과 작은 차 안 — 508f72c 에서는 실패),
      `test_sequential_factor_translation_only_dump_and_replay`(노드 · 덤프 · 재생 네 길).
  - PCM 이 고른 클리크를 넣기 전 결합 χ² 지킴이: 새 루프 N 개의 예측 오차를 PCM 의 결합 주변(공유 Θ · 경로 교차항) +
    DVL 척도 블록 + 측정 공분산으로 χ²₃ₙ(`loop.confidence`) 검정. 못 지나면 PCM 순서의 다음 클리크, 다 못 지나면 이번엔
    넣지 않는다(lead 결정 4). 결합 주변이 실패하면 모듈의 블록 꼴(겹친 구간 오도메트리 · Θ · 척도 교차, 방위 사슬 교차는
    뺌 — 맞는 묶음을 떨어뜨리는 쪽)으로. 계수 `guard_reject` · `guard_blocked`, 줄 `[LOOP] guard`.
  - 켬일 때만 `[LOOP]` 줄에 `ss=`(탐색 단체의 σ) · `null_src=`(귀무 원천 수)를 더한다. 덤프는 `HeadingBiasPrior` ·
    `HeadingBiasFactor` 기록을 남긴다.
  - `scripts/loop_closure_offline.py`: `--heading-bias state|consider`(consider = 사전 고정 B1 비교), 끔 덤프의 방위
    단항을 두 키 인자로 바꿔 짓기, `--heading-bias-prior-k`(K 배 사전, 보고만), 반사실 `--no-joint-guard` ·
    `--sonar-tolerance` · `--search-prior`, `--calibrate-loops`(데이터를 공유하지 않는 가장 가까운 소나 후보 짝의 순환
    NIS — 상자 상한에 걸린 방향의 소멸자 부분공간에서 PIT 중앙 0.5, 부트스트랩 구간, 처음 판 후보 NIS 는 점검으로만;
    상호 최근접 짝은 한 번만 세고, 맞춘 배율에서 쓴 기록 수를 적고, 모든 기록이 상한에 걸려 0.5 를 가로지르지 못하면
    배율 NaN · 「식별 안 됨」 으로 적는다). 사전 σ 기본값은 `config/slam.yaml` 에서 읽는다(출처 한 곳).
    `main(argv)` 가 (그래프, 루프 모듈)을 돌려준다. 기본 인자의 동작은 그대로다.
  - 설정: `config/slam.yaml` 에 `heading_bias` 블록(enable false, 사전 σ 셋과 출처 — TRAX2 제품 안내서 0.3° rms(A),
    FI200P < 0.5°/h(C, 과제 문서), Pathfinder ±0.2 %(A)). 노드의 선언 기본값은 NaN 이라 어느 프로파일도 주지 않은 σ 는
    켤 때 멈추고, 0 은 값이다(표류 없음 · 척도 항 없음). 켬 프로파일 `config/heading_bias_spec.yaml` 은 기능만 켠다 —
    `loop.covariance_scale` 을 싣지 않아 다른 프로파일(예: `real_bag_overrides.yaml`)의 값을 덮지 않는다. 이 상태의
    배율은 r1 · r2 덤프의 `--calibrate-loops`(부트스트랩 기본 2000 — 0.99 에서 꼬리마다 약 10 표본)로 맞춘 뒤 판에
    명시적으로 주고, 노드는 켬일 때 시작 로그 한 줄 `[HBIAS] config … loop.covariance_scale=` 로 쓴 값을 남긴다(끔은
    새 줄 없음).
  - 시험(설계 §5 번호): `test_heading_bias.py`(T3 · T4 · T5 · T6 · T7 · T12 · T13 · T17 · T18 · T19 · T21 · T26 · T28 ·
    T28-ICP · ICP 회전 편향 불변식 · Marginals 실패 대체; T12 는 `core/` · `nodes/` 전부와 재생 스크립트의 `--nav-bias` 밖을 본다),
    `test_loop_heading_bias.py`(T1 — 09efee0 에서 뜬 끔 골든 `test/data/heading_bias_off_golden.json`, T15 · T22 · T23 ·
    T24 · T25 · T27 · 연속 인자 덤프 · 재생). 09efee0 에 시험만 얹으면 T1 · T12 · T19 만 통과하고 나머지는 실패한다.
  - 남은 것: T2(실제 덤프의 끔 재생 비트 같음)는 서버에서 따로, T9 · T14 · T16 · T20 · T29(덤프 재생 하네스)와
    `loop.covariance_scale` 맞춤은 코드 검토 뒤 lead 가 띄운다. 사전 불일치(규격보다 나쁜 센서)는 이 설계가 풀지 못한다
    — 적응 잡음 눈금은 다음 설계 거리.

- **카메라를 루프 모듈의 둘째 원천으로 (12-08, 운영자 「카메라도 중요함」)**. 평평한 바닥에서 소나가 점을 다시 보지
  못해 닫지 못하는 재방문을 카메라가 바닥 무늬로 닫는다(`core/camera_place_recognition.py`, ROS 연결
  `core/camera_loop_input.py`). 따로 켜는 스위치는 없다 — 루프 모듈이 만들어지고(`loop.enable`, slam 모드) 항법이
  `odom_type: odometry` 이면 함께 만들어지며, 영상이 오지 않으면 아무것도 하지 않는다(소나만으로 돈다).
  `loop.camera.image_topic` 이 비었거나 낱말장을 못 읽으면 만들지 않는다(낱말장은 오류 기록).
  - 키프레임마다: 왼쪽 영상의 ORB 낱말 가방(낱말장 `config/camera_vocabulary.npz` — eval-a-r1 + eval-b-r1 영상으로 학습,
    `scripts/train_camera_vocabulary.py`) → 카메라 자국을 차량이 떠난 키프레임 가운데 기대 겹침이 0 인 것(귀무 전용)과
    나머지(후보 전용) 각각에서 점수 상위 `loop.camera.top_k`(5) → 조감도(DVL 고도의 수평 바닥에 항법 자세의 롤 · 피치로
    펼친 왼쪽 영상) ORB 점의 2-D RANSAC(닮음)과 강체 재맞춤 → 후보의 RANSAC 인라이어 수를 귀무 뽑기(쌍마다 한 번)의 같은
    수에 견줘 p ≤ α = (1 − `loop.confidence`)/top_k = 0.002 → 소나와 같은 χ² 관문 · 삽입(`add_icp_factor`, robust),
    PCM 은 카메라 후보 제 창(크기 `loop.pcm_window`)과 소나 창을 함께 본다. 풀이 최소(1/α − 1 = 499)에 닿기 전
    후보는 소나처럼 PCM 밖에서 기다렸다가 다시 검정한다. PCM 독립 세기에서 카메라 루프와 소나 루프는 자료를 공유하지
    않고, 두 카메라 루프는 키프레임의 카메라 자국이 겹치면 공유한다.
  - 공분산 = `loop.camera.covariance_scale` × σ_g² × (JᵀJ/n)⁻¹(강체 재맞춤 인라이어의 배치가 모양, 개수로는 정보가
    늘지 않음).
    σ_g(`loop.camera.ground_sigma`, 관문 √χ²₂ × σ_g)와 배율은 정답 없이 eval-a-r1 · a-r2 · b-r1 에서 맞췄다
    (`scripts/loop_closure_offline.py --camera-calibrate`: 연속 키프레임 · 항법 상대 자세 · 가우스 + 균등 EM, 이어서
    연속 정합의 항법만 예측 대비 NIS 중앙 = χ²₃ 중앙): σ_g 0.503 m(녹화별 0.450 · 0.488 · 0.680, 잔차 수 × 짝 비율
    가중), 배율 0.355(검토 고침 뒤, 귀무가 차는 eval-a-r1 의 119 짝 — 아래 검토 반영 참고. 고치기 전 0.353: 녹화별
    0.30 · 0.41 · 0.82, 188 짝). 관문은 √χ²₂(`loop.confidence`) × σ_g.
  - 판정(검토 고치기 전 판 e147683, 오프라인, 떼어 둔 잔디깎기 r1 · r2, 규격 편향 deviation 실현 0, 소나만 대 소나 + 카메라, 통합 판 db85d37 위):
    매끈 평균 위치 오차 r1 0.216 → 0.117 m · r2 0.242 → 0.239 m, 끝 오차 0.580 → 0.292 · 0.553 → 0.430 m(편향 DR
    0.235 / 0.727 · 0.315 / 0.768 m), 인과 평균 −0.008 · +0.002 m. 넣은 루프 11 → 40(카메라 26) · 11 → 29(카메라 17).
    명백히 틀린 루프(정답 대비 > 1 m) 0, 라벨 모호 1(r1 키 9 → 1, 0.996 m · 8.4°, GT 시각 ±0.1 s 에서 0.53 m · 0.06°).
    1 m 또는 5° 로 미리 정한 더 엄격한 규칙은 이 하나 때문에 통과하지 못했고, lead 가 소나 모듈과 같은 채택 기준
    (명백 틀림 0, 모호는 따로)으로 채택했다. 카메라 루프 오차 중앙 0.40 m(소나 0.09 m). 소나만 판은 통합 판과 `[LOOP]`
    줄이 같다(krit tracks/camera-loop.md §3.2).
  - 바뀐 것: 루프 모듈의 옛 `camera(i, j)` · `camera_band(k)` 호출 고리(노드에 연결된 적 없음, 스테레오
    `loop_measurement` 용 — 실제 재방문에서 1–3.5 m 틀린 자세를 내 쓰지 않기로 한 것)를 이 원천 객체(`camera=`)로
    바꿈. 오프라인 도구의 `--camera-table` · `--camera-footprint` · `--camera-log-pairs` → `--camera` · `--camera-*` ·
    `--camera-calibrate`. 새 도구 `scripts/camera_keyframes_offline.py`(덤프 키프레임마다 카메라 입력) ·
    `scripts/camera_bag.py`. 계수 `cam_null_warmup` · `cam_no_structure` · `cam_input_*`(`[INSTR] loop`), 키프레임마다
    `[LOOPCAM] key=… stage=time` 한 줄.
  - 영상의 자세 · 시각: 영상 시각의 롤 · 피치와 D(키프레임 → 영상 시각)는 노드의 항법 짝짓기 기록
    (`SonarNavPairer.pose_at`, 새)에서 읽는다 — 키프레임이 짝지어진 바로 그 추측항법 표본. 입력이 따로 추측항법을
    구독하면 키프레임 처리와 같은 기본 콜백 그룹이라 밀려서 라이브 재생 첫 시도에서 키프레임 110 개 중 95 개가 자세를
    못 찾았다(이 판에서 166 중 0).
  - 라이브 재생(잔디깎기 r1 · r2 편향 bag, 스테레오 재생, 한 판씩): 정답 대비 평균 위치 오차(앞 30 s 창 SE(2) 맞춤)
    0.209 · 0.177 m(같은 런의 추측항법 0.280 · 0.240 m), 끝 0.331 · 0.422 m(0.695 · 0.654 m). 넣은 루프 소나 11 · 18,
    카메라 2 · 1, 정답 대비 틀린 루프 0. 한 판씩이라 효과로 읽지 않는다.
  - 알려진 한계: 키프레임 콜백 안에서 동기로 돈다 — 키프레임당 카메라(항목 + 시도) 라이브 중앙 0.37 s, p90
    0.84–1.0 s, 귀무 준비 중(첫 약 50 키프레임) 중앙 0.7–0.8 s(오프라인 1 코어에서는 중앙 0.6 s, 최대 3 s). 라이브
    재생에서 키프레임이 162 · 160 개로, 같은 bag 의 소나만 라이브(274 · 286)의 0.6 배였다(키프레임 간격 중앙 4.3 s 대
    2.2 s, 앞단 처리 1.8 s 대 1.2 s, 시작 시 서버 부하 45 대 13 — 카메라 몫과 부하 몫을 가르지 않음). 작업 스레드로
    옮기는 것은 다음 일.
    σ_g 가 장면마다 다르다(A/B 0.45–0.68 m, 잔디깎기 0.34–0.40 m). 같은 방향 재방문만 닫는다(교차 · 반대 방향은 조감도
    정합이 못 맞춘다). 영상 시각 어긋남(`camera_vo.time_offset`)은 쓰지 않는다(약 1–2 cm). 키프레임 항목을 모두
    기억한다(키프레임당 약 85 kB).
  - 시험: `test_camera_place_recognition.py` 8(그린 바닥 영상으로 조감도 정합 · D 옮김 · 검색, 귀무 산술 · 뽑기, 공분산
    몬테카를로, EM · 배율 맞춤, 낱말장), `test_loop_closure.py` 의 카메라 시험 둘을 새 원천으로 바꿈,
    `test_loop_enable_wiring.py` 하나(만들어지는 자리 · 키프레임 공급 순서 · 파라미터 · 낱말장 파일), 영상 고르기 ·
    `pose_at` 둘. 전체 497 통과 · 4 건너뜀(light, 통합 판 3844472 위).
  - **독립 검토(e147683) 반영 (12-08, `fix/camera-loop-review`)** — 항목마다 고치기 전 실패 · 고친 뒤 통과하는 시험.
    1. **PCM 창 굶김**: 카메라 후보가 소나 후보와 한 큐(소나 크기)를 나눠 써, 귀무를 기다리는 카메라 후보(키프레임당
       최대 top_k)가 소나 후보를 창 밖으로 밀어냈다. 이제 카메라 후보는 `cam_queue`(크기 `loop.pcm_window`)에 따로
       들고, PCM 은 두 창을 함께 본다. 최소 독립 수는 PCM 이 볼 수 있는 후보 수(카메라가 있으면 창 둘)로 유도한다 —
       기본(창 20, 신뢰 0.99)에서 20 · 40 모두 k = 3 그대로. 시험 `test_waiting_camera_candidates_cannot_push_sonar_ones_out_of_pcm`.
    2. **이웃 키프레임의 카메라 루프를 독립으로 셈**: 두 카메라 루프는 한쪽 키프레임의 카메라 자국 표본이 다른 쪽 자국
       부채꼴에 (지금 추정에서) 들면 자료를 공유한다. 자국을 모르면 공유로 본다. 시험
       `test_camera_loops_from_neighbouring_keyframes_are_one_measurement`(연속 셋 → 1, 35 m 떨어진 둘 → 2).
    3. **빈 영상 토픽 · 못 읽는 낱말장**: `CameraLoopInput.create` 가 `loop.camera.image_topic: ''` 이면 None(소나만),
       낱말장이 없거나 깨졌으면 오류를 기록하고 None(전에는 노드가 예외로 멈춤). `Vocabulary` 는 모양을 검사한다.
       시험 `test_empty_topic_or_unreadable_vocabulary_leave_the_sonar_alone`.
    4. **정답 정적 검사 · 고아**: `test_no_ground_truth_in_estimation_path.py` 를 카메라 두 모듈로 넓힘(고치기 전에도
       통과 — 걸리는 것은 없었다). `CameraVOInput.loop_measurement` 삭제(호출자 없음).
       `tools/camera_vo_offline/loop_pairs_offline.py` 는 호출자가 있어 남김(`tau_from_gyro.py` · `footprint_offline.py`
       가 읽고 그 출력을 `resolve_with_camera` · `icp_seed_offline` 이 씀) — 독스트링만 `_measure` 로 고침.
    5. **상수 유도**: α = (1 − `loop.confidence`)/top_k(`loop.camera.alpha` 와 오프라인 `--camera-alpha` 삭제),
       인라이어 관문 √χ²₂(`loop.confidence`) × σ_g, 자세와 공분산의 점은 닮음 RANSAC 인라이어가 아니라 강체 재맞춤의
       관문 안 점(검토 지시 그대로). 유의 검정 통계량은 RANSAC 인라이어 수 그대로. 시험
       `test_levels_derive_from_the_loop_confidence` · `test_covariance_points_are_the_rigid_fits_the_count_the_ransacs`.
    6. **오래된 영상**: 키프레임에 고른 영상이 영상 주기(버퍼 시각 간격 중앙)보다 멀면 쓰지 않는다(`cam_input_stale`).
       버퍼는 키프레임 때도 자른다. 카메라 자국 부채꼴은 영상 시각이 아니라 키프레임 틀(D 로 옮김). `[LOOPCAM] … stage=time`
       줄에 `dt_img`. 시험 `test_stale_or_pruned_images_are_not_used` · `test_footprint_sector_is_in_the_keyframe_frame`.
    7. **귀무 교환 가능성**: 귀무는 기대 겹침 0 인 키프레임에서, 후보는 나머지에서 — 겹치지 않는 두 집합이 같은
       검색(낱말 점수 상위 top_k)을 거친다(전에는 귀무를 검색 없이 뽑음). 시험
       `test_camera_null_and_candidates_are_disjoint_and_retrieved_alike`. **남는 한계**: 풀은 여러 질의 키프레임의
       뽑기를 섞는다(질의마다 장면이 다름) — 한 질의에 대해 엄밀히 교환 가능하지 않아 수준은 명목값이다.
    - **이 고침의 대가**: 귀무가 키프레임당 top_k(5) 개씩만 찬다(전에는 모자라는 동안 모든 쌍을 뽑았다). 최소 499 에
      약 100 키프레임 뒤에 닿는다. 눈금 녹화 셋 중 eval-a-r1(131 키프레임, 귀무 626)만 차고 a-r2(87, 408) · b-r1(57)은
      못 찬다. 그래서 공분산 배율은 a-r1 하나로 다시 맞췄다.
    - **결과(오프라인, 떼어 둔 잔디깎기 r1 · r2, deviation 실현 0, 같은 덤프 · 같은 채점)**: 소나만(A) 판은 두 녹화 모두
      통합 판과 `[LOOP]` 줄이 같다. 소나 + 카메라(B), 고치기 전 → 이 판: 매끈 평균 r1 0.117 → 0.148 m · r2 0.239 → 0.217 m,
      끝 0.292 → 0.358 · 0.430 → 0.414 m(소나만 0.216 · 0.242 / 0.580 · 0.553 m, 편향 DR 0.235 · 0.315 / 0.727 · 0.768 m),
      넣은 카메라 루프 26 → 28 · 17 → 23, 카메라 루프 오차 중앙 r1 0.26 m · r2 0.55 m. **정답 대비 1 m 넘게 틀린 루프
      0 → 2 · 0 → 0**(라벨 모호 1 → 0 · 0 → 0): r1 의 224 → 110 · 111(1.04 m · 6.9°, 1.24 m · 5.7°), 실제 재방문에서
      한 원천 키프레임의 이웃 표적 둘. 고치기 전 판은 224 → 110 을 닮음 RANSAC 인라이어로 낸 자세로 넣어 1 m 안이었다.
    - **이 판은 오늘 병합하지 않는다**(lead 결정 12-08): 소나 모듈과 같은 채택 기준(명백 틀림 0)에서 r1 의 2 개는 실패다.
      고치기 전의 0 은 검토가 찾은 결함 둘에 기대 있었다(lead 판단). 하나씩 되돌린 실험(아래)에서 어느 하나만 되돌린
      판도 0 이 아니다.
    - **통계량까지 강체 인라이어 수로 바꾼 첫 판(62f8557)은 지시보다 넓었다**: 임계 인라이어 수가 180 → 87 로 내려가 명백
      틀림 5 · 4(모호 1 · 2), 카메라 루프 50 · 39. 고침 하나씩 되돌린 실험(관문 · 강체 세기 · 귀무 뽑기 · α · 창)에서
      강체 세기만 그 증가를 되돌렸다(1 · 0). lead 가 결과 전에 쓰인 지시 그대로인 이 판(통계량 = RANSAC 인라이어 수)을
      골랐다. 실험 기록 krit tracks/camera-loop.md §8.1.
    - **잔디깎기 r1 · r2 는 떼어 둔 판정 녹화인데 이 실험에서 그 정답을 보았다** — 이 녹화로는 더 맞추지 않는다. 다음 진단
      · 설계는 eval-a · eval-b 로만(krit tracks/camera-loop.md §9).
    - 기존 카메라 끝-끝 시험 둘(`test_end_to_end_camera_closes_loops_the_sonar_cannot` ·
      `test_camera_candidates_wait_for_the_camera_null`)은 고친 뒤 카메라 루프 0 으로 실패했다: 가짜 카메라의 자국(12 m)이
      카메라 창이 덮는 이동(10 m)보다 길어 2 의 고침으로 창 안 루프가 모두 한 측정이 되었고, 가짜의 수준(0.05)이 귀무
      최소와 따로 놀았다. 가짜의 자국을 1.5 m(키프레임 간격 2 m 보다 짧게)로, 수준을 모듈과 같은 1/(null_min + 1) 로
      바꿨다. 귀무 설계는 바꾸지 않았다. 전체 pytest 508 통과 · 4 건너뜀(light).
  - **틀린 카메라 루프의 원인은 부분 겹침이 아니라 바닥 높이 — 축척을 귀찮은 변수로, 정밀도 요구, 넘겨받은 귀무
    (12-08 밤, `feat/camera-loop-cov`)**. 진단 · 설계 · 눈금 모두 눈금 녹화(eval-a-r1 · a-r2 · b-r1)만 썼다 — 잔디깎기
    r1 · r2 는 쓰지 않음. 근거 krit tracks/camera-loop.md §10.
    - 진단(정답은 오프라인 라벨로만, 정답상 자국이 겹치는 2,778 쌍 + 귀무 1,292): 이 판 전(45ff41a)의 공분산은 배율을
      맞춘 연속 쌍에서도 NIS3 > χ²₃(0.99) 비율이 0.24(정직하면 0.01), 재방문 0.49. 각도는 σ 로 약 7 배 크게, 위치는
      꼬리에서 작게 잡혔다. NIS 와의 순위 상관: 닮음 RANSAC 축척 |s − 1| 0.78, 인라이어의 정답 축척 0.85, 두 영상 고도 차
      0.69 — 인라이어 퍼짐 0.04(부분 겹침 아님), 영상 시각 0.02. 조감도는 보는 곳(2–14 m 앞)의 바닥을 DVL 고도(바로
      아래)의 수평면으로 편다. 구조물 · 경사에서 영상마다 점이 카메라 수직 아래점을 중심으로 다른 축척을 갖고, 강체
      맞춤은 그 차이를 이동(축척 차 × 조각까지 약 7 m)으로 받는다.
    - 정합: 닮음 RANSAC(유의 통계량 = 그 인라이어 수, 그대로) → 카메라 수직 아래점 c 중심 닮음 최소제곱(Umeyama)을 그
      인라이어와 다시 자기 관문 인라이어로 → 자세는 강체 부분, 상대 축척 s 를 두 영상에 반씩(log k_j = log s / 2, 독립 ·
      같은 분포일 때 사후 평균): t = τ/√s − Rc + c. 공분산 = `loop.camera.covariance_scale` × σ_g² × (4 자유도 맞춤의
      (JᵀJ/n)⁻¹ 을 자세로 옮기고 축척은 주변화) + `loop.camera.scale_sigma`²/2 × ffᵀ(나눔의 불확실성, f = −τ/√s — 두
      카메라 사이 거리와 함께 큼), 키프레임으로 Ad(D_i).
    - 정밀도 요구: 카메라 후보는 χ² 관문 뒤 P(‖e_xy‖ > `loop.camera.tolerance`) ≤ 1 − `loop.confidence` 여야 넣는다
      (경계 exp(−τ²/(2 λ_max)), 등방이면 정확). τ = 1 m 는 프로젝트의 맞는 루프 허용치(PLAN §2.1 위치 인식률의 τ,
      `eval_loops.py`). 정직하게 넓힌 공분산은 관문을 넓힐 뿐이어서(눈금 녹화 재방문에서 관문 통과 82 중 10 이 > 1 m)
      필요하다. 계수 `cam_imprecise`, `[LOOPCAM] … stage=imprecise`. 소나 후보에는 걸지 않는다(σ 약 0.12 m, 소나
      경로 그대로).
    - 귀무 준비: `config/camera_null_prior.npz`(눈금 세 실행의 모듈 귀무 뽑기 1,292 = 626 · 408 · 258)로, 실행 자기 풀이
      최소 499 에 닿기 전까지 검정한다(`loop.camera.null_prior`, '' = 그 파일, 못 읽으면 오류 기록 · 예전처럼 기다림).
      한 녹화의 뽑기를 다른 둘의 풀로 검정하면 1,292 중 2 개가 유의(0.0015, α 0.002). 남는 한계: 처음 보는 장면과의 교환
      가능성.
    - 눈금(정답 없음, 세 걸음): `--camera-calibrate` JSON 에 실행 귀무 뽑기 · 만난 카메라 후보(축척 · 항법 대비 혁신) ·
      연속 정합의 공분산 두 부분을 따로 쓰고, 새 `scripts/camera_calibration_pool.py` 가 묶는다 — 묶은 귀무의 임계 184,
      (1) 나눔 항의 꼴 σ_κ = 1.4826 MAD(log s)/√2(임계 이상 후보) 0.078, (2) 맞춤 항 배율(연속 쌍 NIS 중앙 = χ²₃ 중앙,
      나눔 항은 예측 공분산 쪽) 0.0135, (3) 둘에 함께 곱하는 크기 m 을 이 공분산이 쓰이는 모집단 — 카메라 루프 후보
      115 개 — 의 항법 대비 혁신으로(NIS 중앙 = χ²₃ 중앙) 2.72 → `scale_sigma` √m × 0.078 = 0.129, `covariance_scale`
      m × 0.0135 = 0.0369(eval-a-r1 만: m 3.84 → 0.155 · 0.0406). σ_g 0.503 · α · 관문 · top_k 는 그대로.
    - 얼리기 전 관문(krit tracks/camera-loop.md §10.5 에 구현 전 적음): 걸음 (1) · (2) 만의 첫 눈금(0.078 · 0.0135)으로
      눈금 덤프 셋을 끝-끝(오프라인 소나 + 카메라, 무편향 · deviation 0)으로 돌리자 eval-a-r2 카메라 루프 64 → 16 이
      1.05 m(정답 시각 ±0.1 s 로도 1.02 m) — 적은 대로 판정 녹화는 보지 않고 멈췄다. 두 영상이 같은 조각을 보고 둘 다
      같은 쪽으로 약 16–18 % 어긋난 축척(상대 축척 0.975; 부호는 12-09 검토에서 정의가 거꾸로였음이 드러나 다시 재지
      않음 — krit tracks/camera-loop.md §10.7)이라 그 공통 축척이 옆 패스 거리 약 6 m 에 곱해진 오차였고, 연속 쌍에서 맞춘 크기는
      재방문 후보에 작았다(재방문 NIS3 중앙 5.86). 고침은 걸음 (3) 하나. 다시 돌린 관문: eval-a-r1 · a-r2 · b-r1 카메라
      루프 7 · 3 · 6(deviation 0 도 같음), 1 m 넘게 틀린 루프 0(소나 포함), 카메라 최대 0.62 m · 2.1°.
    - 판정(얼린 bb9caa8, 새 떼어 둔 녹화 잔디깎기 r3 · r4 한 번, krit tracks/camera-loop.md §10.9–10.11): 오프라인
      (deviation 0) B 소나 + 카메라 — 넣은 루프 18 · 23(카메라 4 · 7), 1 m 넘게 명백히 틀림 0 · 0, 카메라 최대
      0.26 · 0.20 m. 궤적 오차(라이브와 같은 창 맞춤, 정정 12-09 — 처음 적은 첫 자세 맞춤 값은 시작 직후 제자리 회전
      중에 키프레임 궤적의 방위를 보간해 맞춘 채점 산물이었다): 매끈 평균 · 끝 A 0.103 · 0.333 → B 0.092 · 0.273(r3),
      A 0.101 · 0.316 → B 0.080 · 0.235 m(r4), DR 0.226 · 0.253 m(라이브 DR 과 같은 수준). 카메라 귀무 기다림 0, 첫
      카메라 검정 키프레임 7. 라이브(rate 1.0, 편향 bag, 녹화마다 두 판): 명백 틀림 0, **그러나 카메라 루프 0** — 영상이
      붙은 키프레임이 9–15 %뿐(버퍼에 영상 2 장 미만 · 오래된 영상, 시작 부하 37–49). 라이브 카메라 입력이 다음 일.
  - **라이브 카메라 영상 입력 — 영상 · CameraInfo 구독을 제 콜백 그룹 · 제 스레드로 (12-09, `feat/camera-loop-cov`,
    lead 지시)**. 기본 그룹에서 소나 · 키프레임 콜백 뒤에 있던 영상 구독이 라이브 r3 · r4 에서 키프레임 266–311 중
    27–48 에만 영상을 붙였다. `core/camera_loop_input.py`: 두 구독이 한 `MutuallyExclusiveCallbackGroup`, 영상 버퍼는
    잠금 아래(영상 스레드가 넣고 키프레임 스레드가 복사본으로 고름), 받은 영상 수 `count['received']`(`[INSTR] loop …
    cam_input_received=`, 도착률). `core/slam.py` `main()`: 실행기 스레드 `2 if node.camera_loop is None else 3` —
    그룹마다 스레드 하나(카메라 입력이 없으면 전과 같음). 공분산 설계는 bb9caa8 그대로.
    - 시험: `test_camera_loop_input_threads.py`(새, 진짜 rclpy 실행기 — 기본 그룹이 막힌 동안 영상 20 장 중 10 장
      이상이 버퍼에; 고치기 전 0 장으로 실패), `test_main_spins_one_thread_per_callback_group`(카메라 그룹 하나 ·
      스레드 3; 고치기 전 실패), 카메라 시험의 가짜 노드가 `callback_group` 을 받음. 전체 pytest 514 통과 · 4 건너뜀.
    - 라이브 판정(630f7eb, r3 · r4 각 두 판, krit tracks/camera-loop.md §11.2 에 먼저 적은 조건): 명백 틀림 0(네 판,
      라이브 카메라 루프 8 · 6 · 0 · 1, 최대 0.37 m), 녹화마다 카메라 루프 ≥ 1 — 통과. **모든 판 영상 붙음 ≥ 80 % 는
      실패**: 89 · 86 %(시작 부하 14 · 18) 대 72 · 44 %(부하 40 대). 영상 2 장 미만은 네 판 모두 0 으로 없어졌고, 큰
      부하에서 남은 몫은 항법 자세 없음 · 오래된 영상(버퍼가 마지막 영상 기준 3 s 라 키프레임 처리가 3 s 넘게 늦으면
      그 영상이 잘린다고 봄, 재지 않음)과 도착률 저하(3.8–6.6 Hz, bag 10 Hz). 추가 한 쌍(낮은 부하를 노렸으나 잠금이
      풀린 때 부하 16–17): 영상 붙음 88 · 88 %, 카메라 루프 6 · 5, 명백 틀림 0 — 판정은 그대로 실패(여섯 판 합 79 %).
  - **카메라 영상 버퍼를 처리한 키프레임 기준으로 — 큰 부하에서 키프레임이 제 영상을 잃던 것 (12-09, `feat/camera-loop-cov`,
    lead 승인)**. 영상이 제 스레드로 제때 들어오자 「마지막 영상 기준 3 s」 버퍼가 늦게 처리되는 키프레임의 영상을 잘라
    냈다(부하 40 대 두 판에서 `no_pose` · `stale`, 영상 붙음 72 · 44 %). `core/camera_loop_input.py`: 영상은 마지막으로
    처리한 키프레임 시각까지 거슬러 남기고, 상한은 항법 짝 기록(`SonarNavPairer` 의 30 s — 더 오래된 영상은 자세가
    없음; 최대 30 s × 10 Hz × 921,600 B = 276 MB, ponytail 주석). 「항법 자세 없음」 도 같은 영상 버퍼 기제라 항법 버퍼는
    그대로. 계측: `count['lost']`(미들웨어 `message_lost` 누계), 키프레임마다 `[CAMIN] key ahead_s buffered received lost
    span_s`(키프레임 처리 지연 · 도착 셈). 공분산 설계는 bb9caa8 그대로, `slam.py` 는 이번에 안 바꿈.
    - 시험(`test_camera_place_recognition.py`): `test_a_keyframe_processed_late_still_gets_its_image`(재현 — 영상이
      키프레임보다 4.5 s 앞선 채 처리; 고치기 전 `no_pose` 로 실패), `test_the_image_buffer_reaches_back_no_further_than_the_navigation_history`,
      `test_images_the_middleware_reports_lost_are_counted`(둘 다 고치기 전 실패), 가짜 노드가 `event_callbacks` 를 받음.
      전체 pytest 517 통과 · 4 건너뜀.
    - 라이브 판정(a5c25d0, r3 · r4 각 세 판, krit tracks/camera-loop.md §12.2 에 먼저 적은 조건): 명백 틀림 0, 녹화마다
      카메라 루프 ≥ 1 — 통과. **모든 판 영상 붙음 ≥ 80 % 는 실패**: 87 · 59 · 62 · 67 · 66 · 60 %(높은 부하 다섯 판, 재생 중
      부하 중앙 36–44). 「항법 자세 없음」 은 판마다 0–3(전 31 · 74)으로 풀렸고, 남은 몫은 전송 손실 — 빠진 영상 ≈
      `message_lost` 누계(판마다 열 장 안), 도착 2.7–3.6 Hz 에서 「한 영상 주기」 오래됨 규칙에 걸림. 다음 설계는 lead 결정.
  - **오래됨 규칙을 D 의 추측항법 오차로 (12-09, `feat/camera-loop-cov`, lead 승인)**. 「한 영상 주기보다 먼 영상은 버림」
    (검토 6)은 손 문턱이었고 높은 부하에서 키프레임의 1/3 을 버렸다. 영상 시각 ↔ 키프레임 시각의 움직임을 옮기는 D 의
    오차를 그래프의 항법 증분 모형 그대로(`random_walk_covariance(odom_noise_density, |Δt|)`, 새 상수 없음) 엔트리마다
    두고, 측정 공분산에 Q_D = Ad(z_k⁻¹ D_j) Σ_Dj Ad(·)ᵀ + Ad(D_i) Σ_Di Ad(D_i)ᵀ 를 더한다(`d_covariance`; z_k = D_j z D_i⁻¹ 의
    오른쪽 섭동). 노드는 고른 영상의 Δt 로, 오프라인은 카메라 입력 피클의 `t_img − t` 와 패키지 slam.yaml 의
    `odom_noise_density` 로. `image_period` · `count['stale']` 삭제; 상한은 영상 버퍼 30 s 하나. 알려진 한계(ponytail):
    항법이 함께 내는 공분산(DVL 끊김에 커짐)은 카메라 입력에 닿지 않아 밀도 모형만 씀. 공분산 설계(bb9caa8)는 그대로.
    근거 krit tracks/camera-loop.md §13.
    - 시험: `test_a_far_image_is_used_with_its_dead_reckoning_covariance_and_old_images_are_pruned`(옛 오래됨 시험을 바꿈),
      `test_the_d_term_is_the_two_increments_carried_to_the_keyframe_measurement`(유한차분과 맞음 · |Δt| 와 함께 커짐),
      `test_the_measured_covariance_holds_when_the_images_are_far_from_their_keyframes`(영상이 키프레임에서 1 s 까지,
      D 잡음을 제 모형에서 뽑은 몬테카를로 — 백색화 고윳값 [0.8, 1.25]); 셋 모두 f40d401 에서 실패. 전체 pytest 525 통과 ·
      4 건너뜀.
    - 라이브 전 관문(§13.2, 눈금 녹화만) **통과 못 함 → 라이브 안 함**. (g1) 영상 70 % 손실 여섯 판 명백 틀림 0, 넣은 카메라
      루프 16 중 15 가 |Δt| > 0.1 s 영상(옛 규칙이면 버림), 최대 0.59 m. (g2) |Δt| 큰 후보 NIS3 중앙 2.36(n 74) 대 작은 것
      1.72(n 22), 한쪽 Mann–Whitney p 0.26 — 통과. (g3) 손실 없는 evAel 에서 소나 루프 하나(126–5)가 PCM 에서 빠짐(카메라
      결정은 같음) — 실패. D 공분산만 0 으로 한 대조는 얼린 판과 같아 까닭은 D 항(손실 없는 입력도 |Δt| 0.03 s 안팎).
      (g3) 「결정이 같다」 는 이 설계가 지킬 수 없는 조건이었다(lead 지시의 조건, lead 가 책임을 적음).
    - **관문 실패 뒤 lead 예외로 라이브**(lead 12-09 05:4x): 판정은 「(g3) 실패」 그대로. 근거 — 설계 그대로, 차이는 같은
      크기 clique 에서 다르게 고른 소나 루프 하나(카메라 결정 같음), 정답 채점에 해 없음(명백 틀림 0 · 넣은 루프 −1 · 카메라
      7 개 최대 0.42 m 같음). 라이브 판정 조건은 krit tracks/camera-loop.md §13.3 그대로, 돌린 뒤 바꾸지 않음.
    - 라이브(ad167b0 빌드 = ad406bc 코드, 편향 bag r3 · r4 각 둘, 12-09 07:14–08:03): **§13.3 조건 셋 모두 통과** — 명백
      틀림 0(네 판), 녹화마다 카메라 루프(r3 5 · 6, r4 4 · 9), 영상 붙음 99.6–100 %(§12.4 의 59–87 % 에서). 카메라 루프 24 개
      최대 0.39 m / 1.8°, 그중 15 개가 |Δt| > 0.1 s 영상(최대 1.02 s). 붙은 영상 |Δt| 중앙 0.09–0.15 s · 최대 2.2–2.6 s.
      네 판 모두 높은 부하(재생 중 중앙 38–46), 전송 손실 판마다 4,335–4,929 장(도착 2.9–3.8 Hz) — 시험 환경 한계.
  - **둘째 독립 검토(12-09, 고정 11fc998, 막는 결함 없음) 반영.**
    - 시각이 뒤로 가면 영상 버퍼 상한이 무너짐: 노드를 띄운 채 같은 bag 을 다시 재생하면 첫 재생의 영상이 버퍼 앞에 남아 30 s
      prune 도 키프레임 prune 도 닿지 않았다(검토자 탐침 7,070 장 · 6.5 GB). 가장 새 영상보다 이른 영상이 오면 버퍼 ·
      마지막 처리 키프레임 · 첫 시각을 비우고 다시 시작한다(`_on_image`); `_t_done` 은 잠금 안에서 적는다. 탐침 70 장.
      시험 `test_a_bag_played_again_restarts_the_image_buffer`(고치기 전 실패).
    - D 시험 둘이 ROS 없으면 실패: `scan_match_covariance` 를 패키지 경로로 부르던 것을 conftest `load_module` 로.
    - 오프라인 D 밀도가 프로필 덮어쓰기를 따르지 않음: `loop_closure_offline --odom-noise-density x,y,yaw`(빈 값 = 패키지
      slam.yaml; v2.7 프로필 `v2_7_scenario_overrides.yaml` 은 [0.07342, 0.08034, 0.000247]).
    - 귀무 사전 풀 조건에 카메라 장착이 없음: `CameraPlaceRecognition(mount=xyz + rpy)` 가 `null_conditions` 에 들어간다
      (노드 `create` 는 loop.camera.camera_xyz · camera_rpy, 오프라인은 --camera-xyz · --camera-rpy). 배포
      `config/camera_null_prior.npz` 는 같은 뽑기 1,292 에 장착 [0.30, −0.06, 0.0, 1.0472, 0.0, 1.571](눈금 실행이 쓴
      오프라인 기본값 = slam.yaml)만 조건에 더해 다시 씀.
    - 문서만(동작 그대로): D 모형이 기본 설정의 그래프 모형과 다름 — ponytail 주석(`camera_loop_input._keyframe`): 보고된
      항법 공분산 차를 쓰지 않음, `odom_heading_sigma` > 0 이면 그래프의 상대 방위 σ 는 √2 σ_h = 6.17e-3 rad 로 |Δt| 와
      무관한데 랜덤워크는 6.17e-3 √|Δt| — |Δt| 0.03–0.1 s 에서 3–6 배 낙관(1 s 위로는 보수적), 업그레이드 길. 모형을
      바꾸면 관문 · 라이브를 다시 돌려야 하므로 오늘은 바꾸지 않음.
    - 셋째 확인(12-09)이 찾은 새 결함 — 1 번 고침이 늦은 영상 하나(이웃 둘 뒤바뀜, writer 둘, 흔들리는 stamp)에도 버퍼 ·
      `_t_done` · `_t_first` 를 비워, 흐름 뒤에서 처리되는 키프레임이 영상을 잃었다(검토자 탐침: 10 s 마다 뒤바뀌면 148 중 29,
      2 s 마다면 148 모두 `no_pose`). 되감기는 버퍼의 가장 오래된 영상이나 마지막 처리 키프레임보다 이를 때만으로 좁히고,
      그 밖의 늦은 영상은 `bisect.insort` 로 제자리에 넣는다(새 문턱 없음). 시험
      `test_a_late_image_does_not_cost_the_keyframes_their_images`(b75c08a 에서 0/28, 고친 뒤 28/28), 되감기 시험 그대로 통과.
      탐침: 늦은 영상 하나 뒤 101 장 남음(전 1), 뒤바뀜 10 s · 2 s 모두 148/148, 다시 재생 70 장. 순서대로 오는 흐름의 동작은
      같다(오프라인은 이 모듈을 거치지 않음). 컨테이너 전체 pytest 527 통과 · 4 건너뜀.
    - 확인: 눈금 덤프 셋(eval-a-r1 · a-r2 · b-r1) 손실 없는 오프라인 B 편향 없음 · deviation 0 여섯 판의 결정 줄이 ad406bc 와
      같음(장착을 더한 배포 사전 풀 1,292 그대로 쓰임). 컨테이너 전체 pytest 525 → 526 통과 · 4 건너뜀. ROS 없는 venv 에서
      카메라 시험 파일 실패 2 → 0.
  - **독립 검토(12-09, 고정 630f7eb, 병합을 막는 결함 없음) 반영 — 귀무 사전 풀의 조건 대조 · 퇴화 맞춤 거절 · 좌표틀을
    가리는 공분산 시험 · k 정의 · 'none'**. 기본 설정 동작은 그대로(눈금 덤프 셋 오프라인 결정 여섯 판이 얼린 판과 한 줄도
    다르지 않음). 근거 krit tracks/camera-loop.md §12.3.
    - 귀무 사전 풀: 뽑기와 함께 조건(인라이어 관문, top_k, 낱말장 sha256, ORB 특징 수, 조감도 격자)을 저장
      (`save_null_prior`), 읽을 때 다르면 쓰지 않고 까닭을 남김(`load_null_prior` — 노드는 오류 로그, 오프라인은 출력).
      `config/camera_null_prior.npz` 는 같은 1,292 뽑기에 눈금 때의 조건(패키지 낱말장, σ_g 0.503, 0.99, top_k 5, ORB
      2000, 기본 격자 → 관문 1.5265 m)만 더해 다시 씀 — 다시 맞추지 않음. 풀 스크립트는 녹화마다 alpha · confidence ·
      조건이 같아야 하고, `--camera-calibrate` JSON 에 confidence · conditions 를 씀. 노드에서도 `loop.camera.null_prior:
      'none'` 으로 끔.
    - `fit_camera_covariance`: 세 걸음 모두 중앙값이라 값이 `min_median_count(confidence)` = ⌈log₂(2/(1−conf))⌉(0.99 에서
      8 — 가장 넓은 순서통계 구간도 중앙값을 2·0.5ⁿ 로 놓침)보다 적거나, `fit_scale` 이 구간 [1e-6, 1e6] 에서 해를 못
      찾으면(이제 경계값 대신 nan) 숫자를 내지 않고 `steps['failed']` 에 까닭; 풀 스크립트는 그 까닭으로 멈춤.
    - 모듈 설명의 k 정의 정정: k = h_DVL / h_view(전엔 거꾸로; 식 · 수치 영향 없음).
    - 시험: 수직 아래점이 먼(c = (3, 2)) 회전 0.4 · 축척 1.2 몬테카를로 둘(맞춤 항 · 나눔 항, `measure()` 를 거쳐
      1,000 회, 상관 포함 백색화 고윳값 [0.8, 1.25]) — 검토자 변이 여섯(축척 전부 j 로, 주변화 없음, 나눔 분산 σ²,
      H 없음, f 틀, −RJc 없음)이 모두 실패로 잡힘(전엔 넷이 통과). 조건 대조 · 배포 풀 = 배포 설정 · 노드 'none' /
      다른 조건 / 못 읽음 · 퇴화 맞춤(넷은 고치기 전 실패). 전체 pytest 523 통과 · 4 건너뜀.
    - 눈금 녹화 모의(정답 라벨 재방문, 검색 top-5, 유의, 항법 예측 대비 χ² 관문; 설계 단계 값 σ_κ 0.098 · 배율 0.0128):
      45ff41a 관문 통과 57 중 > 1 m 4 → 이 판 관문 통과 82 중 10, 정밀도 요구 통과 28 중 0(최대 0.58 m). 연속 쌍 위치
      오차 중앙 0.47 → 0.19 m, > 1 m 0.23 → 0.04. 재방문 NIS3 중앙(관문 통과) 4.68 — 재방문 공분산은 분산으로 약 2 배
      낙관적인 채 남는다(그래서 정밀도 요구).
    - API: `register` 는 (z, n, fit)(fit = 인라이어 점 · 축척 · U · f), `measure_parts` · `precise` · `similarity_fit` ·
      `similarity_pose` · `similarity_covariance` · `meets_tolerance` · `critical_count` · `fit_camera_covariance` 새,
      `rigid_information` · `_kabsch` 삭제. 오프라인 `--camera-scale-sigma` · `--camera-tolerance` · `--camera-null-prior`.
    - 시험(45ff41a 에서 모두 실패, 이 판에서 통과): `test_a_floor_seen_at_another_height_is_a_scale_not_a_shift`(45ff41a 의
      강체 재맞춤 0.66 m 틀림), `test_the_covariance_holds_for_independent_floor_scales`(45ff41a NIS 중앙 3 만),
      `test_similarity_fit_covariance_matches_monte_carlo`(강체 몬테카를로 시험을 바꿈), `test_the_null_prior_tests_until_the_runs_own_pool_is_ready`,
      `test_precise_holds_a_registration_to_the_loop_tolerance`, `test_the_covariance_fit_recovers_the_split_and_the_scale_without_reference`,
      `test_a_camera_registration_too_wide_for_the_loop_tolerance_is_not_a_loop`(루프 모듈), 배선 시험(새 파라미터 · 귀무
      파일), 조감도 정합 시험(반환 꼴). `test_covariance_points_are_the_rigid_fits_the_count_the_ransacs` 는 강체 재맞춤과
      함께 삭제.

- **평가 입력 bag 만들기 도구 `tools/eval_dataset/make_eval_bag.py` · `find_clear_outage.py` (통합 판 12-08, 운영자: 재생 중 조건을
  넣지 말고 조건별 입력 bag 을 미리 만든다)** — 토픽 필터 + 원본 바이트 · 수신 stamp 복사, DVL 끊김 구간(header stamp 닫힌 구간)의
  DVL 메시지만 `velocity_covariance=[-1]*9` · `velocity=99` 로 다시 직렬화(`dvl_outage_relay.py` 와 같은 뜻). 끊김 시작을 미리 정한
  규칙으로 고르는 `find_clear_outage.py`(첫 DVL stamp + 120 s 이후 첫 DVL stamp 중 고도 센서가 뒤 60 s 내내 ≥ 3.0 m). 추정 경로
  코드 변경 없음. 시험 `test_eval_bag_tools.py`.

- **평가 입력 bag 에 규격 편향 넣기 — `make_eval_bag.py --bias-mode {constant,deviation} --bias-seed N` (통합 판 12-08, 운영자 「편향 넣어」: 주 평가 입력은 현실적 센서 편향을 포함한다)**
  — 시뮬레이터 잡음은 백색이라 추측항법이 비현실적으로 좋다. `stonefish_slam.eval.nav_bias` 의 실현(`realisations(mode, 1, seed)[0]`)과 데이터시트 크기(DVL
  0.2 %, TRAX2 0.25 deg, FI200P 0.5 deg/h)를 그대로 쓰되(식은 import, 복사 없음) 추측항법 출력이 아니라 센서 메시지에 넣는다: DVL 속도 전 축 x (1 + s)
  (공분산 -1 · 비유한 표본은 그대로), IMU 자세 q -> Rz(e) q (e = b0 + a1 cos(psi - phi) + d (t - t0), psi 는 편향 없는 상대 방위). R(psi + e)(1 + s)v =
  (1 + s)R(e)R(psi)v 라 nav_bias 가 추측항법 궤적에 넣는 것과 같다. 편향 없는 경로는 원본 바이트 그대로. 추정 경로 코드 변경 없음.
  시험 `test_eval_bag_tools.py`(실현 값 일치 · 합성 bag 왕복).

- **확률 루프 클로저 (`core/loop_closure.py`, `loop.enable` 기본 켬 — 기본 동작 변경)**. 손 문턱 대신 자세 불확실도와
  하나의 신뢰수준(`loop.confidence` 0.99, PCM 과 같은 값; FFT 시드 검정도 같은 값을 읽는다)으로 판정한다. 정답은
  읽지 않는다(시험이 소스를 확인). 개발 갈래 `feat/loop-closure` 의 설계 · 측정은 krit 작업 폴더 `tracks/loop.md`.
  - 자격: 과거 키프레임은 차량의 소나 자국이 그 자국을 한 번 완전히 벗어난 뒤에만 후보(자국 = 그 키프레임 점 거리
    5~95 백분위 띠 × 수평 화각). 후보: 상대 자세 분포(두 주변 공분산의 독립 합) 아래 기대 자국 겹침(무향 변환)이
    가장 큰 하나.
  - 정합: 그래프 예측에서 시작한 점 겹침 f(x)(원천 점 중 ρ = 복셀/2 안에 대상 점이 있는 비율)의 국소 최대
    (Nelder-Mead). 유의성: 함께 볼 수 없는 곳에 같은 탐색을 돌린 경험 귀무(서로 다른 값 99 개가 찰 때까지는 후보를
    미뤘다가 그 풀로 검정, PCM 전 다시 검정).
  - 공분산: −log f 의 헤시안(라플라스) × `loop.covariance_scale` 0.041. 눈금은 정답 없이 맞췄다 —
    `scripts/loop_closure_offline.py --calibrate`: 키프레임마다 자료를 공유하지 않는 가장 가까운 앞 키프레임과 같은
    정합을 하고, 항법만의 예측과 그 결합 공분산에 대한 혁신의 NIS 중앙값을 χ²₃ 중앙값에 맞춤(평가 녹화 셋: 0.038 ·
    0.038 · 0.059, 묶어서 0.041).
  - 검증: 그래프 예측 대비 χ²₃ 검정. 일관성: PCM(Mangelson 외 ICRA 2018 의 오차 공분산 — 두 측정 + 두 경로, iSAM2
    결합 주변 공분산), 최소 개수 `loop.min_pcm` 4 는 자료를 공유하지 않는 루프 수로 센다, 창 = max(`loop.pcm_window`,
    min_pcm × source_frames) = 20. 뒤단 Cauchy `slam_loop_robust_c` 3.0.
  - `FactorGraph.update_graph` 는 ISAM2 갱신이 실패하면 False 를 돌려준다(그때 루프는 들어간 것으로 세지 않는다).
  - 덤프(`loop.dump_path`)와 `scripts/loop_closure_offline.py`(같은 그래프를 다시 풀어 변형을 같은 입력에서 견줌,
    `--nav-bias` · `--calibrate` · `--cov-scale`).
  - 프로파일: `slam.yaml` 의 `loop:` 블록. **`real_bag_overrides.yaml` — 실데이터 동작 변경**: 옛 탐색(켬, 5 키프레임마다,
    `cov_samples 0` 이라 루프를 받을 수 없던 상태) 대신 새 모듈이 키프레임마다 시도하고 루프를 넣을 수 있다.
    `loop.source_frames: 3` 은 옛 값 그대로이고, 눈금은 같은 source_frames 3 에서 같은 방법으로 맞춘
    `loop.covariance_scale: 0.065`(시뮬 세 녹화 묶음, 녹화별 0.057 · 0.079 · 0.086 — 쌓는 프레임 수가 헤시안을
    바꾼다). 실소나에서는 맞추지 않았다 — 실 bag 덤프에 `--calibrate` 로 다시 맞출 것. v2.7 프로파일은
    `loop.enable: false`(옛 `nssm.enable: false` 그대로, 판정 대기). 런치 모드 프리셋(localization · mapping)도
    `loop.enable: False`.
  - 판정(오프라인, 같은 덤프 다시 풀기, 세 평가 녹화 × 무편향 + eval-loc 항법 편향 8 실현 = 27 판, P 코어):
    **명백히 틀린 루프 0**(라벨 모호 5 — A-r1 의 같은 쌍, 정답 방위가 −120°/s 로 도는 순간). 같은 27 판에서 검토
    고침 · 눈금 1 판은 틀린 루프 11 개였다. 받음 A-r1 0–39 · A-r2 13–18 · B-r1 0(짧은 경로 57 키프레임: 귀무 풀이
    키 37 에야 차고 서로 독립인 루프 4 개를 모으지 못함). 편향 DR 대비 개선도는 deviation 에서 매끈 최대 +0.27 ·
    인과 +0.17, 루프 끔 대비 가장 나쁜 변화 −0.048 · −0.019(constant 1 · 3, 평균 오차로 0.007 · 0.004 m). 덤프는
    통합 판 이전 추측항법의 녹화 재생이라 통합 판 그대로의 수치가 아니다.

- **옛 루프 탐색(NSSM)을 기본에서 끔 (기본 동작 변경, 통합 판 12-08)** — `slam.yaml` `nssm.enable: false`. 평가 녹화의
  라이브 재생에서 받은 루프 대부분이 틀렸고(A-r1 182 개 중 125 개, B-r1 89 개 중 81 개가 정답에서 1 m 넘게 어긋남 —
  평가 전용 측정), 융합 기본값의 평가는 모두 끈 채로 했다. 대체할 확률 루프 모듈은 아직 합치지 않았다.
  `real_bag_overrides.yaml` 은 예전대로 켬을 명시하고, v2.7 프로파일은 원래 꺼져 있었다.
  → 같은 날 새 루프 모듈로 바꾸고 NSSM 을 지움(위 Added 첫 줄, Removed 첫 줄).

- **평가 · 위치 갈래** (`feat/eval-localization`, 2026-12-07~08). B1 · 추측항법 고침 셋 · 공분산 배선 · 항법 구독 ·
  **융합 기본값**(아래 굵은 줄들)을 빼면 기본값은 모두 기존 동작이다. 측정과 근거는 krit 작업 폴더 `tracks/eval-loc.md`:
  - `stonefish_slam/eval/` — 오프라인 평가. 궤적: N1(끝 오차 ÷ 정답 경로 길이) · N2(5·10·20·50 m 구간
    상대 오차) · N3 · R(τ 0.25·0.5·1·2 m, 방위 5°) · ATE · 방위 RMSE, 정렬 first(주) · umeyama · none.
    지도: M1 부피 정확도 · F-score@τ · Chamfer · 체적 IoU · `compare_maps`(T1 형상 정답 · T2 정답 자세
    지도). 정답은 기록된 bag 토픽에서만 읽는다(`python3 -m stonefish_slam.eval`). 첫 v2.7 재생의
    `metrics.py` 를 옮긴 것으로 그 결과를 최대 차 2.8e-13 으로 재현한다
  - **B1 (기본 동작 변경)** 시뮬 기본 입력이 정답 `/bluerov2/odometry` 에서 추측항법 `/dead_reck/odom`
    (IMU + DVL + 압력)으로 바뀐다. `slam.launch.py` 는 yaml 프로파일들의 `odom_topic` 이 그 토픽일 때만
    `dead_reckoning_node` 를 띄운다(인자 `dead_reckoning`, 빈 값 = 자동). 추측항법 노드의 정답 구독은
    `gt_compare_topic`(기본 '')으로 옵트인
  - **추측항법 센서 읽기 셋 (동작 변경)**: DVL 속도를 센서→동체로 돌린다(`dvl_mount_rpy`, 시뮬 DVL 은
    아래 향 rpy 3.14 0 0 이라 y · z 가 반대였다), IMU 장착을 실제로 적용하고 roll +90° 하드코딩을 뺀다
    (`imu_pose`, 시뮬 0), 압력 기준을 센서 속성으로(`pressure_reference`, Stonefish 는 게이지 — 깊이가
    10 m 얕았다). 장착값은 시험이 `bluerov2.scn` 에 묶는다. tilt30-shallow 추측항법 단독 ATE 0.350 →
    0.049 m, 깊이 오차 −10.07 → +0.016 m, roll 오차 90° → 0°
  - **추측항법 IMU 짝 (동작 변경)**: DVL 표본마다 IMU 자세를 그 stamp 에서 보간한다(SLAM 의 소나–항법 짝과
    같은 `core/lignav.py` `SonarNavPairer`, 회전 slerp). 근사 동기화기(slop 0.1 s)는 추측항법 노드에서 사라진다.
    그 동기화기 아래에서 추측항법 방위는 회전 중 늦었다 — 2026-12-08 평가 녹화 셋에서 방위 오차를 요 각속도에
    맞추면 지연 36 · 44 · 50 ms(상관 −0.76 · −0.88 · −0.92), 회전 중 방위 오차 1.0 · 1.5 · 1.2° 대 직진 0.26°.
    IMU 구독은 KEEP_ALL. IMU 끊김은 DVL 표본을 버리지 않고(끊김을 건너 slerp), 버퍼보다 오래된 DVL 표본은
    버린다. 시험 `test_dead_reckoning_imu_pairing.py`(일정 요 각속도에서 지연 0, ±π 감김 포함)
  - **추측항법 걸음 변위를 가운데 방위로 (동작 변경)**: DVL 걸음(0.2 s)의 동체 변위를 걸음 양 끝 방위의
    가운데로 돌린다(`core/nav_covariance.py` `step_displacement`, 중점 규칙 — 속도 사다리꼴과 같은 2차).
    걸음 시작 방위로 돌리면 회전 중 변위 방향이 dt/2 = 0.1 s 늦는다(1차). 시험
    `test_dead_reckoning_step.py`: 원 궤적에서 길이 오차가 해석 한계 (ω dt)²/24 안, dt 를 반으로 하면 오차
    약 1/4(시작 방위 판은 약 1/2)
  - **ICP 배율 다시 맞춤 (기본값 변경)**: `ssm.icp_covariance_scale` 756.4 → 970.7(`slam.yaml` ·
    `sim_eval_fusion.yaml`). 같은 정답 없는 혁신 일관성 규칙(앞 절반, χ²₃ 중앙값)을 새 추측항법(22157e1)의
    eval-a-r1 에서 — 설정 녹화. 옛 값은 09-02 h2-sim-base-1 · 옛 추측항법(eval-a-r1 에서 옛 추측항법으로는 887).
    오프라인 융합(루프 없음)의 새 추측항법 대비 개선도는 무편향 A-r1 −0.21 → −0.19, B-r1 −0.42 → −0.38,
    A-r2 +0.20 → +0.19 로 거의 그대로 — 루프 없는 융합은 새 추측항법보다 두 녹화에서 나쁘다
  - `ssm.fuse_odometry`(기본 false) — ICP 가 성공해도 항법 증분 인자를 같은 키프레임 쌍에 함께 넣는다.
    false(기존)는 ICP 가 항법을 **대체**하고, 루프가 없으면 그래프가 사슬이라 공분산과 무관하게 ICP
    증분의 합성이 해가 된다(v2.7 에서 SLAM 방위 RMSE 20° 대 항법 0.08° 의 원인)
  - `ssm.icp_covariance`(fixed · point_to_line · point_to_point) · `ssm.icp_covariance_scale` ·
    `ssm.icp_robust_c`(Cauchy, 2.3849 = 95 % 효율 상수), `odom_covariance`(fixed · random_walk) ·
    `odom_noise_density` — 원리적 잡음 모형 노브. 값은 프로파일이 출처와 함께 준다
  - `[INSTR] kf` — 순차 정합마다 두 키프레임 시각 · 항법 증분 · ICP 결과 · 시드 · 채택 · 두 헤시안 공분산
  - 융합(`ssm.fuse_odometry: true`)일 때 새 키프레임의 초기값을 ICP 결과가 아니라 항법 예측으로 넣는다.
    ISAM2 는 넣은 값에서 선형화하므로, ICP 결과에서 시작하면 ICP 인자의 잔차가 0 이라 강건 커널이
    작동하지 않았다(재생 v27-arm-1 에서 확인)
  - `stonefish_slam/eval/noise_calibration.py` — 융합 잡음 모형의 값을 기록에서 정한다: 기준 궤적이
    있으면 항법 랜덤워크 밀도 q 와 median NEES 배율, 없으면 혁신(항법 증분 − ICP 증분)의 median NIS
    일관성으로 ICP 배율(`python3 -m stonefish_slam.eval.noise_calibration`). 수조 · 실해역 재보정 경로
  - `odom_heading_sigma`(기본 0 = 끔) — 항법이 **절대 방위**(AHRS · INS)를 줄 때 키프레임마다 방위 단항
    인자를 넣고 항법 증분은 위치만 묶는다. 절대 방위의 오차는 묶인 백색이라 두 키프레임 차의 분산이
    간격과 무관한 2σ² 인데, 증분(랜덤워크)으로 넣으면 치우친 ICP 가 방위를 끌고 간다(시험: 120 키프레임,
    ICP 치우침 0.3°/키프레임에서 증분 모형 27° 대 단항 0.3°)
  - `stonefish_slam/eval/nav_bias.py` — 평가 조건: 기록된 추측항법 궤적에 실기 규격의 계통 오차(DVL 축척
    0.2 % · 방위 0.25° · 방위 표류 0.5°/h)를 오프라인으로 넣는다. Stonefish 잡음은 백색뿐이라 시뮬 추측항법이
    실기보다 덜 표류하기 때문이다. 방위 0.25° 는 일정 편향(`constant`)과 방위에 따른 한 주기 지자기
    편차(`deviation`) 두 모드로 나눈다. 일정 편향은 추측항법이 시작 방위를 0 으로 두고 평가가 첫 자세를
    맞추므로 지표에서 정확히 지워진다 — `constant` 는 사실상 축척 · 표류만 보고, 남는 방위 오차는 편차다
    (왕복 경로에서 다리마다 부호가 바뀌어 경로 길이에 비례해 쌓인다). 실현값은 시드로 고정해 갈래마다 같은
    오차로 그래프를 다시 푼다(`python3 -m stonefish_slam.eval.nav_bias BAG --mode deviation --out-dir D`).
    추정기에는 들어가지 않는다
  - **추측항법 → SLAM 공분산 배선 (동작 변경, 융합 경로)** — `core/nav_covariance.py`: 추측항법이 걸음마다
    수평 위치 공분산을 표준 선형 전파로 쌓는다. DVL 표본이 유효하면 그 속도 공분산(메시지가 주면 그 값,
    0 이면 규격 `dvl_velocity_spec`), 유효하지 않으면(메시지 공분산 −1 · 비유한 · 범위 초과 — 노드는 마지막
    유효 속도를 유지) 거의 등속 모형(Bar-Shalom 외 2001, 6 장)으로 속도 오차가 랜덤워크
    (`dvl_hold_acceleration_density`)로 자라고, 절대 방위 백색 오차(`imu_heading_sigma`)가 걸음 변위를 옆으로
    돌린다. `/dead_reck/odom` 의 pose.covariance(x · y, yaw)로 내고, slam 융합 경로는 키프레임 증분의 위치
    공분산을 P(t_j) − P(t_i) 를 앞 키프레임 좌표로 돌린 값으로 쓴다 — 보고가 없으면(`/lig_nav`) q 랜덤워크.
    DVL 이 끊기면 그래프가 항법을 덜 믿게 된다. 유지 밀도는 정답 없이 기록에서 정한다
    (`eval.noise_calibration.velocity_hold_density`), DVL 끊김 시험 조건 `eval.nav_bias.apply_dvl_outage`
  - **항법 구독이 표본을 잃지 않게 (동작 변경)** — `odom_qos_profile` 을 KEEP_ALL 로. 키프레임을 처리하는 동안
    단일 스레드 실행기가 돌지 않아, 깊이 20 이력은 그보다 긴 멈춤마다 항법 표본을 잃었고 짝짓기는 그 구멍을
    항법 끊김으로 보고 소나 프레임을 버렸다(평가 녹화 런마다 77 ~ 207 프레임, 기록된 항법 흐름에는 없는 틈).
    항법 메시지는 작고 짝짓기가 정해진 창만 들고 있으므로 읽는 쪽에서 버릴 까닭이 없다. 소나는 깊이 20 유지.
    아래 「v2.7 통합 시나리오 이식」 의 KEEP_ALL 과 같은 변경이다 — 두 브랜치가 따로 넣었고, 합칠 때 주석 · 시험을 하나로 맞췄다
  - **융합이 기본값 (기본 동작 변경, 2026-12-08)** — `slam.yaml`: `ssm.fuse_odometry: true`,
    `ssm.icp_covariance: point_to_line` × 970.7(정답 없는 혁신 보정 — 처음 756.4, 추측항법 고침 뒤 위의 「ICP 배율 다시 맞춤」), `ssm.icp_robust_c: 2.3849`,
    `odom_covariance: random_walk`(추측항법이 공분산을 주면 그 값, 없으면 q [1.12e-3, 1.0e-3, 6.17e-3] —
    평가 장면의 장비 규격), `odom_heading_sigma: 4.36e-3`(TRAX2 0.25°). 세 평가 녹화에서 융합 ≥ 대체
    (대체는 추측항법보다 20–40 배 나쁨), DVL 끊김에서 +0.76 ~ +0.87. v2.7 은 `v2_7_scenario_overrides.yaml`
    에 자기 값(q · ICP 배율 보정). 옛 대체 경로와 고정 잡음은 코드에 남기고 지울 후보로 적음(운영자 승인
    대상). `config/sim_eval_fusion.yaml` 은 이제 기본값과 같다 — 시험이 둘을 묶는다

- **카메라 상대 운동 요인** (`core/visual_odometry.py` · `core/camera_vo_input.py`, `camera_vo.enable` 기본 끔, `feat/camera-vo-factor`, 2026-12-08) — 키프레임 쌍마다 카메라 몸체 Pose2 증분 + 추정 공분산(x `cov_scale`)을 Cauchy(2.3849) BetweenFactorPose2 로 넣는다. 실행 경로에 GT · 장면 모델 없음(영상 · CameraInfo · 장착값 · 추측항법 자세만). 스테레오: ORB 상호 최근접 짝, 옥타브별 잡음(ORB-SLAM 의 층별 정보) · 좌우 행 잔차로 잰 잡음, 역깊이 점, RANSAC EPnP 초기값, 두 시점 스테레오 번들 조정(LM, Schur 소거), 공분산 s^2 sigma^2 S^-1. 좌우 영상 시각이 다르면(보관 시뮬 bag: 우 영상이 32 ms 먼저) 그 사이 몸체 이동을 추측항법으로 넣는다. 영상 시각 ↔ 키프레임 시각은 추측항법으로 옮긴다. 단안: MAGSAC++ 기본행렬 → yaw 만. 보관 스테레오 bag 오프라인(V4, GT 는 평가에만, `tools/camera_vo_offline`): 1.5 s 쌍 290 개 중 192 개 성공, 병진 오차 중앙 6 cm(이동 0.73 m), yaw 0.15°, 축척 1.000, 시차는 메시 광선 대비 편향 0.02 px. NEES 중앙 10(기대 2.4) — 공분산이 아직 약 4 배 낙관적이라 `cov_scale` 을 추측항법 대비 혁신으로 정답 없이 맞춘다. 영상 시각은 GT 대비 약 −75 ms 늦게 찍힌다(`time_offset`)
- **카메라 · 소나 3D 지도의 확률 통합과 지도 평가** (`feat/camera-sonar-map`, 밤샘 cam-b). 센서별
  역센서모형으로 같은 voxel 격자에 로그 오즈 증거를 쌓고 더한다. 손 문턱이 없다. 노드 배선은 아직
  없고 오프라인 스크립트로 쓴다:
  - `core/evidence_grid.py` — octomap 키 정렬의 조밀 증거 격자, `fuse`(채널 합), 판정 사후 0.5,
    사전 p0 = 해상도 / 측정 거리 중앙값. 한 프레임의 voxel 평균은 격자 전체 bincount 로 낸다(정렬 없음)
  - `core/stereo_depth.py` — 좌우 촬영 시각 차(시뮬 34 ms)를 IMU 각속도 · DVL 속도로 보정해 정류,
    SGBM 양방향, 좌우 일관성 혼합 EM 으로 sigma_d 와 화소별 오정합 확률. 카메라 장착은 호출자가
    준다(시뮬 오른쪽 CameraInfo 의 Tx = 0 을 타지 않는다)
  - `core/camera_ism.py` — 첫 표면 거리 = (1 − eps) 가우스 + eps 균일인 광선 모형
  - `core/sonar_ism.py` — 세기 혼합(잡음 · 에코) EM, 고각 호의 voxel 수로 정한 반사 확률, 첫 귀환
    빔 모형. `prior_map=` 를 주면 호를 지도 사후확률로 나눠 갖는 순차 갱신(통합 지도를 주면 카메라가
    소나 고각을 정하는 융합). FLS 빔 배치 · 장착은 장면 파일의 `<specs>` · `<origin>` 에서 읽는다
    (`FlsGeometry.from_mounting`, 손 상수 아님 — v2.7 장면은 FLS 가 10° 아래, 우리 장면은 30°)
  - `eval/map_reference.py` — 장면 메시 → 높이장 · 굴림공 해저면 · 구조물 · 실제 부피, M1a · M1b ·
    2D 마스크 점수(평가 전용). 기지물 목록(종류 · 자세 · 메시 · 부피)이 있으면 그 메시 발자국과
    부피를 M1 정답으로 쓴다(`footprint_labels`, evaluate `--scene`). 목록은 `scene` 부속 명령이
    Stonefish 세계 파일의 static 에서 만든다(기본 도형은 정확한 부피, 모델은 닫힌 메시 부피 — 닫히지
    않은 메시는 표시). `eval/mapping.py` 는 평가·위치 갈래 사본(재적재 때 대체)
  - `scripts/camera_sonar_map.py` — 추출한 bag 프레임 + 자세(slam | dr | gt)로 지도 생성(build),
    정답 메시 대비 평가(evaluate). 지도 자세의 깊이 · roll · pitch 는 압력 · IMU 에서 직접 쓴다 —
    시뮬에서 `dead_reckoning_node` 의 z 는 약 −10 m(게이지 압력에서 대기압을 뺌), roll 은 +90° 어긋난다
  - 시험 `test_camera_sonar_map.py` 19 개(합성 평면 · 바닥 깎기 · 상자 부피 · 잡음 모형 복원 · 호 나눔 ·
    시간 보정 · 장면 장착 읽기 · 기지물 발자국 · 기본 도형 부피)

- **v2.7 통합 시나리오 이식** (김민종 colcon_ws2, 08-26~27 작업, 2026-12-07 수령 — 2026-08-20
  스냅샷(PR #12) 이후 차분, `feat/v27-scenario-port`). 기본값은 기존 동작이다
  (`odometry` · 유효 거리 끔 · `ema` · `slam`) — **단 하나, 항법 구독 QoS 가 KEEP_ALL 로 바뀐다**
  (동작 변경, 아래 `sync_queue_size` 항목):
  - `odom_type: odometry | lignav` — v2.7 bag 의 `/lig_nav`(nav_interfaces/LIGnav, DR)를
    **있는 그대로** 받는다(`core/lignav.py`). `/lig_nav` 는 원점이 출발점인 로컬 프레임이 아니라
    축은 world_ned(GT 와 yaw 차 0.04°)이고 위치에 DR 드리프트가 얹힌 것이다 — 520 s 재생에서 GT
    와 정렬 없이 6.93 m(ATE rmse), 첫 pose 를 맞추면 0.53 m. 추정 경로에 GT 가 없다 — 수조·실해역
    런과 같은 조건. 평가는 첫 pose 를 맞춘다(`traj_2d_error_accumulator` 의 `align_first_pose`). 원본이 쓰던
    GT 로 world_ned 에 고정하는 앵커는 **특권 옵트인** `lignav_gt_anchor_topic`(기본 '' = 끔, 평가·
    기관 간 통합 전용)으로 남긴다. 이 앵커가 실제로 하는 일은 프레임 고정이 아니라 **첫 프레임까지
    쌓인 DR 드리프트(5–7 m)를 GT 로 지우는 것**이다 — 그래서 특권이다. 마지막에 받은 GT 가 아니라 LIGnav stamp 에서 보간한 GT 로 고정하며
    잔차(가까운 표본·마지막 표본 대비)를 로그로 낸다. girona500 bag 의 `/lig_nav` 는 Odometry 라 둘 다
    남는다. nav_interfaces 는 lignav 일 때만 지연 import, package.xml 에 exec_depend
  - `sync_max_delay`·`sync_queue_size`(기본 0.5·20 = 옛 하드코딩), `altitude_topic`(기본
    `/{vehicle}/altitude`). 동기화기는 도착 즉시 slop 안의 가장 가까운 stamp 와 짝을 지으므로, 원본의
    slop 2.0 은 한 스트림이 앞설 때 0.5–1.5 s 떨어진 짝을 만들었다. v2.7 프로파일의 `sync_queue_size` 는 1000
    (설치된 message_filters 로 시뮬레이션, `test_sync_pairing.py`). 실제 짝 시각차는 키프레임마다
    `[INSTR] sync` 줄로 나간다(`[INSTR] counters` 형식은 그대로). `odom_type: lignav` 는 동기화기를
    쓰지 않는다 — 아래 Changed 의 보간 짝짓기. odom 구독의 DDS 히스토리는 KEEP_ALL(처음엔
    `max(20, sync_queue_size)` 깊이였으나 1000 도 느린 재생에서 넘쳤다) — 키프레임을 처리하는 동안 executor 가 멈추면 100 Hz odom 이 깊이 20
    에서 밀려나 그동안 쌓인 소나 프레임이 짝을 잃었다(가짜 bag 20 s: 짝 8 → 40). 기본값(`odom_type: odometry`)에서도 깊이 20 → 무제한이다 — **동작 변경**이며 의도한 고침이다
    (별도 측정 — 평가 모듈의 짝 손실 분석: 시뮬 녹화에서도 5 Hz 항법 27–207 개 버림). 시뮬 경로의 전후 수치는 그
    갈래의 최종 라이브 확인에서 나온다. `sync_max_delay` · `sync_queue_size` 의 뜻은 `odom_type` 에 따라
    다르다(odometry: 동기화기 slop · 스트림당 큐 / lignav: 감싸는 두 표본의 최대 간격 · 항법을 기다리는 소나 프레임 상한)
  - `mapping.pose_source: slam | odom` — odom 이면 2D/3D 지도만 원시 DR pose 로 만든다
    (`types.DeadReckoningPoseView`). 위치추정·발행 pose 는 그대로 SLAM. semantic 역투영도 같은 view
  - `mapping_2d.fusion_mode: ema | max` — max-hold. 원본은 한 프레임 안에서 같은 셀에 떨어진
    샘플 중 마지막 것만 남겼다(fancy-index 대입) — `np.maximum.at` 으로 고쳐 프레임 내부에서도 최댓값이
    남는다(`P4_FLAGS.md` 해결 항목). `ema` 분기는 그대로
  - `sonar.effective_range_max` — 극좌표 영상의 먼 행을 자르고 `num_bins`·`range_max` 를 같이
    줄여 피처·FFT·지도가 짧은 소나를 본다. 원본과 달리 켰을 때만 자른다. semantic 과 병용 불가.
    자르기는 FeatureExtraction 의 행 모형((rmax−rmin)/(n−1))만 정확히 보존한다 — 2D/3D 매퍼
    ((rmax−rmin)/n)와 FFT(rmax/n)는 행 간격이 조금 옮겨진다(FFT 10 m 에서 +3.3 %, 30 m 에서 +0.35 %).
    센서 모형 통일 때 다룬다(`P4_FLAGS.md`)
  - launch 인자 `mapping_pose_source`·`map_fusion_2d`·`effective_range`(빈 값 = yaml)
  - `config/v2_7_scenario_overrides.yaml`(real_bag 프로파일 위에 얹는 v2.7 차분),
    `scripts/run_v2_7_scenario.sh`(하드코딩 경로 → `SCENARIO_DIR`/`KAIST_BAG`·`LIG_BAG`·`WS_SETUP`.
    작업마다 프로세스 그룹으로 띄워 끝날 때 노드를 남기지 않고, 입력 경로·노드 기동·재생 rc 를
    확인해 실패면 0 이 아닌 값으로 끝난다. 재생 구간은 bag 시각 `START_OFFSET`..`END_OFFSET`,
    기록은 sqlite3 기본, 비워 둔 launch 인자 환경변수는 yaml 값을 따른다. 합성 v2.7 꼴 bag 으로만
    끝까지 돌려 봤다),
    `scripts/analyze_tilt_icp_error.py`(docstring 을 main 투영에 맞게 정정)

  **들이지 않은 것.** `sonar.slant_correction: floor` — 피처 점군에서는 main 의 기본
  `sonar.projection: altitude` 와 바닥 해가 있는 격자 313,192 칸에서 최대 차 1.27e-13 m 로 같다
  (`test_floor_projection_equivalence.py`). `[SSM-STATS]` 카운터 — `[INSTR] counters` 가 같은 것을
  센다(large_transform/low_overlap 분리와 동기화 전 raw 메시지 수만 빠진다).

  **그의 v2.7 런과 같은 수치를 기대하지 말 것.** 알고리즘 값은 main 의 `slam.yaml` +
  `real_bag_overrides.yaml` 이다. 그의 config 와 다른 키: `fft_localization.use_dr_rotation`
  (그 true / main false), `max_rotation_error`(0.0873 / 0.1745), DFT refinement(on / off), main 에만
  있는 FFT 파라미터(`rotation_candidates` 등), `mapping_2d.map_2d_resolution`(그 0.1 / main 0.2 — 그의
  지도와 견줄 때 바로 드러나는 차이), `min_pcm`(3 / 4 — v2.7 프로파일은 nssm 이 꺼져 있어 영향 없음). 투영도 FFT 에서 갈린다 — main 의 `sonar.projection:
  altitude` 는 FFT 직교 영상에도 sqrt(r²−h²)(고도가 없으면 r/cos(tilt))를 쓰지만
  (`localization_fft.py`), 그의 `floor` 는 피처에만 걸렸고 FFT 는 r·cos(tilt) 그대로였다.
  v2.7 bag 은 같은 호스트에 있다(12-07 20:00 부터). 수정 전 이식본은 520 s 구간을 두 번, 이 브랜치는
  독립 검토의 120 s 구간(59200–59320 s)을 실 bag 으로 끝까지 재생했다(종료 0, 남은 프로세스 0).

- **FFT 회전을 후보 K 개 중에서 병진 상관으로 고른다** (`exp/tilt30-localization`):
  `fft_localization.rotation_candidates` 신설, 기본 9. 극좌표 위상상관면의 전역 최대만
  쓰던 것을 상위 K 개 봉우리로 넓히고, 각 가설로 병진을 푼 뒤 **병진 상관 피크가 가장
  강한 회전**을 채택한다. tilt 30° 에서 전역 최대가 정답 회전인 쌍은 43% 뿐이었다 —
  극좌표 상관면 하나가 거리 변위와 방위 변위를 동시에 설명해야 해서 피크가 거리축으로
  끌려간다(188쌍 중 94.7% 에서 행 변위 0 아님, 중앙 6.6 px). 정답은 상위 피크 안에 있고,
  어느 것인지는 그 회전으로 병진을 풀어 봐야 답이 나온다.

  캐시된 188 키프레임쌍 오프라인 측정(`experiments/slam-tilt30/offline/eval_fft.py`,
  생산 경로 그대로):

  | `rotation_candidates` | 병진 중앙 오차 | 게이트 0.25 m | 0.5 m | 회전 중앙 오차 |
  |:--|--:|--:|--:|--:|
  | 1 (옛 동작) | 0.364 m | 33.0% | 64.9% | 2.081° |
  | 9 | **0.152 m** | **83.0%** | **93.1%** | **0.288°** |

  반증 대조군이 선택자를 확증한다 — 같은 후보 집합에서 병진 피크가 가장 **낮은** 것을
  고르면 1.291 m / 1.1%, 무작위면 0.504 m / 29.3% 다. 피크값이 실제로 정답을 가리킨다.
  K 는 9 에서 무릎이다: K=15 는 0.139 m / 84.0% 로 미미하게 낫지만 비용이 1.5배고,
  K=25 는 게이트가 83.5% 로 내려가며 회전 오차가 0.288 → 0.480° 로 악화된다 — 후보를
  늘리면 정답이 집합에 들 확률과 가짜 고피크가 섞일 확률이 같이 오른다.

버릴 후보에는 서브픽셀 보간과 피크 분산을 돌리지
  않는다(`estimate_translation(refine=False)`) — `peak_value` 는 상관면의 최대값이라
  보간 *전에* 정해지므로 선택 결과가 자릿수까지 같은데 100배 업샘플 DFT 만 물게 된다.
  이 게이트로 188쌍 945 s → 405 s (2.33배), 결과는 완전 동일. 그래도 K=1 대비 2.5배라
  (쌍당 0.87 → 2.16 s) 실시간 여유가 크지 않다 — bag 재생에서 최적화 전 K=9 런은
  rclpy 단일 스레드 실행기가 막혀 pose 발행이 10배 줄고 자동 폐기됐다.

  선택된 후보의 회전 분산이 공분산에 들어간다. 전역 최대의 분산을 그대로 쓰면 다른
  피크를 골랐을 때 팩터 그래프가 엉뚱한 신뢰도를 받는다.
  `rotation_candidates: 1` 은 옛 동작과 정확히 같고, `use_dr_rotation`(회전 override)은
  탐색을 건너뛴다. 근거·측정 전문은 `.hq/community/posts/finding/019`.

### Known issues

- 2D · 3D 매퍼와 FFT 가 유효 거리로 줄어든 영상을 받는 부분은 시험하지 못했다(#4 일부: 지금 시험은
  `set_parameters` 기하와 콜백 자르기까지).
- **노드가 실시간보다 느리다.** KEEP_ALL 이면 항법을 잃지는 않지만, 노드가 실시간보다 느린 동안은 DDS
  읽기 큐와 대기 소나 프레임이 늘어난다(코드로 막지 못한다). v2.7 120 s 재생 끝에 소나 307 프레임이
  대기 중이었다. 출력(`/slam/odom` · `/slam/pose`)은 다중 스레드 실행기의 별도 콜백 그룹으로 처리에서
  떼었다(Changed 「SLAM 자세 출력을 항법 속도로」). 처리 자체(소나 프레임 · 키프레임)는 아직 실시간보다 느리다
  (평가 녹화 B 라이브: 소나 6206 프레임 중 3650 을 짝지음).
- **출력 도착 지연 (GIL).** 출력 자세의 stamp 는 빠짐없이 항법 속도지만, 키프레임 처리 스레드가 GIL 을 쥔 동안
  출력 스레드가 기다린다. 평가 녹화 B 라이브 1 판: 같은 stamp 의 추측항법 도착보다 중앙 1 ms · p99 0.37 s · 최대
  1.35 s 늦음(0.25 s 넘는 묶음 15 개; 가장 큰 셋은 처리 스레드가 쉬지 않고 프레임을 처리하던 때). 첫 판(항법 두 번
  구독, 처리한 프레임이 적음)은 최대 0.28 s 였다. `cpp/cfar.cpp` · `cpp/pcl.cpp` 바인딩은 계산 중
  GIL 을 놓지 않는다(`ray_processor.cpp` 만 놓음). 어느 호출이 지연을 만드는지는 재지 않았다.
- **`PoseBuffer` 시각 되감김의 한계.** 30 s 버퍼 안에서 되감긴 시각은 비워지지 않고 순서 어긋남으로
  무시된다. 비운 뒤에도 `SonarNavPairer._pending` 에 남은 옛 소나 프레임이 앞을 막을 수 있다. 노드를 매번
  새로 띄우는 `run_v2_7_scenario.sh` 에서는 닿지 않는다.
- **항법 구독 KEEP_ALL 의 재생 효과(v2.7 120 s, 같은 조건 한 쌍).** 깊이 1000 → KEEP_ALL: 구멍에 빠진 프레임
  271 개(가까운 표본 유지 90 + 버림 181) → 0, 노드가 본 항법 최대 간격 7.12 s → 0.01 s. 수신 기록의 실제
  항법 틈(약 200 개, 최대 0.17 s)은 두 런이 같았다. 정확도 개선으로 읽지 말 것(아래 #2).
- **소나–항법 짝 시각 (독립 검토 #2, 근본 고침은 다음 PR)** — `odom_type: odometry`(기본 · sim)의
  동기화기 짝은 오래된 자세를 붙인다(sim 재생 측정: 평균 0.16–0.20 s, 최대 0.49 s; 정답 odometry 입력에서
  키프레임 증분 오차 x 0.07 m · yaw 2–3°). 같은 보간(`SonarNavPairer`)을 sim 에 적용해 보았으나 노드가
  실시간보다 느릴 때 입력 큐에서 항법 메시지를 잃어 퇴행했다(프레임 ~2100 개 중 1528 개 버림, 키프레임
  152 → 94; 유지하면 평균 0.29 s 낡은 표본). 그래서 보간은 `odom_type: lignav` 에만 있다. 근본 고침은
  항법 메시지를 잃지 않게 하는 것 — 항법 구독을 별도 콜백 그룹 · 다중 스레드 실행기로 분리하거나, 큐
  깊이를 항법 속도 × 최대 처리 시간에서 유도한다(평가·위치 갈래).
- **#2 정확도 효과는 입증하지 않았다.** 짝 어긋남 0.04 s → 0 s 는 기제 측정(`[INSTR] sync`)이다.
  오차 개선은 라이브 재생으로 가를 수 없다 — 독립 검토에서 nssm 을 끄고 1 코어로 돌려도 같은 입력의
  재생이 프로세스마다 두 결과로 갈렸다(자세 차 최대 0.48 m). 재생의 `dropped_gap`/`held` 가 남는 것은 위와
  같은 원인으로 추정하나 확인하지 않았다.

### Changed

- **루프 PCM 의 최소 개수 `loop.min_pcm` 4 를 확률 상한에서 유도 (기본 동작 변경, 통합 판 12-08)** — 파라미터 `loop.min_pcm` 삭제.
  자료를 공유하지 않는 루프의 최소 개수 k 는 C(W, k)·α^k ≤ α 를 만족하는 가장 작은 수다(W = PCM 창, α = 1 − `loop.confidence`;
  틀린 루프 k 개가 창 안에서 각각 유의성을 우연히 통과해 서로 일관일 확률의 보수적 상한 — 신뢰수준 · 창에서 값이 나오고 손으로 고른 수가
  없어진다). W = 20, α = 0.01 이면 k = 3(k = 2 는 0.019, 3 은 0.0011). `loop.pcm_window` 기본은 10 → 20 이다(쓰이던 창은
  max(10, 4 × 5) = 20 으로 그대로). `scripts/loop_closure_offline.py --min-pcm` 은 실험용 덮어쓰기로 남고 기본은 유도값.
  판정과 수치는 krit 작업 폴더 `tracks/loop.md` §12.8.

- **SLAM 자세 출력을 항법 속도로 (동작 변경)** (`feat/slam-nav-rate-output`, 12-08). `/stonefish_slam/slam/odom` ·
  `/slam/pose` 를 소나 처리 흐름이 아니라 항법 표본마다 낸다. 자세 = 최신 최적화 키프레임 자세 ⊕ (그 키프레임
  시각의 항법 ⊖ 지금 항법)(SE(2), REP-105 의 map→odom 보정과 같은 꼴), 높이 · roll · pitch 는 항법 표본의 것 —
  옛 출력이 키프레임 아닌 소나 프레임에 계산하던 식 그대로다(`core/nav_rate_output.py`). 보정은 처리가 끝난
  프레임마다(최적화가 키프레임을 옮기면) 바뀐다. stamp 는 항법 표본의 것(전에는 소나 프레임), 공분산은 전과 같이
  최신 키프레임의 것. 항법 구독(KEEP_ALL, 하나)이 자기 콜백 그룹에서 출력을 내고 표본을 대기열(deque)에 넣으며,
  기본 그룹의 소나 콜백이 프레임을 짝에 넣기 전에 그 대기열을 도착 순서대로 비운다. `main()` 은 두 스레드
  `MultiThreadedExecutor`. 소나–항법 짝과 키프레임 처리(피처 · FFT · ICP · 그래프 · 루프 · 카메라)는 기본 그룹
  한 스레드에서만 돈다 — 두 그룹이 나누는 것은 잠금 하나로 지키는 기준(키프레임 자세 · 그 항법 자세 · 공분산),
  항법 대기열(생산자 하나 · 소비자 하나), 한 번 정해지면 안 바뀌는 LIGnav 기준 T0 뿐이다. 옛 출력 경로는 남기지
  않았다(스위치 없음).
  까닭: 출력이 키프레임을 처리하는 동안 멈췄다 — 평가 녹화 B 라이브 재생에서 최대 3.5 s 끊긴 뒤 최대 2.1 m
  건너뛰었고, 6 분에 0.3 m 넘는 건너뜀이 107 번이었다(운영자가 영상에서 본 「갑자기 확확 꺾이는」 곳).
  라이브 재생 B(P 코어, 기본 프로파일, 판마다 1 번 — 효과 주장 아님, 재생은 e9b49a8 로 rebase 하기 전 판):
  고치기 전(integ-b1-2) `/slam/odom` 8.24 Hz · stamp 최대 간격 3.67 s · 0.3 m 넘는 걸음 102 번(최대 1.89 m) →
  5.00 Hz · 0.22 s · 0 번(최대 0.145 m) — 셋 다 추측항법 `/dead_reck/odom` 과 같다. 보정(SLAM − 추측항법)은 출력
  사이에 최대 3 mm 움직였다. 짝지은 소나 프레임 2915 → 3650(녹화 6206 중), 키프레임 145 → 155, 짝 대기 넘침
  0 → 4. 평균 위치 오차(정답은 평가에만)는 SLAM 0.015 m 대 추측항법 0.014 m(항법 stamp 에서; 고치기 전 0.033 대
  0.030 은 소나 stamp 에서라 절대값끼리는 견줄 수 없다). 항법을 두 번 구독(기본 그룹에 짝용 하나 더)한 첫 판은
  실행기가 준비된 구독을 만든 순서로 내놓아 프레임이 밀린 동안 소나가 차례를 가져갔고, 짝 쪽 항법이 늦어
  짝 대기 중앙 4 → 9 · 넘침 82 · 프레임 2595 였다.
  시험 `test_nav_rate_output.py`(옛 출력과 비트 같음 · 경쟁 읽기 · 스레드 간 대기열 · 배선 AST · 콜백).

- **FFT 시드 게이트를 χ² 검정으로 (동작 변경)** (`fix/fft-gate-chi2`, 카메라 가 갈래, 12-08). FFT 위치를
  추측항법 증분과 고정 거리(`fft_localization.max_position_error` 0.25 m, real bag 1.0 m)로 견주던 것을
  d² = (FFT − 추측항법)ᵀ (Σ_FFT + Σ_추측항법 증분)⁻¹ (FFT − 추측항법) ≤ χ²₂(`loop.confidence`, 0.99) 로 바꿨다.
  Σ_추측항법 증분은 항법 인자와 같은 `_navigation_increment_cov`(추측항법이 낸 P(t_j) − P(t_i), 없으면 랜덤워크
  q), Σ_FFT 는 FFT 가 이미 내던 공분산이다. 유의수준은 루프 모듈과 같은 이름 하나(선언되지 않았을 때만 선언).
  `max_position_error` 파라미터는 없앴다. 회전 판정(`max_rotation_error`)과 ICP 뒤 검사는 그대로다(손 문턱).
  까닭: DVL 끊김(B-r1 60 s 라이브)에서 추측항법이 틀린데 기준이 그 추측항법이라, 맞는 FFT 17 개 중 15 개가
  기각되고 ICP 가 추측항법 시드 근처의 틀린 값으로 수렴했다(시드 오차 중앙 0.49 m). 기록을 새 게이트로 다시
  판정하면 끊김 안 13 개를 새로 받아 시드 오차 0.19 m, 정상 구간 받아들임은 4–6 % 줄고(새로 기각된 것은 FFT 0.22 m
  · 추측항법 0.006 m) 시드는 조금 나아진다. 근거 krit `tracks/cam-a.md` B4.12 · B4.13.
  시험 `test_fft_gate_chi2.py`(χ² 경계 · 정상/끊김 공분산 · confidence 한 곳 · 배선 AST).

- **`odom_type: lignav` 의 소나–항법 짝은 소나 stamp 시각의 자세를 보간해 짓는다**
  (`core/lignav.py` `SonarNavPairer`, 독립 검토 #2). 동기화기는 slop 안에 처음 들어온 odom 과 짝을
  지어, 소나가 먼저 오면 짝이 slop 끝(50 ms)에 붙었다 — 키프레임마다 DR 이 40–50 ms 늦었다(실 재생
  120 s 의 `[INSTR] sync` abs_mean 0.0405 s, 마지막 줄 dt=+0.0500). 이제 소나 프레임은 stamp 를 감싸는
  `/lig_nav` 두 표본 사이를 보간한 자세(위치 선형, 회전 slerp — GT 앵커의 보간과 같은 코드,
  `PoseBuffer`)를 받는다. `sync_max_delay` 는 감싸는 두 표본의 최대 간격(끊김 건너 보간하지 않고
  그 프레임을 버려 센다. v2.7 프로파일은 기본 0.5 s 그대로 — 재생된 `/lig_nav` 는 손실이 있어 120 s 에
  0.05 s 넘는 간격이 1 %(최대 0.21 s)라 0.05 s 로 두면 그만큼 프레임이 버려진다.
  간격이 상한을 넘는 끊김에서는 보간하지 않고 가까운 쪽 표본의 자세를 그대로 쓴다(`held`, 옛 동기화기와
  같은 동작) — 실시간보다 느린 노드는 입력 큐에서 항법 메시지를 잃어 흔하다(sim 재생에서 프레임
  ~2100 개 중 1528 개가 이런 구멍에 빠졌다). 가까운 표본도 상한보다 멀면 프레임을 버린다.
  (첫 구현은 쌓인 프레임을 한 콜백에서 몰아 처리해 노드가 `/lig_nav` 를 읽지 못했고 그 구멍 때문에
  482 개가 더 버려졌다 — 이제 호출당 한 프레임.)
  보간 오차는 간격 g 에서 최대 a·g²/8(a=0.5 m/s² 가정, g=0.5 s 에서 1.6 cm)),
  `sync_queue_size` 는 항법을 기다리는 소나 프레임 상한이다.
  `[INSTR] sync` 줄은 같은 필드에 `interp=1 nearest_mean nearest_max gap_max pending dropped_*` 를
  덧붙인다. **`odom_type: odometry`(기본 · sim) 는 동기화기 그대로다.** *(통합 판에서 바뀜: 평가 · 위치 갈래의
  항법 구독 KEEP_ALL 이 입력 큐 손실을 없애, 통합 판은 두 odom_type 모두 이 보간으로 짝짓는다 — 그 갈래의 재생
  확인에서 항법 틈으로 버린 소나 프레임 207 → 19, 그중 12 는 녹화된 항법 흐름 자체의 틈.)* 같은 보간을 sim 에 적용해 재생해 보았으나
  (기본 slop 0.5 s 에서 붙은 항법이 평균 0.16–0.20 s 낡았다) 노드가 실시간보다 느려 입력 큐에서 항법을
  잃었고, 보간은 프레임 ~2100 개 중 1528 개를 버려 키프레임이 152 → 94 로 줄거나(간격 상한에서 버림),
  가까운 낡은 표본을 붙이게(`held` 505 / 610, 평균 0.29 s) 되어 되돌렸다. 시험: `test_lignav.py`(보간 정확도 · 도착 순서 · 끊김 · 상한), `test_sync_pairing.py`(배선)
- **v2.7 프로파일이 `sonar.sonar_tilt_deg: 10.0` 을 덮는다** — 덮지 않아 slam.yaml 의 30° 를 썼다.
  근거: 김민종 v2.7 `bluerov2.scn:276` FLS rpy 1.39626 = 10° 아래, 그의 v2.7 `slam.py:118` 기본 10.0,
  데이터 역산(fls2 463 장 가운데 빔 첫 귀환 ÷ 고도 중앙 2.69 → 가파른 가장자리 21.8°, vfov 20° 에서
  tilt ≈ 12°; 30° 면 1.56 이어야 함. `tracks/eval-loc.md` §14). 가이드 부록의 1.0472 와는 어긋난다.
  방위 투영 · FFT 회전 tilt 보정(꺼짐)에만 영향, 거리 투영은 아님. 시험: `test_lignav_gt_anchor_off.py`
- **`run_v2_7_scenario.sh` 정리 도중 신호** — 정리 중 두 번째 INT/TERM 이 스크립트를 죽여 남은 그룹에
  SIGTERM·SIGKILL 이 가지 않던 것을 고쳤다(`trap '' INT TERM`, 독립 검토 #1,
  `test_run_v2_7_scenario_signals.py`)
- **유효 거리 시험 빈칸 메움** — `_apply_effective_range` 의 `set_parameters` 와 콜백의 영상 자르기를
  slam.py 소스 그대로 실행해 확인한다(`test_effective_range.py`, 독립 검토 #4)
- 문서: `keyframe_max_angular_vel` 은 `odom_type: lignav` 에서 켜도 무력하다(LIGnav 에 각속도가 없어
  `twist.angular` 가 늘 0) — `slam.yaml` · `_lignav_to_world_odom` 에 적었다. CONVENTIONS §2.7 에
  `v2_7_scenario_overrides.yaml` 과 `override_config` 쉼표 겹치기를 더했다

- `slam.launch.py` 의 `override_config` 가 쉼표로 여러 프로파일을 받는다(왼쪽부터 쌓여 뒤가
  이긴다, 경로 하나는 전과 같다) — 같은 bag 계열인 v2.7 프로파일이 real_bag 프로파일의 값을
  복제하지 않고 그 위에 차분만 얹게 하려고(`feat/v27-scenario-port`)

- **tilt 30° 위치인식 확정값 2건을 config 에 반영** (`exp/tilt30-localization`):
  `sonar.projection` `legacy` → `altitude`, `icp.yaml` 의 `TrimmedDistOutlierFilter.ratio`
  `0.8` → `0.4`. tilt30 bag 재생에서 2D mean err 19.888 → 2.741 m (7.3배). 8개 축 30여
  런 중 개선을 만든 것은 이 둘뿐이고 나머지는 전부 동률이거나 악화였다. 지금까지 이
  값들은 런마다 주입만 됐고 repo 에는 없었다. `slam.py`·`feature_extraction_node.py` 의
  `sonar.projection` 선언 기본값도 함께 옮긴다 — `test_standalone_node_defaults.py` 가
  yaml 과의 drift 를 막는다

  `altitude` 인데 고도계 값이 없을 때 FFT 직교변환만 `legacy` 로 떨어지던 것을 점군과
  같은 `inv_cos_tilt` 로 맞춘다 — 시드는 r·cos τ (0.866배), 점군은 r/cos τ (1.155배)라
  τ=30° 에서 1.333 배가 어긋난 채 로그는 `proj=altitude` 라고 정직하게 찍혔다. tilt30
  런은 bag 에 `/altitude` 가 있어 전 구간 `alt_missing=0` 이므로 위 측정치는 영향받지
  않는다 — 발동 조건은 `/altitude` 가 없는 bag(실해역 `gucki_merge`)과 런 시작 레이스다.
  `test_fft_p2c_projection_cache.py` 가 가드한다

- **config 6 → 1, launch 10 → 8, launch 인자 17 → 10** (`refactor/config-consolidation`):
  `sonar.yaml`·`feature.yaml`·`localization.yaml`·`factor_graph.yaml`·`mapping.yaml`·
  `slam.yaml` 은 전부 `slam_node.ros__parameters` 하나였고 launch 가 항상 여섯을 같이
  로드했다 — `config/slam.yaml` 한 파일의 섹션으로 합친다(값은 전부 보존, 코드 기본값에만
  있던 `sonar_topic`·`odom_topic`·`sonar_compressed`·`keyframe_duration_max`·
  `nssm.try_interval`·`publish_point_cloud` 도 적어 파일이 파라미터 카탈로그가 되게).
  `localization.launch.py`·`mapping.launch.py` 는 `slam.launch.py` 에 `mode` 와 플래그만
  넣던 래퍼라 삭제하고 `slam.launch.py mode:=slam|localization|mapping` preset 으로
  흡수(노드의 `mode` 파라미터는 그대로 — launch 만 바뀐다). `ssm_enable`/`nssm_enable`
  인자는 preset 과 yaml 이 대신하고, 평가 관측기 인자 6개는 `evaluate:=true|false`
  하나로, `enable_2d/3d_mapping` 은 빈 값이 yaml 을 뜻하도록(전에는 launch 기본 `true`
  가 yaml 값을 항상 덮었다). 우선순위는 launch docstring 에 한 줄로 고정: slam.yaml <
  method_*.yaml < override_config < mode preset < 명시 인자. 래퍼와 동등하게 mapping preset
  은 2D on/3D off, localization·mapping 모드는 rviz 기본 off(`rviz:=` 빈 값 = 모드별 기본)
- **yaml 루트 키를 `slam_node:` 에서 `/**:` 로** — combined standalone 이 노드를
  `/mapping_2d/slam_node`·`/mapping_3d/slam_node` 로 띄우는데 `slam_node:` 선택자는
  네임스페이스 노드에 **0개** 매칭돼 그 하니스는 지금까지 코드 기본값으로 돌았다
  (codex 검증). `/**` 는 어느 노드든 자기가 선언한 키만 받으므로 feature/FFT standalone
  도 같은 파일을 읽을 수 있게 됐다(전엔 노드명이 달라 dict 로만 받았다). 2D standalone 은
  항상 쓰던 0.1 m/px 를 launch 오버라이드로 유지(slam_node 의 0.2 는 메시지 크기 상한).
  3D standalone launch 의 bare `update_method` 키(선언 안 돼 조용히 버려짐)도 정정
  (같은 파일이 `default_update_method` 를 아직 `slam_node` 키로 읽고 있었다 — `.get()`
  체인이라 예외 없이 폴백 `'log_odds'` 로 떨어져 yaml 의 `iwlo` 가 무시됐다. 직접
  인덱싱으로 바꿔 키가 어긋나면 KeyError 로 터지게 하고, `test_mapping_3d_param_wiring.py`
  가 launch 전체에서 옛 루트 키 참조를 금지한다)
- **거짓말하던 설정 두 건을 살린다**: `mapping_2d.map_2d_resolution` 은 yaml 이 0.1 을
  광고했지만 아무도 읽지 않았고 `slam.py` 가 0.2 를 하드코딩했다 — 이제 파라미터를
  읽고 yaml 값은 실제 값 0.2(동작 불변). `mapping_3d.propagation_radius/sigma` 는 선언만
  되고 mapper 로 전달되지 않아 `config.get` 기본값(2·1.5)으로 돌았다 — 전달한다(같은 값,
  동작 불변). `mapping_3d_standalone` 은 같은 키를 접두사 없이 선언해 yaml 에서 한 번도
  로드되지 않았다 — `mapping_3d.` 접두사로 정합
- 자동 계산은 못 넓혔다: `sonar.*` 중 이미지 메시지에서 나오는 것은 `num_beams`·
  `num_bins`(512×500) 뿐인데 세 모듈이 첫 프레임 전에 각도 테이블을 미리 계산하므로
  지연 초기화 없이는 못 뺀다(N7 god-method 분해와 같이 볼 것). 틸트·FOV·range 는
  메시지에도 TF 에도 없다(시뮬은 `world_ned→base_link` 만 발행) — 크로스 repo 가드
  `test_sonar_tilt_matches_sim_scenario.py` 가 그 자리를 맡는다

### Removed

- **한 번도 성립한 적 없는 CLAHE 재사용 배선을 지운다** (`refactor/dead-clahe-local`):
  `prepare_translation` 이 `cv2.createCLAHE` 를 만들어 `prep['clahe']` 로 넘기고
  `estimate_translation` 이 지역변수로 받았지만, 받아만 두고 아무 데서도 쓰지 않았다 —
  실제 CLAHE 는 `_trans_prep` 가 호출마다 자기 안에서 새로 만든다. 즉 이 배선이 약속한
  후보 간 재사용은 한 번도 일어난 적이 없다. pyflakes 가 `local variable 'clahe' is
  assigned to but never used` 로 잡던 줄이다. 죽은 세 곳과, 그 탓에 미사용이 된 지역
  `import cv2` 두 줄까지 7 줄을 지운다.

  **재사용을 배선하지 않고 지우기만 한다.** 재사용 자체는 수치적으로 항등이다(공유
  CLAHE 와 매번 새로 만든 것이 byte-identical, 순서 무관). 그런데도 켜지 않는 이유는
  이 파이프라인에서 비용이 중립이 아니기 때문이고, `finding/027` 이 그 전례다 — K=15 는
  오프라인에서 분명히 나았는데 온라인에선 무승부였다. 추가 비용이 프레임 드롭을 만들고
  드롭이 키프레임 간격을 넓혀 이득을 정확히 상쇄했다. 속도 향상은 같은 되먹임의 부호를
  뒤집은 것이라, 재사용을 켜면 측정 조건이 바뀐다 — 오프라인 하네스는 쌍 집합이 고정이라
  구조적으로 그 차이를 못 본다. 실제 재사용은 CLAHE 생성 ~K 배 절약으로 값어치가 있으니
  기준선 팔을 붙인 별도 변경으로 다룬다(`finding/059` 가 지적한 누락).

  delta 0 은 실측했다 — `trans_clahe` on/off × `prep` 있음/없음 4 조합 전부에서 삭제
  전후 `estimate_translation` 출력이 완전히 같고, `prep` 은 `clahe` 키만 빠진다

### Added

- **목표물 검출 라벨 채널 (`feat/semantic-labels`, Stage 2/4)**: sim 의
  `stonefish_sonar_yolo` 가 내는 `vision_msgs/Detection2DArray` 를 구독해
  CFAR 피크 픽셀마다 라벨(=클래스 인덱스+1)을 붙이고, 그 라벨을 `/slam/cloud`
  에 다섯 번째 필드로 실어 보낸다(요청의 "PCL XYZI 처럼 3D 좌표에 index 를
  추가"에 해당). 새 ROS-free 모듈 `core/semantic.py` 가 순수 로직을 갖는다 —
  `labels_from_detections`(bbox 안 픽셀에 라벨, 겹치면 나중 것이 이김),
  `detection_rows`(중심+크기 → 모서리, 신뢰도·비정수 class_id 필터),
  `pixel_to_bearing_range`/`sonar_to_pixel`/`slant_range_bearing`(좌표 변환),
  `PendingSemantic`(검출↔키프레임 stamp 짝짓기 큐).
  `feature_extraction` 안에 두지 않은 이유는 그 모듈이 상단에서 `cv_bridge`·
  `cfar` 를 끌어와 `load_module` 로 못 열기 때문이다 — ROS 없는 CI 에서 테스트가
  통째로 빠진다. 대신 `extract_features_with_pixels()` 를 더해 점과 그 점이 나온
  픽셀을 같이 돌려준다(`extract_features` 는 이를 호출하는 얇은 껍데기).

  **검출은 그 키프레임보다 늦게 온다.** YOLO 는 추론 중 프레임을 드랍하므로
  `ApproximateTimeSynchronizer` 로는 멈춘다. 대신 stamp 로 색인한 미결 큐를 두고
  검출 콜백·slam 콜백 **양쪽에서** 짝을 찾아 정확히 한 번 소비한다. 짝을 못 찾은
  항목은 `semantic.pending_timeout`(기본 3 s = 키프레임 간격 × 3) 워터마크를
  넘길 때 만료되며, 그 전까지는 "아직 안 옴"이지 유실이 아니다.

  계측은 `[INSTR] semantic` 한 줄로 따로 나간다(카운터 9종:
  `det_received`·`det_empty`·`det_below_conf`·`det_bad_class`·`det_duplicate`·
  `det_missing`·`det_expired`·`det_matched`·`det_no_labeled_peaks`).

  **`semantic.enable: false` 는 semantic 이전과 같은 산출물을 낸다** — 구독도,
  새 토픽도, 새 `[INSTR]` 줄도 생기지 않고 `/slam/cloud` 는 4필드(XYZI) 스키마를
  유지한다. `vision_msgs` import 조차 `_init_semantic()` 의 조기 return 뒤에
  있어, 그 패키지가 없는 머신에서도 off 런은 그대로 뜬다. (프로세스가 바이트
  단위로 같다는 뜻은 아니다: `semantic.*` 파라미터 5개가 선언되므로
  `ros2 param list` 는 달라지고 `Keyframe` 에 필드 둘이 는다.) 이 동일성이
  A/B 기준선이므로 `test_semantic_off_identity.py` 가 AST 로 못 박는다 —
  PointField 골든 표, `PointCloudXYZIL`·`PointCloudXYZPL` 게이트,
  `[INSTR] semantic` 게이트, 구독·발행자 위치, 기본값, 그리고 **게이트 자신이
  부정 조건에 속지 않는지**(`if not semantic_enable:` 로 뒤집어도 통과하면
  회귀 테스트가 아무것도 안 지킨다).

  검증용 주입기 `scripts/fake_detection_publisher.py` 를 함께 둔다 — 시뮬 씬에
  학습된 클래스(sofa) 자산이 없어 진짜 YOLO 로는 소비 경로를 검증할 수 없다.
  이미지 header 를 그대로 복사해 되쏘므로 `det_missing`/`det_expired` 가 0 이
  아니면 그건 타이밍이 아니라 큐 버그다.

  크로스 repo: 발행자는 `stonefish_sim` 의 `feat/sonar-yolo-detection2d`
  (상대 PR 상호 링크는 본 PR 본문 — `CONTRIBUTING.md` §5).
  `package.xml` 에 `vision_msgs` 를 `exec_depend` 로 추가했다.

- **검출을 pose graph 가 소비한다 — 랜드마크 factor (Stage 4)**: 검출 하나마다
  `BearingRangeFactor2D(X(k), L(j))` 를 ICP·odometry factor 와 **같은 그래프**에
  넣는다. 이것이 "검출 결과가 위치 인식에 사용된다"의 실제 코드 경로이고, 증거는
  `[INSTR] semantic` 의 `landmark_factors_added` 다.

  측정값은 **bbox 중심 픽셀**이다(라벨이 붙은 CFAR 점의 centroid 가 아니라).
  centroid 를 쓰면 bbox 안에 CFAR 피크가 하나도 없는 프레임에서 factor 가 아예
  안 생겨, "검출이 쓰였는가"의 답이 검출기 성능에 의존한다. bbox 중심이면
  **검출 1건 ⇒ factor 1건이 구성상 보장**되고 factor 가 0 이 되는 원인은 검출
  부재·stamp 불일치·ISAM2 실패 셋뿐이라 카운터로 갈린다.

  - `utils/conversions.py` 에 `L(j)` 심볼 추가.
  - `FactorGraph.add_landmark_factor()` — 같은 클래스가 `assoc_radius` 안이면
    재사용, 아니면 새 변수. 한 tick 에 두 검출이 같은 새 랜드마크로 연관돼도
    `values.insert` 는 한 번만 한다(두 번이면 gtsam 이 죽는다).
  - `create_landmark_noise_model()` 신설 — `create_robust_full_noise_model` 은
    covariance 를 받고 `robust_loop_c` 를 고정으로 쓰므로 재사용할 수 없다.
    시그마는 `[bearing_rad, range_m]` 순서(BearingRange2D 의 측정 순서)이고,
    Cauchy c 는 loop closure 와 **독립 파라미터**다 — 오검출률과 오루프율은
    다른 값이다.
  - **원자성**: 새 랜드마크 메타데이터는 `pending_landmarks` 에 두었다가
    `isam.update` 가 성공한 뒤에만 `landmarks` 로 옮긴다. 실패한 tick 의
    id 가 남으면 다음 관측이 존재하지 않는 변수에 연관된다. id 는 재사용하지
    않는다.
  - **`update_graph` 의 키프레임 개수**: `values.size()` → `len(self.keyframes)`.
    랜드마크가 pose 와 같은 `Values` 에 들어가므로 `size()` 는 더 이상 키프레임
    수가 아니고, 검출이 **한 번이라도** 쓰이는 순간
    `atPose2(X(size-1))` 이 존재하지 않는 키를 물어 노드가 죽는다. 포즈 갱신
    루프에는 `values.exists(X(x))` 가드를 둬서, 실패한 tick 때문에 변수가 없는
    키프레임은 dead-reckoning pose 를 유지하고 넘어간다.
  - 랜드마크 위치는 매 tick 최적화 결과로 갱신해 연관 반경이 현재 추정치를
    기준으로 재도록 한다.
  - `semantic.landmark.enable: false` 면 라벨 채널만 돌고 factor 는 안 생긴다.
    `mapping-only` 모드에서도 안 생긴다(factor graph 자체가 안 돈다).

- **3D 복원에 라벨을 얹는다 — 복셀 역투영과 `mapping/cloud_3d` (Stage 3)**:
  점유 복셀을 검출이 그려진 이미지로 **되쏘아** bbox 안에 떨어지는 것에 클래스를
  붙이고, `[x, y, z, prob, label]` PointCloud2 로 발행한다. 요청의 "3D 복원 후
  그 정보를 위치 인식에 사용"에서 3D 산출물에 해당한다.

  C++ 경로를 안 건드리는 이유: `ray_processor` 는 픽셀 인덱스를 C++ 밖으로
  내보내지 않고 OctoMap 노드에는 라벨 슬롯이 없다. 갱신 시점에 라벨을 붙이려면
  `VoxelUpdate`·옥트리 노드·pybind 세 층을 같이 고쳐야 하는데, 역투영은 파이썬
  40여 줄로 같은 결과를 낸다.

  - **경사거리로 역산한다.** `ray_processor.cpp` 는 복셀을
    `x=r·cos(v)·cos(b), y=r·cos(v)·sin(b), z=r·sin(v)` 로 놓으므로 `|P|=r` 이다.
    `mapping_3d._voxel_to_sonar_coords` 는 `sqrt(x²+y²)`(수평거리)를 내므로
    앙각이 0 이 아닌 복셀에서 range bin 이 어긋난다 — 그래서 쓰지 않는다.
    C++ 이 실제로 그 자리에 놓는지는 `test_cpp_extensions.py` 의 왕복 케이스가
    스테이징된 `.so` 로 확인한다.
  - **복셀 중심에는 정확한 픽셀 역산이 없다**(격자에 스냅된 자리라서). 허용
    오차는 복셀 반대각선(`voxel_resolution·√3/2`)을 픽셀로 환산한 pad 다.
  - **수명**: `max_frames` 리셋으로 지도가 비면 라벨도 같이 비운다. 출력은 항상
    **현재 점유 복셀과의 교집합**이라, 점유가 풀린 셀의 라벨은 소비자에게
    도달하지 않는다. 충돌은 나중 관측이 이긴다.
  - **재투영 큐**: `keyframes[last_map_update_kf:]` 는 늦게 검출이 붙은
    키프레임을 다시 돌려주지 않는다. 그래서 검출이 확정된 키프레임을
    `pending_semantic_map` 에 모아 두었다가 map tick 에서 비운다.
  - `⚠️ max_frames` 리셋이 **C++ 옥트리는 안 지운다**는 기존 결함을 이 자리에서
    발견했다 — 배포 기본값(`use_cpp_backend: true`)에서 `max_frames` 가 사실상
    동작하지 않는다. 매핑 정책 결정이라 범위 밖으로 두고 `P4_FLAGS.md` 에 적었다.

- **2차 적대 검증 지적 6건 반영** (agy oracle, ground 4 — codex 는 사용량 한도로
  중단돼 다른 벤더로 다시 돌렸다):
  - **MAJOR**: `semantic.enable: true` + `enable_3d_mapping: false` 조합에서
    `pending_semantic_map` 이 영원히 안 비워져 검출이 붙은 모든 키프레임(점군·
    이미지 포함)이 쌓였다 — 큐를 비우는 곳이 3D map tick 안에만 있었기 때문이다.
    `label_3d` 를 `enable_3d_mapping` 과 묶었다. 라벨링 중 예외가 나도 큐가
    막히지 않도록 `clear()` 를 `finally` 로 옮겼다(안 그러면 다음 틱마다 같은
    예외가 재발한다).
  - **MINOR**: 한 map tick 에서 키프레임이 M 개면 C++ 옥트리를 M+1 번 걸었다 →
    점유 복셀을 한 번만 읽어 넘긴다(`label_voxels_from_keyframe(points=...)`,
    `labels_for_points()` 분리).
  - **MINOR**: 콜백이 `update_graph` 에 닿기 전에 예외로 끊기면 그 키프레임은
    append 되지 않고 다음 키프레임이 같은 X 인덱스를 받는다. 그 상태로 늦은
    검출이 오면 **엉뚱한 pose** 를 조용히 구속했다 → 랜드마크 factor 를 붙이기
    전에 `landmark_pose_key_is_valid()` 로 확인하고, 어긋나면
    `pose_key_mismatch` 로 센다. ⚠️ 이 가드의 첫 판이 **정상 경로까지 막았다**:
    검출이 먼저 와 있으면 키프레임은 아직 append 전이라
    `pose_key == len(keyframes)` 가 맞는데, 동일성만 보면 전부 걸러진다. bag
    재생에서 `landmark_factors_added=0` · `pose_key_mismatch=19` 로 드러났고,
    판정을 순수 함수로 떼어 네 케이스를 테스트로 고정했다 — 단위 테스트 195건이
    이 구멍을 못 잡았다는 뜻이라 그 자체를 기록으로 남긴다.
  - **NIT**: `add_landmark_factor` 가 검출마다 `calculateEstimate()` 로 전체
    Bayes tree 를 다시 풀었다 → `isam.valueExists()`(O(1) theta_ 조회).
  - **NIT**: `config/slam.yaml` 의 `semantic:` 블록에 `label_3d` 가 빠져 있었다
    (선언·문서에는 있는데 파라미터 카탈로그에만 없었다) → 추가하고, 블록이
    선언된 키를 다 담는지 테스트로 고정했다.
  - **NIT**: off 동일성 docstring 의 "파라미터 5개" 를 실제 11개로 정정.

- **bag 재생 A/B 실측** (`data/bags/2026-09-02-bluerov2-lawnmower-tilt10`,
  `--rate 1.0`, `sonar.sonar_tilt_deg:=10.0` 로 bag 에 맞춤, 주입기
  `scripts/fake_detection_publisher.py`). 절차는 `docs/RUN_TEST.md` §4b.

  | 지표 | off | on |
  |:--|:--|:--|
  | `icp_attempted` / `icp_converged` | 112 / 112 (rate 1.000) | 159 / 159 (rate 1.000) |
  | `factor_icp` / `factor_odom` | 111 / 1 | 159 / 0 |
  | `landmark_factors_added` | — | **118** (= `det_matched` 118) |
  | `landmarks_created` | — | 34 |
  | `voxels_labeled` | — | 734,942 |
  | `pose_key_mismatch` · `det_duplicate` · `kf_stamp_collision` | — | 0 · 0 · 0 |
  | `ISAM2 update failed` · `[ERROR]` | 0 · 0 | 0 · 0 |
  | 토픽 | 기존 그대로 | `+/sonar_yolo/detections`, `+/mapping/cloud_3d` |
  | `/slam/cloud` 필드 | `x, y, z, i` (4) | `x, y, z, i, label` (5) |
  | `[INSTR] semantic` 줄 | 0건 | 매 키프레임 |

  **"검출이 위치 인식에 쓰였다"의 증거는 `landmark_factors_added = 118` 이고,
  그 값이 `det_matched` 와 정확히 같다** — bbox 중심을 측정값으로 쓰므로 검출
  1건이 factor 1건이 되는 것이 구성상 보장된다는 설계가 실측으로 확인됐다.

  ⚠️ **절대 개수는 off/on 사이에 비교하면 안 된다.** 소나 구독이
  BEST_EFFORT(depth 20)라 재생 속도·CPU 부하에 따라 프레임이 떨어져
  `icp_attempted` 가 런마다 흔들린다(같은 off 설정을 `--rate 2.0` 으로 돌리면
  60, `--rate 1.0` 이면 112). 회귀 판정은 **수렴률**(양쪽 1.000)과 위 카운터로
  한다. `det_expired=2178` 도 정상이다 — 주입기는 모든 이미지에 검출을 내지만
  SLAM 은 `filter.skip` 을 통과해 키프레임이 된 프레임만 큐에 넣는다.
  `det_missing=47` 의 원인은 **구독 큐가 얕아서가 아니다** — 그 가설로 깊이를
  10 → 100 으로 올려 같은 bag 을 재생한 결과 매칭률이 72 %(118/165) 에서
  31 %(40/128) 로 **떨어졌다**(2026-09-02 실측). 주입기 발행 7,328 건 중 slam
  도달은 두 설정 모두 2.3~2.9 k 로 거의 같다(발행자 history 도 깊이 10 이라
  거기가 상한이다) — 깊이가 바꾸는 것은 전달률이 아니라 **지연**이다. 노드가
  단일 스레드 executor 라 ICP 도는 동안 검출 콜백이 멈추는데, 큐를 깊게 잡으면
  그 정체가 유실이 아니라 지연이 되고, 뒤늦게 꺼낸 검출은 `pending_timeout`
  (3 s) 을 넘긴 키프레임을 찾는다. 오래된 것을 버리는 KEEP_LAST(10) 이 이
  파이프라인에서 옳은 정책이라 **깊이 10 을 유지한다**. 진짜 지렛대는 검출
  콜백을 별도 콜백 그룹 + `MultiThreadedExecutor` 로 빼는 것이고, 그건
  `PendingSemantic`·`semantic_instr` 동시 접근 설계가 선행돼야 한다.
  `det_missing` 은 회귀 지표가 아니라 executor 점유 시간의 대리 지표로 읽는다.
  반증 런 원본은 `.hq/work/project/plan-2026-09-02-semantic-localization/
  ab-2026-09-02-depth100/`.

  주입기의 `every_n` 을 `filter.skip` 과 맞추라던 이전 안내도 **철회한다** —
  주입기와 SLAM 이 각자의 첫 수신 프레임부터 세므로 위상이 맞는다는 보장이 없고,
  한 프레임만 어긋나면 매칭이 0 이 된다. 전 프레임 발행(`every_n:=1`)이 정합을
  보장하는 유일한 설정이다.

  진짜 검출(YOLO)로 하는 데모는 별도 마일스톤이다 — 시뮬 씬에 학습된 클래스
  (sofa) 자산이 없다.

- **`cpp/pcl.py` fallback 의 descriptor 집계를 C++ 과 맞췄다**: 순수 파이썬
  `downsample` 은 descriptor 를 **평균**냈다. 이 채널로 keyframe index 와
  semantic 라벨이 나가므로, 한 복셀에 라벨 1·2 가 섞이면 1.5 가 되고 소비자가
  정수로 자르면 경고 없이 클래스 1 이 된다. C++ 경로(libpointmatcher OctreeGrid,
  `samplingMethod=3`)는 medoid 를 고르므로 정수가 보존되는데, fallback 만 달라서
  `.so` 유무로 라벨이 갈렸다 — 이제 대표점(centroid 최근접)의 descriptor 를
  그대로 쓴다. 점 좌표는 종전대로 centroid 라 ICP 동작은 그대로다
  (`docs/CONVENTIONS.md` §2.9 "C++ 동작을 바꾸면 fallback 도 동기화한다").

- **적대 검증 지적 9건 반영** (codex oracle, ground 4):
  - **BLOCKER**: mapping-only + semantic on 에서 두 번째 키프레임부터 점군 발행이
    `ValueError` 로 죽었다. `frame.update()` 가 점을 넣기 **전에** 불려
    `transf_points` 가 (0,2) 로 굳는데 `labels` 는 N 이라 `np.c_` 가 터진다.
    `aligned_labels()` 로 길이를 `transf_points` 에 맞춘다(ISAM2 실패 tick 도 같은
    불일치를 만든다).
  - **MAJOR**: 워터마크를 키프레임 콜백에서만 돌려, 키프레임이 안 생기는
    구간(정지·특징 없음)에서 큐가 무한히 자랐다 → 검출 콜백에서도 돌린다.
    `/clock` 이 크게 뒤로 뛰면(bag 루프) cutoff 가 후퇴해 이전 epoch 항목이
    영원히 안 만료되므로, 그때는 큐를 통째로 비운다.
  - **MAJOR**: 짝짓기 동률에서 dict 순회 순서가 결과를 갈랐다 → 엄격한 개선일
    때만 갱신해 **먼저 들어온 쪽**이 이기게 했다. 같은 stamp 의 키프레임이
    덮어써지는 사건은 `kf_stamp_collision` 으로 센다.
  - **MAJOR**: 늦게 온 검출이 계측 로그에 안 나타났다 → 매칭 성공 시 검출
    콜백에서도 요약을 낸다. (점군은 다음 키프레임 발행에 실린다 — 전체를 매번
    다시 만드는 함수라 검출마다 부르면 비용이 감당이 안 된다.)
  - **MAJOR**: A/B 절차의 `-p semantic.enable:=true` 는 launch 문법이 아니었다 →
    `slam.launch.py` 에 `semantic:=true|false` 인자를 넣었다. 주입기 문서의
    "`det_expired` 가 0 이 아니면 큐 버그" 도 **거짓**이었다 — SLAM 은
    `filter.skip` 을 통과해 키프레임이 된 프레임만 큐에 넣으므로 나머지 검출은
    정상적으로 만료된다. 판정 기준을 `det_missing == 0` 과
    `landmark_factors_added ≈ det_matched` 로 고쳤다.
  - **MINOR**: off 동일성 주장의 범위를 산출물(알고리즘·토픽·스키마·로그)로
    좁혔다 — 파라미터 5개는 off 에서도 선언되고 `Keyframe` 필드도 는다.
  - **MINOR**: AST 게이트가 `if not semantic_enable:` 로 뒤집어도 통과했다 →
    부정 조건을 거부하고, 그 성질 자체를 테스트로 고정했다.
  - **MINOR**: `class_id` 가 `-1`(라벨 0 과 구분 불가)·`255`(uint8 wrap)여도
    통과했다 → 0..254 범위 밖은 `det_bad_class` 로 버린다.
  - **MINOR**: `det_empty` 가 필터 **뒤** 값을 세어 "검출기가 빈 결과를 냈다"로
    읽을 수 없었다 → 발행자가 보낸 탐지 0건만 센다.

- **위치 추정 파이프라인 계측 I1~I11** (`feat/loc-instrumentation`): "icp 0%" 도
  "DR seed 17%" 도 **분모가 없는 보고**였다 — 어느 경로를 몇 번 탔는지 세는 곳이
  하나도 없었다. 판정은 그대로 두고 세기만 한다. `Localization.ssm_disabled_count`
  (I1, 이 값이 **키프레임 총수 -1** 과 같으면 원인이 알고리즘이 아니라
  `ssm.enable: false` 라는 **설정**임이 확정된다 — 첫 키프레임은 prior 만 넣고 SSM 을
  부르지 않으므로 분모가 하나 작다), `icp_attempted`/`icp_converged`(I2, 비율의 분모),
  `icp_factor_added`/`odom_factor_fallback`/`ssm_init_failed`(I3, factor graph 실제
  구성비 — **odometry factor 수는 뒤 둘의 합**이다. 초기화 실패는 `ssm_init_failed`,
  ICP 를 돌리고 실패한 것만 `odom_factor_fallback` 으로 갈린다),
  seed 출처 분해(I4·I5) · 기각 사유 분리(I6) · `dr_ty` 동시 기록(I7) ·
  FFT `rot_peak`/`trans_peak`/`covariance`/`rotation_fft` 소비(I8·I9·I10) ·
  병진 스케일 비율(I11). 로그 태그는 `[INSTR]`.
  **I4 는 버그 수정이기도 하다** — `fft_is_dr_fallback` 이 write-only 라 DR
  fallback 시드에도 `[FFT_SEED]` 가 붙어 **로그가 거짓을 말했다**. 읽어서
  `[DR_SEED]` 로 분기한다. I8·I9·I10 이 읽는 값은 FFT 가 이미 계산해 반환 dict 에
  실어 보내던 것이라 `localization_fft.py` 는 주석 외에 한 줄도 안 바뀐다.
  I12(tilt A/B 이중 점군)는 오프라인 bag 전용이라 제외했고 I11 이 같은 질문에 더
  싸게 답한다. I13 은 기존 `mean_err` 재사용이라 코드 0줄
- 계측 배선 회귀 테스트 7개 — `slam.py` 는 import-time 에 rclpy·gtsam·cv_bridge 를
  끌어와 path-load 가 닿지 않으므로 AST 로 배선의 **존재**를 고정한다. 막으려는 것은
  값의 오류가 아니라 그 이전 단계, 즉 계측이 조용히 끊겨 로그가 영영 안 나오는
  상황이다. 특히 `fft_is_dr_fallback` 이 다시 write-only 가 되는 회귀를 못 박는다

- **실해역 bag 재생 지원** (김민종 colcon_ws2 통합): `sonar_topic`/`odom_topic`/
  `sonar_compressed` 파라미터로 데이터 소스 전환(기본값은 기존 시뮬 토픽 그대로),
  CompressedImage 디코드(BGR→GRAY 포함), `config/real_bag_overrides.yaml` +
  `config/icp_real_bag.yaml` 프로파일, `launch/slam_real_bag.launch.py`
  (odom→TF 브리지 + real-bag rviz 포함), `rviz/real_bag.rviz`
- **평가 노드 2종 + TF 브리지**: `slam_accuracy_monitor`(GT 대비 ATE/Acc@r/경로 오차),
  `traj_2d_error_accumulator`(SLAM pose vs GT 2D 오차 누적), `odom_tf_bridge`
  (bag의 Odometry를 TF로 재발행). slam.launch.py에서 launch 인자로 on/off
  (`enable_accuracy_monitor`·`enable_traj_error_accumulator`, 기본 on)
- `keyframe_duration_max` 파라미터 — 초과 시 이동량 무관 keyframe 강제(저속 구간
  cadence 유지). 기본 0.0(비활성)으로 기존 동작 불변
- slam.launch.py에 `override_config`(프로파일 yaml 후순위 로드)·`icp_config_file` 인자 추가

### Fixed

- **독립 검토(통합 판 오후 변경) 낮음 항목 정리 (통합 판 12-08)** — 동작 변경은 앞의 셋, 나머지는 글과 import.
  - 항법 대기열(`slam.py` `_nav_inbox`)이 소나가 안 오는 동안 한없이 자라던 것: 짝(`SonarNavPairer`)이 쓰는 이력(30 s)보다
    오래된 표본을 새 표본이 들어올 때 버린다(`NavInbox`, 새 상수 없음 — 짝의 `horizon_ns`). 비우는 때는 그대로(소나 콜백).
  - 루프 인자를 넣다 예외가 나면 이미 그래프에 올라간 인자가 다음 키프레임의 갱신에 들어가고 후보는 안 넣은 것으로 남아
    같은 루프가 두 번 들어갈 수 있던 것: 넣기 전 대기 인자 수로 되돌린다.
  - `odom_noise_density` 선언 기본값 `[0, 0, 0]` 은 검증에 늘 걸려 `slam.yaml` 없이는 노드가 못 떴다: 선언 기본값을
    `slam.yaml` 값(평가 장면 데이터시트 유도)과 같게.
  - 글: `LoopClosure` 문서 문자열(창이 k 를 정함), `slam_icp_noise` 의 지금 역할(위 「지우지 못한 것」 줄 포함), NSSM ·
    `min_pcm` · `pcm_queue_size` 가 남은 사이트 문서 · `CONVENTIONS.md` · `P4_FLAGS.md`, 안 쓰는 import 둘(`Parameter`, `X`).
  - `find_clear_outage.py`: 고도 기록이 창의 처음부터 끝까지(양 끝과 창 안 모든 DVL 표본이 고도 표본 한 주기 안 — 주기는 그 bag 의
    고도 표본 간격 중앙값) 덮을 때만 맑은 창으로 본다. `make_eval_bag.py` 문서 문자열을 코드(공분산 −1 또는 비유한 속도는 건너뜀)에 맞춤.
- **`use_cpp_backend` 에서 `self.octree` 가 `None` 이라 죽던 두 자리**
  (`core/mapping_3d.py`). 둘 다 `config/slam.yaml` 노브만으로 도달하는 크래시였고,
  같은 사실 하나에서 나온다 — C++ 백엔드를 쓰면 파이썬 옥트리는 아예 만들어지지
  않는다(`self.octree = None`).
  - `use_cpp_backend: true` + `use_cpp_ray_processor: false` → 파이썬 광선 경로가
    `self.octree.update_voxel` 을 불러 **첫 프레임**에서 `AttributeError`. C++
    RayProcessor 초기화가 실패했을 때(확장 부재·생성자 예외) 타는 폴백 경로도
    같은 곳으로 떨어졌으므로, "C++ 이 없으면 파이썬으로 폴백한다"는 문서화된
    동작이 실제로는 한 번도 성립하지 않았다. 이제 광선 처리기가 빠지면 백엔드까지
    같이 내린다(파이썬 갱신분을 C++ 옥트리에 넣는 경로는 존재하지 않으므로 절반만
    내리는 상태는 표현할 수 없다).
  - `use_cpp_backend: true` + `max_frames > 0` → 프레임 상한 리셋이 무조건
    `self.octree.clear()` 를 불러 **`max_frames + 1` 번째 프레임**에서
    `AttributeError`. `_reset_map_if_frame_limit()` 로 떼어내 살아있는 백엔드를
    지운다(`voxel_labels` 는 그대로 함께 비운다).
  - `P4_FLAGS.md` 의 이 항목은 증상을 "지도가 계속 누적된다"로 적고 있었다 —
    **정정**: 누적이 아니라 크래시다. 실측으로 확인하고 항목에 정정 배너를 달았다.
  - 회귀 가드 `test/test_mapping_3d_backend_fallback.py` 6케이스. 두 수정을 각각
    되돌리는 뮤테이션으로 실효를 확인했다(각각 2건·1건 red). C++ 확장이 없는 CI
    에서도 `max_frames` 쪽은 스텁으로 판정이 서고, 폴백 쪽은 확장이 없으면 어차피
    생성자가 파이썬으로 떨어지므로 그 환경에서는 vacuous 하게 통과한다.

- **런타임에 C++ RayProcessor 가 던지면 노드가 죽던 것**
  (`core/mapping_3d.py` `_process_all_rays`). 그 `except` 는 "이 프레임만
  파이썬으로 폴백한다"고 적혀 있었지만, C++ 백엔드에서는 flush 대상
  `self.octree` 가 없어 `_apply_octree_updates` 가 `NoneType.update_voxel` 로
  죽었다 — 프레임 단위 실패가 노드 사망이 됐다. 파이썬 옥트리가 없으면
  폴백하지 않고 그 프레임의 지도 갱신만 버린다(지도는 C++ 옥트리에 남는다).
  위의 초기화 시점 폴백과 **다른 자리**다(그쪽은 `__init__`, 이쪽은 매 프레임).
  agy 적대 검증(ground 4) MAJOR 2.
- **늦게 온 검출이 다음 키프레임의 X 인덱스를 빌려 쓸 수 있던 것**
  (`core/semantic.py` `landmark_pose_key_is_valid`). 이 술어는 두 호출 맥락을
  `pose_key == len(keyframes)` 라는 **길이 하나로 추론**하고 있었다. 키프레임
  콜백 안에서는 그것이 정상 신호(곧 append 된다)지만, 늦은 검출 경로에서는
  정반대 — 콜백이 append 전에 끊긴 키프레임의 검출이 그 인덱스를 물려받을
  **다음** 키프레임을 구속한다. 구분을 docstring 이 이미 설명하고 있었는데
  코드에는 없었다. 이제 호출부가 `pre_append` 로 맥락을 명시한다. 현재 코드에서
  offer 와 append 사이에는 early return 이 없어 실제 도달에는 예외가 필요하고
  그러면 노드가 죽지만, 이 술어는 이미 한 번 정반대 방향으로 프로덕션 결함을
  냈으므로 거리로 지켜지던 불변식을 검사되는 불변식으로 바꾼다.
  agy 적대 검증(ground 4) MAJOR 1. 케이스 2건 추가.

### Removed

- **`MappingProfiler` — 헤더만 있는 빈 CSV 만 남기던 프로파일러**
  (`feat/loc-instrumentation`): `start()`·`close()` 는 불리는데 `record_frame()` 의
  호출자가 0이라 매 실행 `/tmp/mapping_profiling.csv` 에 행이 하나도 없는 파일이
  생겼다. `record_frame` 은 `_print_profiling_stats` 안에 있었고 그 호출부는 main
  에서 이미 주석 처리돼 있어 **삭제 전에도 실행된 적이 없다** — 죽어 있던 사실이
  드러난 것뿐이다. 클래스·재수출·배선과 함께, 소비자를 잃은 `enable_profiling`
  ROS 파라미터도 제거했다(효과 없는 노브를 오퍼레이터에게 보여주느니 없애는 편이
  정직하다). **`profiling_enabled` 가 게이트하는 `perf_counter` 체인은 남긴다** —
  `t_ray_total`·`t_octree_total` 이 헬퍼 3개의 반환 시그니처에 박혀 있어 떼어내는
  것이 시그니처 수술이고, 그건 god-method 분해의 범위다
- **호출자 없는 코드 954줄**(`chore/dead-code-cleanup`): Python 메서드 14개
  (`feature_extraction.polar_to_cartesian` 106줄로 `polar_to_cartesian` 이 3벌→2벌 ·
  `FactorGraph` 4개 · `SonarMapping2D` 4개 · `SonarMapping3D` 4개 ·
  `ICP.getCovariance` · `HierarchicalOctree.get_voxel_key`) · `OculusProperty` 의 실
  Oculus 하드웨어 드라이버 군(`configure`·`remap`·72줄 psf 커널·`noise`·부품번호 표,
  216→64줄, 클래스 자체는 살아 있다) · C++ 6개 함수와 헤더 선언
  (`insert_voxels_batch_native` 115줄 · `set_log_odds_thresholds` 바인딩 포함 ·
  `compute_ray_direction` · `find_first_hit` · `world_to_voxel_key` ·
  `compute_intensity_weight`) · write-only 배선 `all_slam_keyframes`(속성·파라미터·
  호출부 전부, 2D 는 저장만 하고 3D 는 docstring 이 "not used in 3D" 라고 적고 있었다) ·
  단일 줄 7건(tf2 Buffer/Listener — `/tf`·`/tf_static` 를 30초 버퍼로 실제 구독하는데
  참조 0이었다 · 중복 `CVbridge` · 미사용 `pose` · `mapping_stats['maps_published']` ·
  미사용 `dt` · `source_pose_info` — `np.linalg.inv` 결과를 안 써서 shgo 의
  prior-covariance 가중이 조용히 무효였다 · `log_odds_threshold`).
  **판정은 이 트리에서 재측정했다** — 계획의 "호출자 0" 은 PR #18·#19 이전 기준이라
  두 건이 이미 틀렸다: `query_cell`(#18 의 `test_cpp_extensions.py` 가 3곳에서 사용)과
  `RayProcessorConfig::bearing_resolution`(`mapping_3d.py:235` 가 설정)은 **삭제하지
  않았다**
- **`config/localization.yaml` 의 절대경로 `icp_config`**: 값이
  `/workspace/colcon_ws/...` 로 이 컨테이너에도 없는 경로다. launch 경로에서는
  `slam.launch.py` 가 이겨 무해했지만 `ros2 run` 직접 실행 시 없는 파일을 읽었다.
  `slam.py:105-107` 의 package-share 기본값에 위임한다

### Changed

- **3D 매퍼의 두 무한 성장 통계 딕셔너리 제거**(P1-8, 메모리 누수): `performance_stats`
  (5개 리스트)와 `profiling_data`(9개 리스트) 모두 상한이 없고, trim 하던 호출부는
  주석 처리돼 있었다. 두 딕셔너리를 읽던 `get_performance_summary`·
  `_print_profiling_stats` 는 호출자가 0이라 같은 커밋에서 함께 삭제했다 —
  나눠 하면 한쪽이 다른 쪽을 깬다. `enable_profiling` 플래그는 남는다
  (`MappingProfiler` CSV 시작이 여전히 읽는다). ⚠️ `profiling_enabled` 가 게이트하는
  `perf_counter` 계측 체인은 **의도적으로 남겼다** — 소비자를 잃었지만 헬퍼 3개의 반환
  시그니처에 박혀 있고 `feat/loc-instrumentation` 이 이 층을 재설계한다
- **`utils/fusion.py::ema_fusion` 시그니처에서 `observation_count` 제거**: 본문이 한
  번도 읽지 않는 파라미터였다. 판정 로직은 불변
- **`utils/` 7개 모듈에 `__all__` 추가**: P4_FLAGS 는 5개로 적었으나 실측 7개 전부다
  (`fusion.py`·`profiler.py` 누락). wildcard 게이트가 `__all__` 을 export set 으로
  읽으므로 각 모듈의 public 심볼 전부를 넣었다
- **주석·docstring 의 사실 오류 4건**: `localization_fft` 의 `# Left` →
  `# Starboard (+y, NED body)`(코드는 정상, 주석만 반대였다) · `CodeTimer` docstring 의
  "Disable output by setting silent = False" → `True` · `conversions.r2g` 의
  `-> gtsam.Pose3` 힌트 제거(Quaternion 분기는 `Rot3` 를 반환한다) · `mapping_3d` 모듈
  docstring 에 C++/Python 두 경로와 갱신법 3종 명시. `dead_reckoning.py` 의 탭 34개도
  공백으로
- **SSM에서 FFT 성공 시 ICP 대체 → ICP 초기해 시드로 변경** (김민종 통합): FFT 변환이
  ICP를 건너뛰던 경로를 제거하고 FFT를 초기 추정으로 넘겨 ICP가 회전·병진을 정밀화.
  검증(LARGE_TRANSFORMATION·overlap)이 FFT 경로에도 항상 적용됨. status에
  `[FFT_SEED]` 표기
- `FactorGraph.update_graph`가 매 갱신마다 전체 keyframe 대신 최근 10개 윈도우만
  재갱신(루프 클로저 대기열이 있으면 전체 갱신) — 장기 주행에서 O(N) 비용 상한
- `nssm.try_interval` 파라미터(기본 1=기존 동작): N keyframe마다만 루프 클로저 시도
- `publish_point_cloud` 파라미터(기본 true=기존 동작): 실데이터에서 콜백 스레드를
  ~30s 블로킹(N=45 실측)하던 클라우드 발행을 끌 수 있게 게이트
- SLAM odom 출력에 pose covariance 복사(기존엔 0으로 발행)
- `mapping_combined_standalone.launch.py`에 `use_sim_time` 인자 전파

- **메인 파이프라인 3D 갱신법이 설정 의도대로 IWLO로 동작** (`fix/audit-bugs`,
  런타임 수치 변경): `slam_node`가 `mapping_3d.{update_method,sharpness,decay_rate,
  min_alpha,use_cpp_ray_processor}`를 선언·전달하지 않아 `config/mapping.yaml`의
  `update_method: 'iwlo'`가 조용히 무시되고 항상 log_odds로 동작하던 3중 단절을 배선.
  3D intensity threshold도 2D 값(10) 대신 `mapping_3d.intensity_threshold`(35)를 사용.
  launch 기본값은 하드코딩 대신 mapping.yaml에서 해석(standalone launch와 동일 패턴).
  **닫힌루프 맵 품질은 RTX4070 실기 sign-off 이월**(P4_FLAGS). method YAML의
  무소비 키(`intensity_max`·`occupied_threshold`)는 제거(하드코딩 실측 근거 주석화)

### Added

- README Docker 설치 안내 — 전용 배포 repo
  [`stonefish_bringup`](https://github.com/HERO-Lab-POSTECH/stonefish_bringup) 참조
  (sim과 동일 이미지에 slam 포함 — C++ 의존성·`.so` 확장까지 이미지 빌드에서 완결)
- 협업 규칙 `CONTRIBUTING.md` + PR 템플릿 (발효 2026-07-23)
- README Testing 섹션 (pytest용 pybind11 `.so` 스테이징 절차)

### Removed

- `fft_localization.min_ppr`·`reject_on_failure` 파라미터 제거 — 선언·로드만 되고
  검증 경로 어디서도 미적용이던 dead knobs (참조 전수 추적으로 확인, 동작 불변)
- **동작 불변 dead code 일괄 정리** (grep 재확증 후 삭제, `.so` 재빌드·37 passed 불변 확인):
  - `utils/conversions.py::pose223` (0 호출자; `pose322`·`build_rgb_cloud`/`n2r`는 live 유지)
  - `core/cfar.py::CFAR.detect2`/`self.detector2` + `cpp/cfar.cpp`의 `ca2`/`soca2`/`goca2`/`os2`
    C++ 함수 4종과 PYBIND11 바인딩 (`.detect`/`.detector`만 실사용; `calc_WGN_pfa_*`는 threshold
    계산에서 호출돼 live 유지)
  - `cpp/pcl.py`(Python fallback)·`cpp/pcl.cpp`(pointmatcher/PCL 백엔드) 양쪽의
    `remove_outlier`·`density_filter` — 비대칭 삭제 방지를 위해 양쪽 호출자 0 동시 확증
    (`pcl.ICP`/`match`/`downsample`은 live). 부수적으로 orphan된
    `sklearn.neighbors.NearestNeighbors` import(pcl.py)와
    `pcl/filters/radius_outlier_removal.h`/`pcl/point_types.h` include(pcl.cpp) 정리
  - `utils/sonar.py::OculusProperty.deconvolve`/`.polygon`/`.plot`/`.adjust_gamma`
    (`remap`/`configure`/`__str__`은 live 유지)
  - `utils/visualization.py`의 `apply_custom_colormap`·`colorline`·`make_segments`·
    `plot_cov_ellipse`·`ros_colorline`·`plot_polygon` (`make_color_rgba`는 모듈 로드시
    `colors` dict 구성에 6회 호출되는 live로 확증 후 유지; `ros_colorline_trajectory`·
    `ros_constraints`도 live)

### Fixed

- **`ssm.enable`·`nssm.enable`·`fft_localization.enable` 을 다시 켠다**
  (`fix/localization-config-restore`): `fc84203`(IWLO 매핑 수정)이 "설정 파일
  최적화" 한 줄 아래 세 플래그를 껐고 — 로컬라이제이션 결정이 아니었다 — 그 뒤로
  기본 launch 는 ICP·FFT 에 **도달조차 못 했다**(`initialize_sequential_scan_matching`
  이 status=False 를 돌려 odometry factor 만 남김. 계측: 336 키프레임에
  `icp_attempted=0`). 켠 뒤 lawnmower 424 s bag 재생에서 `icp_attempted=216
  icp_converged=216 seed_fft=188 seed_dr=28 reject_pos=32`, 예외 0. 시뮬 odometry 가
  무노이즈 GT 라 ICP 를 켜면 `2D err` 가 0→~1 m 로 커지는 것은 정상이다(이월 큐 N2 종결)
- **`sonar.*` 코드 기본값을 `sonar.yaml` 에 맞춘다** — 이탈점은 `core/slam.py` 하나
  (`sonar_tilt_deg` 10→30, `range_max` 30→40). `SonarMapping2D` 생성자 기본값과
  docstring 도 정합(기준면은 **수평면 아래 각** — 코드가 `cos(tilt)` 를 수평거리 계수로
  쓴다). `test_standalone_node_defaults` 가 `sonar.*` 를 선언하는 다섯 파일 전부를 yaml 에 묶는다
- **소나 틸트 크로스 repo 가드** `test_sonar_tilt_matches_sim_scenario.py`:
  `bluerov2.scn` 의 `<origin rpy>` 를 Rz·Ry·Rx 로 합성해(Stonefish
  `ScenarioParser.cpp:4211`) 센서 +Z 시선의 하향각을 구하고 `sonar_tilt_deg` 와 비교한다.
  .scn 의 roll 은 **연직 기준**(roll 0 = 바로 아래)이라 하향각 = 90° − roll 이고, 현재
  시뮬은 10°(roll 80°) vs config 30° 로 어긋나 있다 — sim `54636c6` 이 roll 을 틸트로
  오독한 결과. 정본을 정할 때(A2)까지 `xfail(strict)`; 맞춰지는 순간 XPASS 로 실패해
  마커 제거를 강제한다. 형제 sim 체크아웃이 없으면 skip
- **WEIGHTED_AVERAGE 3D 갱신법이 목표 확률에서 발산** (`fix/loc-critical`, 런타임 수치
  변경): `cpp/octree_mapping.cpp`가 절대 log-odds를 OctoMap의 **가산** API
  `updateNode(key, float, bool)`에 넘겨, 같은 관측을 반복하면 확률이 유지되지 않고
  clamp 상·하한으로 밀려났다(실측: 강도 255는 0.8176→0.97, 강도 40은 0.1928→0.03).
  인접 IWLO 분기와 같이 delta로 변환. `config/mapping/method_weighted_avg.yaml`이 이
  경로를 직접 선택하므로 사용자 도달 가능
- **순수 Python ICP fallback이 `config/icp.yaml`을 무시** (`cpp/pcl.py`): `loadFromYaml`이
  print 한 줄짜리 no-op이라 libpointmatcher 없는 환경에서 오퍼레이터 튜닝이 조용히
  버려졌다. 이 fallback이 실제 구현하는 두 값(`MaxDistOutlierFilter.maxDist`,
  `CounterTransformationChecker.maxIterationCount`)만 반영하고 나머지 키는 이름을 찍어
  경고한다. `TrimmedDistOutlierFilter.ratio`는 **의도적으로 미반영** — 옮기면 P4a에서
  고친 centroid 편향 버그가 되살아난다
- **ISAM2 예외가 SLAM 노드를 미션 중간에 종료**: `isam.update()`·`marginalCovariance()`가
  무가드였다. 가드하면서 대기 중인 `graph`/`values`를 `finally`로 반드시 비운다 —
  안 비우면 오염된 factor가 큐에 남아 매 키프레임 재push되고 ISAM2가 노드 수명 내내
  영구 실패한다. `marginalCovariance` 실패 시 odometry noise model의 공분산을 대입해
  `verify_pcm`의 2차 크래시를 막는다(`RuntimeError`·`IndexError` 양쪽 포착)
- **NSSM 큐가 루프 없는 구역에서 영구 고착**: `nssm_queue`가 새 성공적 loop closure로만
  trim돼, 차량이 루프 없는 구역으로 나가면 큐가 비지 않아 `update_graph`의 pose 갱신이
  남은 미션 내내 O(N) 전체 이력 경로로 되돌아갔다. `update_graph`에서도 같은 기준으로
  aging
- **잠복 크래시·계약 결함 6건**: `verify_pcm`이 `cov=None` 후보에서 LinAlgError
  (`nssm.cov_samples: 0` 조합) · `MinCovDet.fit`의 `LinAlgError`가 `except ValueError`를
  빠져나가 ROS2 콜백 밖으로 전파 · `fft_localization_node`의 무가드
  `np.frombuffer().reshape()` · `set_adaptive_params`만 입력 검증 부재
  (`adaptive_threshold`는 6곳 나눗셈 분모, `0.0`이면 NaN이 옥트리에 영구 기록) ·
  `RayProcessor` 바인딩의 `py::keep_alive<1,2>()` 누락(non-owning raw pointer의
  use-after-free) · `slam.py:1254`가 `ret2` 대신 `ret`에 대입(형제 정답 `:1158`)
- `ray_processor.cpp`의 intensity 임계 비교를 strict `>`로 통일 — 생성 시점(`:314`)과
  merge 시점(`:179`)이 갈려 있었다. `final_log_odds = free_sum + occupied_sum`이라 합은
  동일하므로 동작 보존적 일관성 정리이고, 나머지 전 경로가 이미 strict `>`
- **2D 맵 좌표에서 `range_min` 항 누락** (`fix/map-and-metrics`, 맵 출력 변경):
  `_accumulate_keyframe_into_map`의 `local_x_raw`가 `(fan_h - yy - 0.5) *
  range_resolution`뿐이라, `polar_to_cartesian_image`가 행을 `x = range_max -
  range_resolution * YY`(`range_resolution = (range_max - range_min)/rows`)로 만드는
  것과 어긋났다. 전 맵 점이 `range_min`만큼(config 0.5 m, tilt 30°에서 수평 0.433 m)
  차량 쪽으로 밀렸다. 위치추정 경로는 이 함수를 타지 않아 pose는 불변
- **`gaussian_sigma_factor`가 프로덕션 3D 경로에 전달되지 않음** (런타임 수치 변경):
  `mapping_3d.py`가 C++ config를 둘 만드는데 `dda_config`에만 넘기고
  `RayProcessorConfig` 빌드에는 빠뜨려, `slam_node`가 실제로 쓰는 경로에서 오퍼레이터
  노브가 무효였다. 기본값도 갈려 있었다 — Python 셋은 모두 2.5인데
  `cpp/ray_processor.h`만 3.0이라 같은 노브가 경로마다 다른 의미였다. 헤더를 2.5로
  통일. 어떤 YAML도 이 키를 설정하지 않으므로 지금까지는 항상 기본값이 이겼다
- **드리프트 지표가 윈도 RMSE를 누적 거리로 나눔** (`slam_accuracy_monitor`):
  분자는 롤링 윈도(최근 500쌍, 매 호출 SE(2) 재정렬)인데 분모 `total_distance`는
  리셋이 없어, 주행이 길어질수록 실제 드리프트와 무관하게 `drift_total`이 0%로
  `acc_total`이 100%로 수렴했다 — 해상시험 평가 목적과 정반대. 분모를 같은 윈도의 GT
  경로 길이로 바꾸고 이름을 `drift_window`·`acc_window`로 정정(로그 전용 지표라 토픽
  영향 없음). `total_distance`는 `dist_total=`로 같은 줄에 유지
- **standalone 노드 소나 기본값이 `sonar.yaml`과 모순**: 두 노드 모두 "defaults match
  sonar.yaml" 주석 아래 `range_max=15.0`·`sonar_tilt_deg=10.0`을 선언했으나 실제
  yaml은 40.0·30.0이다. 파라미터 파일 없이 돌리는 standalone 실행에서 2.7배 range
  오차와 20° 틸트 오차가 조용히 들어갔다. (config 30° vs 시뮬 실물 80° 문제는 별건으로
  계측 후 판단 — 여기서는 기본값을 config에 맞출 뿐)
- `feature_extraction_node`의 feature cloud가 `header.frame_id`는 소나 메시지에서
  가져오면서 `header.stamp`만 벽시계를 썼다. 한 헤더의 두 반쪽이 다른 출처라 시간 동기가
  불가능하다(형제 `fft_localization_node.py:161`이 정답). 현재 구독자 0이라 미래
  소비자를 위한 정합
- `stonefish_slam/__init__.py`의 `__all__`에서 누락된 `pcl` 모듈 추가 —
  `cpp/__init__.py`(cfar·dda_traversal·octree_mapping·ray_processor·pcl 5종 모두 import+export)와
  정합
- `docs/CONVENTIONS.md` §2.9의 `CMakeLists.txt` add_library 줄번호 인용 drift 정정
  (cfar 115→124, dda_traversal 149→158, octree_mapping 205→214, ray_processor 250→259,
  pcl_module 297→306, octree_mapping_core STATIC 183→192 — grep 재측정)
- `docs/RUN_TEST.md`의 `core/slam.py` Subscriber 줄번호 인용 drift 정정 (465-466 → 463-464)

### Changed

- `fft_localization_node`(standalone) 기본값 4개(verbose/erosion/sigma/truncate)를
  slam.yaml 튜닝값과 정렬 — slam_node FFT와 동일 조건으로 비교 가능

### Fixed

- README 설치 blocker: `libpointmatcher-dev`(jammy에 없음) → `ros-humble-libpointmatcher`
- README Quick Start: `path_following.launch.py` → 실존하는 `path.launch.py`
- README 토픽 표: `/{vehicle}/dvl_sim` → 실제 발행 토픽 `/{vehicle}/dvl`
- `fft_localization_node` 주석의 거짓 주장 정정 (기본값이 slam.yaml과 다름 — 동작 불변)

## [0.4.0] - 2026-06-24

**P4 알고리즘·수치 정확성 + 의도적 동작 변경.** P3까지의 동작 보존 철칙이 끝나는 단계 — 수치 버그 수정·표준 정합·ROS 그래프 정렬·god-method 분해를 위해 런타임/수치/frame_id를 의도적으로 바꿨다. 검증 기준이 "이전과 동일"에서 "의도대로 올바른가"로 전환됨. 9개 모듈 통째 정독 + 외부 표준 조사 + 적대 검증(0 refuted) + ralplan 합의를 거친 87개 진단에서 도출. 모든 변경은 executor 작업 + code-reviewer 독립 검증(전건 APPROVE, 0 blocker).

### Removed
- **`kalman_node` 일괄 제거** (P4a T-A1): legacy-dead 노드 — `kalman.py`가 부재 패키지 `uuv_sensor_ros_plugins_msgs`를 import해 실행 시 크래시, launch 참조 0, 출력 토픽(`kalman_odom`/`kalman_path`) 구독처 0, H 행렬이 0으로 하드코딩돼 필터 자체가 무기능. 4중 증거로 dead 확정. `core/kalman.py`·`core/kalman_filter.py`(전적으로 kalman.py 전용)·`nodes/kalman_node.py`·`test/test_kalman.py`·CMakeLists install 블록 제거. live한 `dead_reckoning`은 불변(`stonefish_msgs.DVL` 사용, 공유 코드 없음).

### Fixed
- **octree leaf size = 2×resolution 버그** (P4a T-A3, `octree.py`): `_update_recursive`가 `node.size <= resolution*2`에서 재귀를 멈춰 모든 leaf voxel이 `2*resolution` 큐브(의도 부피의 8배)였음. 생성자 계약·OctoMap 표준(Hornung 2013)·`world_to_key` 양자화와 모순. `<= resolution + 1e-9`로 수정(epsilon 가드).
- **DDA free-space voxel corner bias** (P4a T-A4 part1, `mapping_3d.py`): `voxel_center = key * resolution`이 cell 모서리를 가리켜 shadow 검증에 half-voxel 편향. `key`는 floor 양자화 인덱스(C++ `dda_traversal.cpp` `world_to_key` 확인)이므로 cell 중심은 `(key + 0.5) * resolution`. Python fallback 경로와도 정합. (free 영역 반전 + first-hit 정의는 FLS 이미지 row 규약 + live-sim 검증 필요라 시뮬레이터 단계로 연기 — part2 #37.)
- **Python ICP fallback wrong-transform** (P4a T-A5, `cpp/pcl.py`): perfect-overlap cloud에서 잘못된 transform으로 수렴. P4_FLAGS의 float32 가설은 실증 반박(float32/float64 바이트 동일). 실제 원인은 고정 `outlier_ratio=0.8`이 100% 겹침에서도 대응점 20%를 잘라 Kabsch centroid를 편향시킨 것(TrICP, Chetverikov 2002는 trim 비율 = 실제 overlap 요구). `0.8 → 1.0`으로 수정(`max_correspondence_distance=3.0`이 실제 outlier 거부). C++ 경로(libpointmatcher, 런타임 live)는 0.8이 옳아 불변. xfail 제거 + atol 1e-6 정밀 테스트 추가.
- **dead_reckoning depth 하드코딩 0.0** (P4b T-B1/T-B2, `dead_reckoning.py` + 신규 `core/depth.py`): `curr_depth`가 항상 0이라 z 추정 불능. 주석 처리됐던 식은 1000배 단위 오류(절대 Pa를 kPa 상수로 나눔) + Z-up 부호 오류로 수면에서 -9990m 반환. 순수 함수 `pressure_to_depth()`를 `core/depth.py`로 추출 — `h = (P - 101325) / (1025 * 9.80665)`, NED z-down(수면→0, 10m→+10, P4_FLAGS의 Z-up 식과 부호 반대). `offset=2.5` fudge 제거. (SLAM은 현재 sim의 odometry를 직접 구독하므로 이 수정은 DR 노드 자체 출력만 바꾸고 맵은 DR 재배선 전까지 불변.)

### Changed
- **robust Cauchy loss를 loop closure에 연결 + PCM 수치 안정** (P4c T-C2/T-C3, `factor_graph.py`): `create_robust_full_noise_model`이 dead code(caller 0)였고 loop closure 팩터가 non-robust Gaussian을 써 outlier loop에 무방비였음. `add_loop_closure`(NSSM)에만 robust=True 연결, SSM·odometry는 non-robust 유지(표준 관행: odometry reliable, loop만 robust). Cauchy `c=1.0 → 3.0`(3σ에서 weight 0.5, 보수적; config `slam_loop_robust_c`로 조정). 근거: AEROS 2022, Mangelson et al. ICRA 2018, GTSAM robust noise model 문서. `verify_pcm`은 `np.linalg.inv(cov)` → `np.linalg.solve(cov, error)`(near-singular에서 더 안정, well-conditioned 동치). PCM 임계값 11.34 = chi2.ppf(0.99,3)는 표준 부합이라 무변경, 주석에 출처 명시. (궤적 개선 효과는 시뮬레이터 검증 필요 — 코드는 배선·스케일의 올바름까지만 증명.)
- **전역 frame_id를 `world_ned`로 통일** (P4d T-D1, `slam.py` 8곳 + `visualization.py` 1곳): SLAM 출력 메시지가 전역 프레임에 `"map"`/`"{rov}_map"`(ENU 명명)을 쓰는데 3D 경로·시뮬레이터는 이미 `world_ned`(NED)를 씀. Stonefish가 전역을 NED로 발행하므로 single/multi-ROV 양 경로를 `world_ned`로 통일. REP-105 `odom→base_link` TF 체인과 child_frame_id body 프레임은 의도적 보존(결정: "전역 프레임만"). TF는 identity라 좌표 변환 없이 이름만 정합. 의도적 REP-103/105 비순응(근거 `docs/CONVENTIONS.md` §2.0).
- **콜백 `SLAM_callback_integrated` → `slam_callback_integrated`** (P4d, `slam.py`): PEP 8 snake_case, 3곳(정의·등록·주석).
- **C++ 확장 누락을 침묵하지 않고 경고** (P4a T-A5, `cpp/__init__.py`): `except ImportError: pass`가 모든 `.so` import 실패를 삼켜, 확장 없는 빌드가 pure-Python fallback(특히 덜 정밀한 `pcl.py` ICP)을 표시 없이 실행. 누락 모듈명과 degrade 내용을 명시하는 경고 1건을 emit. `.so` 존재 시 동작은 불변.

### Refactored
- **god-method 분해 — 동작 보존** (P4e T-E1/T-E2, `mapping_3d.py`): `process_sonar_ray`(274줄)를 29줄 조율자 + 3 헬퍼(`_detect_hits`·`_update_free_space_voxels`·`_update_occupied_voxels`)로, `process_sonar_image`(240줄)를 75줄 조율자 + 3 헬퍼(`_prepare_image_frame`·`_process_all_rays`·`_apply_octree_updates`)로 분해. public 시그니처 불변, 순수 코드 이동(code-reviewer가 라인 단위 문자 동등 확인). characterization 테스트를 분해 **전** 작성(oracle), mutation testing으로 비공허성 증명. 인프라: `conftest.py`에 `load_factor_graph`·`load_mapping_3d` fixture 추가(패키지 `__init__`의 cv_bridge import 체인 우회로 clean env 로드).

### Verification
- clean env(`env -i /usr/bin/python3 -m pytest -q`) 베이스라인 **37 passed, 0 xfail**(P4 시작 13+1xfail → 37 passed로 단조 증가).
- 모든 동작 변경은 TDD(수치 버그는 RED→GREEN) 또는 characterization(refactor) + code-reviewer 독립 검증(전건 APPROVE, 0 blocker).
- `package.xml` version 0.3.1 → 0.4.0(SemVer minor — 의도적 동작 변경).

### Notes
- **노드명 `slam_node` 충돌 가정 반증**(측정): 모든 launch 경로가 단일 `slam_node`를 실행하고, 둘을 함께 띄우는 유일한 경로(`mapping_combined_standalone`)는 `PushRosNamespace`로 분리(`/mapping_2d/slam_node` vs `/mapping_3d/slam_node`)해 전체 노드 경로가 고유. 이름 공유는 config YAML 네임스페이스 재사용 목적의 의도적 설계 — 버그 아님, P4 수정 범위에서 제외.
- **토픽 rename 불필요**(측정): SLAM 발행 토픽을 sim이 구독하는 것 0개(완전 단방향). 양방향 계약은 sim→slam의 `/{vehicle}/odometry|fls/image|dvl|imu|pressure`뿐(vehicle_name 파라미터 동기화) — 불변.
- **알려진 한계**: `process_sonar_image` characterization은 identity pose만 써 transform 합성 *순서*를 검증 못 함(분해는 라인 동등으로 이미 증명). 순서 고정 테스트가 전체 실행 시 flaky라(원인 미규명) 거짓 안전망 대신 docstring에 한계 명시 — 향후 합성 수정 시 isolation-stable 테스트 작성.
- **연기**: T-A4 part2(free 영역 반전 + first-hit 정의)는 FLS 이미지 row 규약 확정 + live-sim 검증 필요라 시뮬레이터 단계로 이월(#37).

## [0.3.1] - 2026-06-24

### Changed
- **P3 기업표준 재구조화 — 동작 보존** (2026-06-24): 명명·구조 컨벤션 통일 + import 정리 + 모듈화. 런타임/수치/토픽그래프 변경 없음(pytest 16→20 passed + 1 xfailed, live 동작 불변).
  - **import 정리**: wildcard import 17곳 제거 — 정적 게이트로 dead/live 분류 후 dead 10곳 삭제 + live 7곳 명시 import화. 우리 소스 `from X import *` 0개. (CONVENTIONS §2.2 절대 import 표준 준수)
  - **dead code 제거**: `core/slam.py`의 미사용 `pointcloud2_to_xyz_array`(+orphan `import struct`) 삭제.
  - **포맷 통일**: `core/dead_reckoning.py` 코드 들여쓰기 탭→4-space(PEP 8, AST 동등 보존).
  - **모듈화**: `core/mapping_3d.py`의 무상태 변환 함수 `create_transform_matrix`·`pose_msg_to_transform`를 클래스 메서드에서 모듈 레벨 함수로 추출(실행 statement AST 동등).
  - **메타데이터**: `package.xml` version 0.1.0→0.3.1(CHANGELOG 정렬). CONVENTIONS 줄번호 drift 정정·P3 안전망 절·P4 백로그 추가. P4_FLAGS wildcard 17곳 동기화 + 신규 후보(depth 무력화·docstring 탭) 기록.
  - **안전망 추가**: `test/static_import_gate.py`(AST 정적 게이트), `test/test_wildcard_gate.py`(wildcard 분류 동결), `test/test_octree.py` adaptive 0.3 config 커버갭. rclpy/gtsam 부재 환경 대응(런타임 binding은 P4 sign-off).
  - **P4 격리**: 노드명 'slam_node' 3중충돌·standalone 노드 구조·god-method 분해·수치버그(pressure 1000배·ICP float32·fusion·Joseph)·frame_id world_ned 통일 등은 동작 변경이라 P4(`P4_FLAGS.md`).

### Added
- **Combined Mapping Standalone Launch** (2025-12-11): 3D/2D 매핑 동시 실행 지원
  - 파일: `launch/mapping_combined_standalone.launch.py`
  - 기능: GroupAction + PushRosNamespace로 3D 매핑과 2D 매핑을 독립적 네임스페이스에서 동시 실행
  - 효과: 단일 실행으로 3D/2D 통합 매핑 가능
- **FFT Localization - Periodic Decomposition** (2025-12-10): Moisan 2011 기반 spectral leakage 제거
  - 기능: `_periodic_decomposition()` 메서드로 Moisan periodic-plus-smooth decomposition 구현
  - 효과: Border effect 제거로 FFT 수행 전 spectral leakage 감소
  - 변경: `compute_phase_correlation()`에 `apply_periodic_decomp` 파라미터 추가
  - 새 파라미터: `slam.yaml`에 `periodic_decomposition.enable` (기본값: true)
  - 참고: Moisan, L. "Periodic Plus Smooth Image Decomposition", J Math Imaging Vis 39, 161-179 (2011)
  - 파일: `localization_fft.py`, `config/slam.yaml`
- **DFT Subpixel Refinement 구현** (2025-12-10): Guizar-Sicairos 2008 기반 국소 최적화
  - 기능: DFT를 이용한 FFT correlation peak의 subpixel 정밀 위치 계산
  - 효과: subpixel 정밀도 0.1 pixel → 0.01 pixel 향상 (10배 개선)
  - 새 파라미터: `dft_refinement.enable`, `dft_refinement.upsample_factor`
  - 파일: `localization_fft.py`, `config/slam.yaml`
- **Python 버전 호환성 개선** (2025-12-08): 동적 Python 버전 감지로 모든 Python 버전 지원
  - 변경: CMakeLists.txt에서 하드코딩된 python3.10 → `${Python3_VERSION_MAJOR}.${Python3_VERSION_MINOR}` 사용
  - 효과: .so 파일 설치 경로 자동 결정
  - 파일: `CMakeLists.txt`
- **IWLO Free Space Carving 최적화** (2025-12-08): Range-weighted log_odds 직접 사용
  - 새 API: `insert_point_cloud_with_intensity_and_logodds()` 추가
  - 개선: ray_processor에서 계산한 range-weighted log_odds를 octree에 직접 삽입
  - 효과: Free space carving 성능을 log odds 방법과 동등하게 개선
  - 파일: `octree_mapping.h`, `octree_mapping.cpp`, `ray_processor.cpp`
- **IWLO 강도 가중치 구현** (2025-12-08): Sigmoid 함수 기반 intensity 가중치
  - 새 함수: `compute_intensity_weight()` 추가
  - 기능: 높은 강도(>127) → occupied 강한 업데이트, 낮은 강도(<127) → 약한 업데이트
  - 파일: `core/ray_processor.cpp` (라인 530, 599)

### Changed
- **파라미터 이름 통일** (2025-12-08): YAML 설정값 정상 로드 확보
  - 변경: `intensity_threshold` → `mapping_3d.intensity_threshold`
  - 파일: `mapping_3d_standalone_node.py`
- **Standalone 매핑 노드 개선** (2025-12-08): 설정 파일에서 업데이트 메소드 읽기
  - 변경: 하드코딩된 update_method → mapping.yaml에서 동적 로드
  - 파일: `launch/mapping_3d_standalone.launch.py`
- **IWLO 파라미터 최적화** (2025-12-08): 성능 및 안정성 개선
  - 파일: `config/mapping.yaml`, `config/method_iwlo.yaml`

### Fixed
- **FFT Phase Correlation fftshift 순서 오류** (2025-12-10): 위상 정보 왜곡 수정
  - 문제: `compute_phase_correlation()`에서 fft2 직후 fftshift 적용으로 위상 정보 왜곡
  - 원인: fftshift를 잘못된 시점에 적용하여 표준 phase correlation 구현에서 벗어남
  - 수정: fftshift를 ifft2 이후에만 적용 (표준 FFT phase correlation 구현에 따름)
  - 효과: 회전/병진 추정 정확도 향상
  - 파일: `localization_fft.py` (라인 420-431)
- **DFT Upsampling 좌표 계산 버그** (2025-12-10): Subpixel refinement 정밀도 향상
  - 문제: `_upsampled_dft()`에서 row_center/col_center를 계산하고 사용하지 않음
  - 원인: DFT가 항상 원점 근처를 샘플링하여 subpixel 위치 정확도 저하
  - 수정: Guizar-Sicairos 2008 논문에 따라 초기 offset 중심으로 DFT 샘플링하도록 수정
    * row_center, col_center를 이용한 올바른 좌표 변환 적용
    * DFT 샘플링 범위를 offset 주변으로 정확하게 계산
  - 효과: Subpixel refinement 정확도 향상 (회전/병진 모두)
  - 파일: `localization_fft.py` (라인 533-551)
  - 참고: Guizar-Sicairos, M., Thurman, S. T., & Sinclair, G. (2008) "Efficient subpixel image registration algorithms", Opt. Lett.
- **Occupied/Free Space 처리 통합** (2025-12-08): 높은 물체 윗면 업데이트 문제 해결
  - 문제: 높은 물체의 윗면이 한 프레임에 업데이트되지 않음
  - 원인: Free space와 Occupied 처리 방식 불일치
    * Free space: 각 voxel마다 픽셀 확인 O
    * Occupied: vertical fan 전체를 무조건 occupied (픽셀 확인 X)
  - 수정: DDA 기반 통합 처리
    * DDA 범위를 first_hit 포함하도록 확장
    * 각 voxel에서 (range, bearing) 픽셀 직접 확인
    * hit 픽셀 → occupied 업데이트
    * no-hit + range < first_hit → free 업데이트
    * no-hit + range >= first_hit → shadow (업데이트 안함)
    * 기존 separate occupied 처리 제거
  - 효과: 모든 voxel에 동일한 픽셀 검증 로직 적용
  - 파일: `ray_processor.cpp`
- **Free Space에서 실제 픽셀 확인** (2025-12-08): Shadow 영역이 free space로 업데이트되는 버그 수정
  - 문제: first_hit_map만 확인하고 실제 픽셀을 확인하지 않아 shadow 영역이 free로 업데이트됨
  - 원인: first_hit 앞이면 무조건 free로 가정 (실제 픽셀의 hit/no-hit 확인 안함)
  - 수정: 각 voxel의 (range, bearing)에 해당하는 polar 이미지 픽셀을 직접 확인
    * hit 픽셀 → skip (occupied 처리에서 담당)
    * no-hit + range < first_hit → free
    * no-hit + range >= first_hit → shadow (업데이트 안함)
  - 파일: `ray_processor.cpp`, `ray_processor.h`
- **Occupied 처리 Shadow Check 추가** (2025-12-08): Multi-hit 상황에서 shadow 영역 hit 무시
  - 문제: Multi-hit bearing에서 가장 먼 hit도 occupied로 처리됨
  - 원인: find_first_hit()가 FAR→NEAR 스캔으로 가장 먼 hit 반환, 모든 threshold 이상 hit 처리
  - 수정: 각 hit의 range를 first_hit_map[bearing_idx]와 비교하여 shadow 영역 hit skip
  - 효과: first hit (가장 가까운 hit) 근처의 hit만 occupied로 처리
  - 파일: `ray_processor.cpp` (라인 461-472)
- **섀도우 판정 거리 타입 수정** (2025-12-08): 수평 거리 → 슬랜트 거리 (3D 거리)
  - 문제: floor/ceiling voxel이 자유 공간으로 오표기됨
  - 원인: 3D 실제 거리가 아닌 2D 수평 거리 비교
  - 수정: 3D Euclidean distance 사용
  - 파일: `core/ray_processor.cpp` (라인 439)
- **find_first_hit() 반복 방향 수정** (2025-12-08): FAR→NEAR → NEAR→FAR
  - 문제: 가장 가까운 hit를 먼저 찾지 않음
  - 원인: 거리가 먼 것부터 검사하는 역순 반복
  - 수정: NEAR→FAR로 변경 (compute_first_hit_map과 일관성 유지)
  - 파일: `core/ray_processor.cpp` (라인 571)
- **Occupied 처리 루프 방향 수정** (2025-12-08): first_hit→size() → 0→first_hit
  - 문제: first_hit 이후의 hit들이 처리되지 않음
  - 원인: 루프 범위가 first_hit부터 끝까지인데, first_hit 자체와 그 이상 거리의 hit들을 누락
  - 수정: 0부터 first_hit까지만 반복 (first_hit 포함, 그 이상은 shadow로 처리)
  - 파일: `core/ray_processor.cpp` (라인 461)
- **IWLO 섀도우 영역 오탐 수정** (2025-12-08): 고정 bearing width로 인한 섀도우 감지 실패 해결
  - 문제: Multi-hit 광선에서 HIT1과 HIT2 사이의 섀도우 영역이 자유 공간으로 잘못 업데이트됨
  - 원인: `is_voxel_in_shadow()` 함수가 고정 `bearing_half_width` (약 5도)를 사용하여 인접 bearing만 감지
  - 수정: 거리 기반 동적 각도 범위 계산 (`voxel_angular_extent = config_.voxel_resolution / voxel_range`)
    * 모든 bearing 내에서 최소 first_hit 확인
    * `voxel_range >= min_first_hit`이면 섀도우로 표시
  - 파일: `ray_processor.cpp`
- **디버그 로그 제거** (2025-12-08): 프로덕션 환경 최적화
  - 파일: `ray_processor.cpp`, `octree_mapping.cpp`
- **IWLO Free Space Carving 버그** (2025-12-08): Free space intensity 및 alpha 중복 적용 수정
  - 문제: IWLO에서 free space carving이 동작하지 않음
  - 원인: Free space intensity가 0.0으로 설정되어 있고, alpha가 이중으로 적용됨
  - 수정:
    * `ray_processor.cpp`: free space intensity를 0.0 → 1.0으로 변경
    * `octree_mapping.cpp`: alpha 이중 감쇠 제거 (log odds 방식과 일관성 유지)
  - 효과: IWLO 방식에서 free space carving이 log odds와 동등하게 동작
  - 파일: `ray_processor.cpp`, `octree_mapping.cpp`

### Cleanup
- **디버그 코드 제거 및 주석 정리** (2025-12-08): 약 64줄의 디버그 통계 및 cerr 출력 제거
  - 제거 항목: 통계 변수, 성능 프로파일링 cerr 메시지
  - 간소화: "CRITICAL FIX" 주석 정리
  - 수정: 미사용 파라미터 경고 처리
  - 파일: `core/ray_processor.cpp`

---

## [0.3.1] - 2025-12-08

### Fixed
- **Occupied Voxel Elevation 계산 오류** (2025-12-07): bearing 0도 포인트 깊이 불일치 수정
  - 문제: Occupied voxel 처리 시 불필요한 perspective correction 적용으로 이중 보정 발생
  - 원인: Stonefish는 이미 3D Euclidean distance를 제공하므로 추가 보정 불필요
  - 증상: Bearing 0도(정면)에서 생성 포인트가 다른 bearing보다 얕게 표시
  - 수정: `actual_elevation = nominal_vertical_angle` 로 변경 (perspective correction 제거)
  - 파일: `stonefish_slam/core/mapping_3d.py`
- **FLS Perspective Projection 보정** (2025-12-07): 3D 매핑 곡면 왜곡 수정
  - 문제: Stonefish FLS는 perspective projection 사용, 같은 vertical sample이 곡면 형태
  - 기존: 모든 bearing에서 동일한 vertical_angle 적용 (평면 가정)
  - 수정: bearing에 따른 실제 elevation 계산 (`arcsin(tan(v)/sqrt(tan²(b)+tan²(v)+1))`)
  - 효과: 가장자리(±65°)에서 Z 오차 0.5m(57%) → 0, 회전 시 갈고리 왜곡 제거
  - 파일: `ray_processor.cpp`, `ray_processor.h`, `mapping_3d.py`
- **Adaptive Protection 로직 복원** (2025-12-04): `updateNode()` 전에 확률 확인 필수 (알고리즘 정확성)

### Added
- **3가지 확률 업데이트 방법** (2025-12-04): `log_odds`, `weighted_avg`, `iwlo` 지원
- **C++ RayProcessor IWLO 지원** (2025-12-04): intensity 기반 가중 업데이트
- **FFT 기반 로컬라이제이션** (2025-12-01): polar sonar image로 rotation/translation 추정

### Changed
- **3D 매핑 성능 최적화** (2025-12-04):
  - Phase 2: Search radius 캐싱 (5-10ms 개선)
  - Phase 3: NumPy 경계 제거, C++ 네이티브 경로 (10-15ms 개선)
  - Phase 4: 중복 계산 제거 (<5ms 개선)
- **C++ 백엔드 55x 성능 개선** (2025-12-04): Python 22s → C++ 340ms
- **exp() LUT 최적화** (2025-12-04): 256-entry lookup table

### Fixed (2025-12-01)
- FFT rotation center 버그 (top → bottom center)
- FFT range resolution 계산 오류 (`range_max/rows`)
- FFT rotation 부호 오류

---

## [0.3.0] - 2025-11-30

### Added
- **C++ 백엔드**: OctoMap 기반 3D 매핑, pybind11 바인딩
- **OpenMP 병렬화**: 28 스레드 지원
- **Adaptive protection**: 저확률 voxel 보호

### Changed
- **Config 구조 모듈화**: sonar.yaml, feature.yaml, localization.yaml 등 분리
- **Launch 파일 개선**: OpaqueFunction 패턴으로 조건부 파라미터 처리

---

## [0.2.0] - 2025-11-15

### Added
- **ICP 기반 scan matching**: Point-to-point, point-to-plane 지원
- **Factor graph SLAM**: GTSAM 기반 pose graph 최적화
- **Loop closure (NSSM)**: Scan context 기반 장소 인식

### Changed
- **CFAR 특징 추출**: CA-CFAR, GOCA-CFAR 알고리즘 C++ 구현

---

## [0.1.0] - 2025-10-01

### Added
- **기본 SLAM 구조**: Dead reckoning, keyframe 관리
- **2D 매핑**: Occupancy grid 기반
- **ROS2 통합**: Humble 지원, launch 파일
