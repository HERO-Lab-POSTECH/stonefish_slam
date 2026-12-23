# stonefish_slam — 코딩 컨벤션 & 작업 프로세스

> **작업 전 필독.** 이 문서는 `stonefish_slam`(단일 ROS2 패키지: SLAM 코어 + pybind11 C++ 확장)에서
> 코드를 추가·수정·리팩토링할 때 따라야 할 두 가지를 규정한다: **(1) 코딩 컨벤션**(이 repo의
> *실제 코드*에서 귀납한 규칙, 추측 아님) + **(2) 작업 프로세스 게이트**(구현 전 분석·조사 의무).
>
> 이 규칙은 P3(2026-06)부터 적용한다. 컨벤션은 이 repo에 *이미 존재하는 다수 패턴*에서 근거를
> 인용해 도출했다 — 새 규칙을 발명한 것이 아니라 집을 짓던 방식을 명문화한 것이다.

---

## 1. 작업 프로세스 게이트 (먼저 읽을 것)

P1·P2에서 테스트·CI 안전망을 깔았지만 본 코드는 거의 손대지 않았다. P3부터는 **실제 동작을
바꾸는 변경**이 시작되므로, 모든 비자명한 작업은 아래 5단계 게이트를 **순서대로** 통과한다.
"간단해 보여서 바로 고침"이 이 프로젝트에서 가장 위험한 안티패턴이다. SLAM 코어는 gtsam
factor graph·C++ 확장과 얽혀 있어 한 줄 변경의 파급이 넓다.

| 단계 | 무엇을 | 산출물(증거를 남길 것) |
|:---|:---|:---|
| ① 정독 + 의존성 추적 | 대상 코드를 줄 단위로 읽고, 그것을 import/호출하는 곳·그것이 의존하는 곳(C++ `.so` 경계 포함)을 모두 추적 | "누가 이걸 쓰나" 목록 (grep/LSP 근거) |
| ② 자료 조사 | ROS2 Humble 관행·gtsam API·numpy/scipy/sklearn·pybind11·SLAM 도메인 관행을 공식 문서로 확인 (기억 금지) | 인용 URL/문서 근거 |
| ③ 설계 | 변경 범위·인터페이스·하위호환·Python/C++ 경계 영향·테스트 전략을 먼저 글로 적음 | 설계 노트 (.sp/ 또는 작업 브리프) |
| ④ 구현 | 설계대로 최소 변경. 기존 스타일을 따름(§2) | diff |
| ⑤ 검토 | 별도 패스(자가승인 금지)로 정합성·테스트·회귀 확인 | 테스트 결과 + 리뷰 |

**게이트 운용 원칙**
- **추측 금지·증거 우선.** 파일 경로·함수 시그니처·동작은 *읽어서* 확인한다. "아마 이럴 것"으로 코드를 쓰지 않는다.
- **단계별 산출물을 남긴다.** 분석·조사 결과를 `.sp/`(scratch)나 작업 브리프에 기록해, 검토자가 *왜* 그렇게 고쳤는지 추적할 수 있게 한다.
- **authoring과 review는 분리한다.** 같은 컨텍스트에서 자기 작업을 승인하지 않는다. 검토는 별도 에이전트/패스로 한다.
- **C++ 경계는 양쪽을 본다.** `cpp/` 바인딩이나 `.so` 모듈 동작을 바꾸면 Python wrapper·순수파이썬 fallback(§2.9)·CMake 빌드를 함께 확인한다.
- **규모에 맞게 조절.** 3–4줄 자명한 수정에 5단계 전부를 강요하지 않는다. 로직·수치·인터페이스·다중파일·C++ 경계를 건드리면 전체 게이트, 오타·주석은 ④⑤만.
- **3-Strike / 15분 규칙.** 같은 접근이 3번 실패하거나 한 문제에 15분 막히면 방법을 바꾼다.

---

## 2. 코딩 컨벤션 (이 repo의 실제 패턴)

### 2.0 명명·구조 표준 — 외부 근거와 대조

이 절은 §2.1~2.3의 명명·구조 규칙이 *왜* 맞는지를 권위 있는 외부 표준으로 뒷받침한다.
표준은 **강제(normative — ROS RMW/RCL 코드나 REP가 실제로 거부)**와 **관행(practice — 커뮤니티 norm,
린터 수준)**으로 나뉜다. slam은 단일 패키지 + pybind11 C++ 확장이라 sim과 빌드·import가 다르며, 어긋나는 지점은 명시한다.

| 항목 | 외부 표준 | 등급 | 이 repo 현황 | 출처 |
|:---|:---|:---|:---|:---|
| 패키지명 | 소문자 영숫자+`_`, 알파벳 시작, 2자↑, `__`·하이픈·대문자 금지 | **강제** | `stonefish_slam` 준수 | [REP 144](https://ros.org/reps/rep-0144.html) |
| 빌드 시스템 | 순수 Python은 ament_python(setup.py) | 사실상 강제(툴체인) | ⚠️ **setup.py 없음** — `CMakeLists.txt`(ament_cmake+Python). C++ pybind11 확장 때문에 의도적 선택. 표준 ament_python과 다르나 C++/Python 혼합 패키지의 정당한 형태 | [design.ros2.org/ament](https://design.ros2.org/articles/ament.html) |
| 내부 서브디렉토리 | `core/`·`nodes/`·`utils/`·`cpp/` 세부 레이아웃 | **신뢰할 출처 없음**(공식 규정 없음) | 자유롭게 분리 — 표준 위반 아님 | (none) |
| 노드명 문자 | 영숫자+`_`만, 숫자시작·`/` 금지 | **강제(RMW)** | 문자 규칙 준수 | [rmw validate_node_name.c](https://github.com/ros2/rmw/blob/master/rmw/src/validate_node_name.c) |
| 노드명 고유성 | 동시 실행 노드는 고유 이름 필요 | **강제** | ⚠️ **위반**(아래 발견 참조) | RMW |
| 토픽/서비스명 문자 | `[a-zA-Z0-9_/~{}]`, `//`·`__` 금지, `~/foo`(≠`~foo`) | **강제(RCL)** | 준수 | [design.ros2.org/topic names](https://design.ros2.org/articles/topic_and_service_names.html) |
| 토픽 상수 | — | — | 중앙 `utils/topics.py`에 `UPPER_SNAKE_CASE` 상수로 집약(좋은 패턴, 권장) | (이 repo 관행) |
| 파라미터 dot notation | `sonar.horizontal_fov`·`offset.x` 중첩 표기 | 관행(정식 char spec 없음) | dot notation 사용 | [design.ros2.org/parameters](https://design.ros2.org/articles/ros_parameters.html) |
| 함수·변수 | lower_snake_case / 클래스 `CapWords` / 상수 `UPPER_WITH_UNDER` / 비공개 `_` | **강제(PEP 8)** | 대체로 준수(비공개 `_` 접두는 비일관 — 새 코드는 일관 적용) | [PEP 8](https://peps.python.org/pep-0008/) |
| import — wildcard | "Wildcard imports (`from <module> import *`) should be avoided" | PEP 8 권고 / Google 암묵 금지 | ⚠️ **위반**(일부 모듈 wildcard, 레거시 — 새 코드 금지) | [PEP 8](https://peps.python.org/pep-0008/) / [Google](https://google.github.io/styleguide/pyguide.html) |
| docstring | 모든 public 모듈/함수/클래스 + Google Args/Returns/Raises | PEP 257 권고 | 커버리지 불균일 — 새 코드는 채움 | [PEP 257](https://peps.python.org/pep-0257/) |

**좌표계 — REP 103/105 (★중요, sim과 다름)**
- ROS 표준(REP 103)은 world에 **ENU**, body에 **FLU**를 1차로, NED는 `_ned` 접미사 secondary frame으로 허용한다. REP 105는 표준 프레임 `earth→map→odom→base_link`를 규정(`map`은 Z-up=ENU 정렬).
- **전역 프레임 = `world_ned`(NED)로 통일**(P4d 결정, 2026-06-24). 근거: Stonefish 시뮬레이터가 전역 프레임을 NED로 발행하며(`core/slam.py:904` 주석 "Simulator provides world_ned → base_link_frd directly"), slam의 모든 출력 메시지가 그 NED 전역 위에서 동작하므로 전역 frame_id를 `world_ned`로 맞추는 것이 sim과 정합한다. 이전엔 SLAMNode가 같은 노드 안에서 `"map"`(2D·pose·traj·cloud)과 `'world_ned'`(3D octomap)를 **혼용**했으나, P4d에서 전역 frame_id를 `world_ned`로 통일했다. (P4d는 single-ROV를 `world_ned`, multi-ROV를 `{rov}_world_ned`로 분기했으나, RViz Fixed Frame `world_ned`와 `{rov}_world_ned` 사이 TF가 없어 pose·traj·cloud·constraint display가 렌더링 실패 → 후속 커밋에서 이 4개 시각화 출력을 **무조건 `world_ned`로** 통일하고 `{rov}_world_ned` 변형을 은퇴시켰다. `{rov}_world_ned`를 소비하는 노드는 RViz 외에 없었다. body 프레임의 `child_frame_id`/source_frame `{rov}_base_link`·`{rov}/base_link_frd`는 TF 트리용이라 보존.) **이는 의도적 REP-103/105 비순응이다** — 수중 로봇 도메인 표준이 NED이고 sim이 NED를 강제하므로 `map`(ENU)을 전역에 쓰지 않기로 결정. TF는 모두 identity(회전 0)라 좌표 변환은 없고 frame_id **이름만** 정합한 것이다.
- **로봇-로컬 TF 체인 `odom→base_link`는 프레임 *이름*만 REP-105를 따르고 데이터는 NED다**(`core/dead_reckoning.py:299/305/318/319`). 이전 판에서 이 체인을 "REP-105 ENU 유지"로 기술했으나 **2026-08-21 소비자 전수 추적으로 반증**됐다: `core/depth.py::pressure_to_depth`가 NED(깊을수록 +)를 반환하고 dead_reckoning이 이를 부호 변경 없이 pose z에 넣어 발행하므로, `odom`·`base_link`라는 이름 아래 흐르는 실제 데이터는 **z-down(NED)**이다. 이름은 REP-105 관례를 빌렸을 뿐 축 방향 규정은 따르지 않는다.
- **왜 부호를 고치지 않았나 (추적 근거)**: ① dead_reckoning은 `/dead_reck/odom`·`/dead_reck/path`·`/dead_reck/key_traj`와 `odom→base_link` TF를 발행하는데, **repo 내 구독자가 0개**다(전수 grep). ② SLAM은 `LOCALIZATION_ODOM_TOPIC = "/bluerov2/odometry"` — 시뮬레이터의 NED odometry를 직접 구독한다(`utils/topics.py:18`의 명시 결정). ③ `launch/slam.launch.py`는 dead_reckoning 노드를 **띄우지 않는다**. ④ rviz 설정에도 `/dead_reck` 참조가 없다. ⑤ 이 체인의 TF는 전부 identity라 어디에도 회전 변환이 없다. 즉 체인 전체가 NED로 자기정합적이고 **부호를 뒤집으면 오히려 발행 깊이가 틀려진다** — 결함은 코드가 아니라 이 문서에 있었다. 실기 sign-off는 `P4_FLAGS.md`로 이월.
- **2026-12-07 갱신 (PLAN B1, `feat/eval-localization`)**: ①~③ 의 전제가 바뀌었다. 시뮬 기본 SLAM 입력이 정답 `/bluerov2/odometry` 에서 `/dead_reck/odom` 으로 바뀌었고(`config/slam.yaml` `odom_topic`), `slam.launch.py` 가 그때 dead_reckoning 노드를 띄운다. 새 소비자 slam_node 는 odometry 자세를 world_ned(z 아래가 +)로 읽는다 — 이전 입력 `/bluerov2/odometry` 와 같은 규약이라 깊이 부호는 그대로가 맞다(`test_dead_reckoning_depth_frame.py` 가 소비자를 그 하나로 고정). 같은 날 추측항법의 센서 읽기 세 가지를 바로잡았다: DVL 속도의 센서→동체 회전(`dvl_mount_rpy`), IMU 장착 적용(`imu_pose`, roll +90° 하드코딩 제거), 압력 기준(`pressure_reference`, Stonefish 는 게이지).
- ⚠️ **sim 통합 시**: sim도 전역 `world_ned`(NED)라 전역 프레임은 양 repo가 일치하고, dead_reckoning의 로컬 체인도 실측상 NED이므로 **NED↔ENU 변환 경계는 현재 코드에 존재하지 않는다**. `launch`의 `world_ned→map` static TF는 identity이며, 만약 장차 `map`을 REP-105 ENU로 쓰는 소비자가 생기면 그 지점이 변환 경계가 된다. 출처: [REP 103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst), [REP 105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst).

**이 repo에서 발견된 명명 관찰**
- ✅ **노드명 `'slam_node'` 공유 — P4d 측정 결과 충돌 아님**(2026-06-24): `nodes/mapping_2d_standalone_node.py:28`·`nodes/mapping_3d_standalone_node.py:30`·`core/slam.py:41`이 모두 `'slam_node'`로 초기화하나, **모든 실행 경로에서 런타임 충돌이 없다**. 각 standalone launch는 `slam_node` 1개만 단독 실행하고, 둘을 함께 띄우는 유일한 경로(`mapping_combined_standalone.launch.py`)는 `PushRosNamespace('mapping_2d')`/`('mapping_3d')`로 분리해 전체 노드 경로(`/mapping_2d/slam_node` vs `/mapping_3d/slam_node`)가 고유하다. 이름 공유는 **의도적 설계**(standalone launch 주석 `# Must match yaml namespace` — config YAML `slam_node.ros__parameters` 네임스페이스 재사용 목적). 노드명 고유성은 `namespace + node_name` 전체 경로에 적용되므로(rmw `validate_node_name`) 위반이 아니다. 상세는 `P4_FLAGS.md`. (교훈: "동시에 뜨면 충돌"은 그런 실행 경로가 없거나 네임스페이스로 분리됨을 확인하지 않은 단정이었다.)

---

### 2.1 파일·디렉토리 구조
- 모든 Python 파일은 **snake_case**. 노드 실행 진입점은 **`*_node.py`** 접미사(`nodes/slam_node.py`, `dead_reckoning_node.py`).
- **단일 패키지 레이아웃** `stonefish_slam/`의 서브모듈로 관심사 분리:
  - `core/` — 알고리즘 구현(`factor_graph.py`, `mapping_2d.py`, `feature_extraction.py`, `slam.py`). 대부분 ROS Node가 아니다.
  - `nodes/` — ROS2 실행 진입점(얇은 wrapper, `core`의 `main()`을 import).
  - `utils/` — 헬퍼(`conversions.py`, `visualization.py`, `topics.py`, `sonar.py`).
  - `cpp/` — C++ 바인딩 wrapper + 순수파이썬 fallback.
  - `test/` — 테스트.
- ⚠️ 의도된 예외: `core/`의 ROS Node 진입 클래스(`SLAMNode`=`core/slam.py:35`, `DeadReckoningNode`=`core/dead_reckoning.py:22`)는 알고리즘 계층인 `core/`에 두고, `nodes/*_node.py`(각 ~10줄)는 그 `main()`을 import하는 얇은 진입점이다. ROS2 라이프사이클과 알고리즘을 분리하기 위함이며, 두 노드 모두 동일 패턴이다 — 이 분리를 깨지 않는다.
- launch는 `*.launch.py`, config는 `config/` 하위 계층, C++ 빌드는 루트 `CMakeLists.txt`.

### 2.2 import
- 순서: **(1) stdlib → (2) 서드파티(numpy, scipy, cv2, rclpy, gtsam, sklearn) → (3) 로컬 절대 import** `from stonefish_slam.X import ...`.
- ⚠️ sim과 다름: **slam은 절대 import가 표준**이다(sim은 상대 import). 새 코드는 이 절대 경로 방식을 따른다.
- C++ `.so` 모듈은 `__init__.py`에서 **`try/except ImportError`**로 감싼다(빌드 안 된 환경에서도 import 가능하게). 근거: `stonefish_slam/__init__.py:2-22`, `cpp/__init__.py`.
- ⚠️ 기존 일부 모듈이 wildcard import(`from utils.conversions import *`)를 쓰지만 이는 PEP 8 위반이다. **새 코드는 wildcard import를 쓰지 않는다**(grandfathered).

### 2.3 명명
- 변수·함수·파라미터: **snake_case**. 비공개는 `_`/`__` 접두.
- 클래스: **PascalCase**(`Keyframe`, `FactorGraph`, `SLAMNode`, `OculusProperty`). 토픽 등 모듈 상수: **UPPER_SNAKE_CASE**(`IMU_TOPIC`, `SLAM_NS` — `utils/topics.py`).
- ROS 파라미터는 **dot notation 계층**(`ssm.enable`, `sonar.range_max`, `mapping_2d.map_2d_resolution`). 근거: `core/slam.py:92-96`(`declare_parameter('ssm.enable'/'ssm.min_points'/...)`).
- **단위는 변수명에 일관되게 넣지 않는다**(`_m`, `_rad`, `_deg` 접미 없음). 단위는 YAML·코드 주석으로 문서화. (이는 "권장"이지 절대 규칙은 아님 — repo 전반에 일관 적용되어 있지 않다.)

### 2.4 docstring·타입힌트
- **Google-style docstring**(`Args:`, `Returns:`, `Raises:`, `Examples:`). 모듈·주요 클래스 docstring은 대체로 존재, 함수는 공개 API 위주. 언어는 **영어**. 커버리지는 균일하지 않다 — 새 코드는 공개 API에 docstring을 채운다.
- **타입힌트는 중간 수준**(강제 아님). 코어 알고리즘·`conversions.py`·콜백 시그니처(ROS 메시지 타입)에 사용. 새 공개 함수에는 붙이는 것을 권장.

### 2.5 에러 처리·로깅
- 미지원 변환 등은 명시적 `NotImplementedError`(서술적 메시지, `Raises:` docstring). 선택적 C++ import는 `try/except ImportError`. `main()` 루프는 `try/except KeyboardInterrupt`.
- ⚠️ 일부 critical 구역(예: `core/mapping_2d.py`)에 catch-all `except Exception`이 있다. 이는 견고성을 위한 기존 패턴이나, **새 코드에서 catch-all은 최소화**하고 잡은 예외는 로깅한다.
- **로깅 — 컨텍스트로 갈린다(의도된 분기)**:
  - ROS2 노드 내부 → **`self.get_logger()`**(`.info()`/`.debug()`/`.warning()`). 근거: `core/dead_reckoning.py:28`(`self.get_logger().info(...)`; :140은 `TransformBroadcaster`).
  - 비-Node 코어 모듈 → **`logging.getLogger('<name>')`**(`core/mapping_2d.py:128` — `logging.getLogger('SonarMapping2D')`).
  - 타이밍/디버그 → `CodeTimer`가 `print('[DEBUG] ...')` 사용(`utils/io.py`). 새 코드의 일반 디버그는 `logger.debug()` 선호.

### 2.6 ROS2 노드 패턴
- 노드는 `rclpy.node.Node` 상속, `super().__init__('node_name')`.
- 파라미터는 `declare_parameter()` → `get_parameter().value`로 init에서 읽음. QoS 프로파일(`ReliabilityPolicy`, `HistoryPolicy`) 사용, `TransformBroadcaster`로 TF 발행. 근거: `core/slam.py:88-99`(파라미터)·`core/slam.py:436-437`(QoS)·`core/dead_reckoning.py:140`(`TransformBroadcaster`).
- launch에서 여러 YAML config를 로드하고 런타임 오버라이드를 param dict로 노드에 전달.
- **mapping standalone 노드는 의도적으로 존재한다 — 메인 `slam_node`의 mapping 토글로 대체되지 않는다**(2026-06-24 전수 정독 확정). `nodes/mapping_2d_standalone_node.py`·`mapping_3d_standalone_node.py`는 `core/mapping_2d.py`·`mapping_3d.py`의 **같은 알고리즘 클래스**(`SonarMapping2D`/`SonarMapping3D`)를 쓰므로 알고리즘 중복은 없으나, **입력 경로가 근본적으로 다르다**:
  - **메인 `slam_node`**: factor graph가 최적화한 키프레임으로 맵을 갱신한다 — `SonarMapping2D.update_global_map_from_slam(keyframes, tf2_buffer, ...)`(`core/slam.py:798`)·`SonarMapping3D.update_map_from_slam(new_keyframes, ...)`(`core/slam.py:820`). pose가 loop closure로 보정된다. `enable_2d_mapping`/`enable_3d_mapping`(`core/slam.py:137-138`)로 켜고 끄며, `slam.launch.py mode:=mapping`은 이를 mapping-only 모드(SSM/NSSM off)로 띄우지만 **여전히 SLAM 콜백 파이프라인**(`slam_callback_integrated`)을 거친다.
  - **standalone**: SLAM(factor graph·loop closure)을 통째로 우회하고 odometry 원본 pose로 소나 이미지를 직접 처리한다 — 3D는 `process_sonar_image(image, pose)`(`mapping_3d_standalone_node.py:212`), 2D는 `add_keyframe()`+`update_global_map()`(`mapping_2d_standalone_node.py:129,132`). 클래스의 **다른 메서드**를 호출한다. 3D standalone은 메인에 없는 소나 디버그 시각화(`generate_hit_map_visualization`, `:216-256`)도 발행한다.
  - **용도**: SLAM 없이 odometry+소나만으로 mapping 알고리즘 품질을 빠르게 격리 검증·튜닝하는 **개발 하니스**(주석의 `# Test 2/3`·`# caused hang at frame #1300` 등이 그 흔적). CMakeLists.txt:86-95가 `install(PROGRAMS ...)`로 등록한 **live executable**(`ros2 run stonefish_slam mapping_{2d,3d}_standalone`)이지 dead 코드가 아니다. 노드명 `'slam_node'` 공유는 §2.0(:66) 참조 — 충돌 아님.
  - 정리할 거리(P4 잔여): 2D standalone의 품질 결함(콜백 내 `from tf_transformations import ...` 지연 import `:122`, 매 프레임 `logger.info` `:110`, `OccupancyGrid conversion TODO` `:98`)은 동작보존 범위. standalone을 메인에 흡수하려면 메인 콜백에 직접-이미지 입력 분기를 추가해야 하므로 동작 변경(별도 설계 사이클).

### 2.7 config·상수·단위·좌표계
- **YAML 기반 config** — `slam_node`의 모든 파라미터는 `config/slam.yaml` **한 파일**에 섹션(sonar·CFAR·keyframes·ssm·loop·fft_localization·semantic·mapping_2d·mapping_3d)으로 모여 있다(2026-09-02 `refactor/config-consolidation`에서 모듈별 6파일을 통합). 별도 파일은 정말 별개인 것만: `mapping/method_*.yaml`(3D 갱신법별 값, launch가 선택), `icp*.yaml`(libpointmatcher 체인), `real_bag_overrides.yaml`(실해역 프로파일, `override_config`로 뒤에 로드), `v2_7_scenario_overrides.yaml`(v2.7 통합 시나리오 bag 의 차분 — `real_bag_overrides.yaml` 위에 얹는다. `override_config` 는 쉼표로 여러 파일을 받아 왼쪽부터 쌓이고 뒤가 이긴다: `real_bag_overrides.yaml,v2_7_scenario_overrides.yaml`, `scripts/run_v2_7_scenario.sh` 가 이렇게 부른다), `dead_reckoning.yaml`(별도 노드). 계층 네임스페이스(`ros__parameters`, `sonar.*`, `ssm.*`). launch 모드(`mode:=slam|localization|mapping`)는 `slam.launch.py` 하나가 preset으로 처리한다 — 래퍼 launch를 다시 만들지 않는다.
- 센서 상수는 클래스 속성이나 YAML. (`OculusProperty` 의 하드웨어 상수 표는 2026-09-01 `chore/dead-code-cleanup` 에서 삭제됐다 — 시뮬은 ROS 파라미터로 소나를 구성한다.)
- ⚠️ frame_id(전역 `'world_ned'`, 로컬 `'odom'`·`'base_link'`)가 노드 코드에 **하드코딩**되어 있다(sim의 `world_ned` 중앙화와 대조). 새 코드는 가능하면 상수/파라미터로 중앙화하는 것을 권장하되, 기존 값과 일관성을 우선한다. (전역 frame_id 통일 경위는 §2.0 좌표계 항목 참조.)

### 2.8 테스트 (P2에서 정립)
- 테스트는 `stonefish_slam/test/`에 `test_*.py`, 함수는 `test_*`.
- **import-time 오염(rclpy/gtsam)을 피하려고 루트 `conftest.py`의 `load_module` fixture**(`importlib.util.spec_from_file_location` + `sys.modules` 정리)로 `.py` 파일을 직접 로드한다. 근거: `conftest.py:1-22`, `test/test_fusion.py:1-7`.
- `pytest.ini`: `testpaths = stonefish_slam`, vendored pybind11 디렉토리는 discovery에서 배제(이중 격리).
- sklearn 등 선택 의존성은 `pytest.importorskip('sklearn')`로 가드. 알려진 실패는 `@pytest.mark.xfail(strict=True)` + 사유.
- 기대값은 **수학적 정답**으로 작성한다. 코드 출력과 불일치하면 코드 버그로 보고 `P4_FLAGS.md`에 기록(테스트를 코드에 맞추지 않는다). (fusion `observation_count` 미사용·docstring 내부 탭은 2026-09-01 `chore/dead-code-cleanup` 에서 해소.) (ICP 수렴은 P4a에서 해결 — 근본원인은 float32가 아니라 `outlier_ratio` 비대칭 trim으로 판명; kalman 관련 항목은 모듈 제거로 무효. `P4_FLAGS.md` 참조.)
- 테스트 추가 시 **live 코드 0줄 변경** 원칙(P2). 코드 변경이 필요한 테스트(`slam`·`factor_graph`·`mapping_3d`는 module-top import가 rclpy/gtsam/cv_bridge를 끌어와 import 자체가 크래시)는 추출 리팩토링 또는 conftest stub-fixture 후 다룬다(P4에서 `load_factor_graph`·`load_mapping_3d` fixture로 해소).
- CI: `.github/workflows/ci.yml`(Python 3.10, transforms3d 미포함).

**P3 동작보존 안전망 (rclpy/gtsam/cv2 부재 환경 대응)**
- 이 환경엔 rclpy·gtsam·cv2가 없어(numpy/scipy만 있음) 대부분의 `core/` 모듈은 import-time에 크래시한다(`conversions.py:4 import gtsam`이 이를 import하는 모든 모듈로 전파). 따라서 "모듈 실제 로드" import-smoke가 불가능하고, P3 동작보존은 **검증 가능성에 따라 두 갈래**로 증명한다:
  - **numpy-only 모듈(`core/octree.py`)** → `conftest.py`의 `load_module` fixture로 직접 path-load해 **수학적 골든 마스터**를 잠근다(예: `test_octree.py`의 adaptive 0.3 config 경로 = 0.45). 실측 verifiable.
  - **rclpy/gtsam/cv2 오염 모듈(slam·dead_reckoning·mapping_3d·feature_extraction·localization_fft 등)** → path-load 불가 → **정적 AST 게이트**(`test/static_import_gate.py`)로만 검증한다: `py_compile` + repo-내부 import target-set diff(변환 전후 동결) + wildcard dead/live 분류(consumer 직접 바인딩을 차감해 wildcard로만 오는 의존 심볼 집계) + 모듈 top-level 부작용 0. `test_wildcard_gate.py`가 17곳 wildcard의 분류(10 dead / 7 live)와 live의 명시 심볼 집합을 골든 마스터로 동결한다.
- ⚠️ **한계(정직하게)**: AST 게이트는 경로·타겟집합·심볼집합 불변을 *정적으로* 증명할 뿐, 런타임 심볼 binding(동명이클래스, `__init__` re-export 섀도잉, 메서드→함수 추출의 외부 동적 호출자)은 증명하지 못한다. `getattr`/문자열 디스패치는 별도 grep으로 확인한다. 런타임 검증(`colcon build` + `ros2 launch` 스모크)은 **P4 sign-off**로 미룬다.

### 2.9 C++ / pybind11 확장
- `CMakeLists.txt`가 확장별로 별도 **pybind11 MODULE 타겟**을 정의(`cfar`, `dda_traversal`, `octree_mapping`, `ray_processor`, `pcl_module`). `.so` 네이밍은 `SET_TARGET_PROPERTIES`로 지정. 재사용 코어는 static lib로 빼서 다른 모듈이 링크(`octree_mapping_core`, `CMakeLists.txt:192` STATIC). 근거: `CMakeLists.txt`의 MODULE 타겟 — cfar(124)·dda_traversal(158)·octree_mapping(214)·ray_processor(259)·pcl_module(306).
- 설치 경로: `local/lib/python3.X/dist-packages/stonefish_slam/`.
- C++/Python 경계: `PYBIND11_MODULE()`로 노출. **각 C++ 모듈은 `__init__.py`에서 `try/except ImportError`로 감싸고**, 가능한 경우 **순수파이썬 fallback**을 제공한다(예: `cpp/pcl.py`가 `downsample`/`match`/`ICP`의 순수 Python 구현 제공). C++ 동작을 바꾸면 fallback도 동기화한다.

---

## 3. 적용 메모
- 이 repo의 SSOT는 이 문서다. `CLAUDE.md`가 생기면 "작업 전 `docs/CONVENTIONS.md` 필독" 포인터 1줄을 둔다(CLAUDE.md만 자동 로드되므로).
- 라이선스는 **GPL-3.0**(루트 `LICENSE` 기준). 메인테이너: Seungmin Kim <luckkim123@gmail.com>.
- `P4_FLAGS.md`에 모인 수치/알고리즘 이슈는 P4에서 소화한다. **P4 진행(2026-06-24)**: kalman 제거(legacy-dead)·octree leaf·DDA corner·ICP outlier·dead_reckoning depth(NED)·robust Cauchy loop closure 연결·PCM 수치안정·`SLAM_callback_integrated`→snake_case·전역 frame_id `world_ned` 통일 — **완료**. 노드명 'slam_node' 공유는 측정 결과 **충돌 아님으로 반증**(combined launch가 PushRosNamespace로 분리, `P4_FLAGS.md` 참조). 잔여: god-method 분해(P4e), `polar_to_cartesian` 통합, PascalCase 파라미터, `__all__` 추가, free-region 반전(live-sim 필요). **P3는 동작 보존이 가능한 것만 처리했다** — 순수 이동·dead 제거·dedup·import 정리·메타데이터·문서·테스트 추가. 런타임 동작(수치 출력·토픽 그래프·노드명 네임스페이스)을 바꾸는 것은 전부 P4로 격리했다.
- P3 안전망 도구: `test/static_import_gate.py`(AST 정적 게이트), `test/test_wildcard_gate.py`(wildcard 분류 동결), `test/test_octree.py`(numpy 실측 골든). §2.8 'P3 동작보존 안전망' 참조.
