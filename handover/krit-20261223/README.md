# 수중 소나 위치 추정·지도·구조물 분류 실행 안내

새 기기에서는 [Ubuntu GPU 설치 순서](UBUNTU.md)를 먼저 읽으세요. 이 폴더에서 명령을 실행합니다. 먼저 전달자에게 받은 압축 파일의 SHA-256과 대조하세요. 내부 목록은 파일 누락이나 변경을 확인하는 용도입니다. 원본 녹화, 학습 가중치, 장면, 채점용 해도, Docker 이미지와 ROS 메시지 설치본은 별도 준비물입니다. 출처를 확인한 녹화와 모델만 사용하세요.

## 1. 파일과 계산 확인

```bash
bash run.sh check
```

Python 3.10 이상만 필요합니다. 로컬판에 example 폴더가 있으면 저장된 표로 종점 오차율, 1 m 이내 비율과 구조물 정답 수를 다시 계산합니다. 추측항법 종점 값은 비교표에서 읽습니다. 이 단계는 센서 재생을 생략합니다.

## 2. ROS 2 Humble 빌드와 녹화 재생

전용 Linux 컴퓨터에서 Bash 4 이상, GNU coreutils, NVIDIA Container Toolkit과 Docker를 사용합니다. 공유 서버에서는 별도 자원 배정과 감시가 필요합니다. 아래는 준비물을 설치한 뒤 환경 변수에 실제 경로를 지정하는 예입니다. 작업·출력 폴더는 매번 새 이름을 씁니다.

```bash
export KRIT_IMAGE=your-local-humble-image
export KRIT_INSTALL=/path/to/msgs_ws/install
bash run.sh build work01
export KRIT_CAMERA=/path/to/camera_models
export KRIT_DEPS=/path/to/python310/deps
export KRIT_TORCH=/path/to/python310/site-packages
export KRIT_GPU=0
bash run.sh replay work01 br6K1m /bags/2026-12-17-eval-b-r6-bias-deviation-s0 out01
cat out01/runs/br6K1m/paired.csv
```

- 이미지는 Humble, colcon, GTSAM, ROS 패키지 의존성과 rosbag2 SQLite 플러그인을 갖춰야 합니다. 메시지 설치 폴더에는 setup.bash가 있어야 합니다. 인터넷 연결과 이미지 자동 내려받기는 꺼집니다. 빌드만 Mac ARM64에서도 확인했습니다.
- 카메라 루트는 replay/B55_model.sha256의 네 상대 경로를 유지합니다. LightGlue 소스 트리와 SuperPoint·LightGlue 가중치가 필요합니다. KRIT_DEPS에는 kornia, KRIT_TORCH에는 이미지의 Python 3.10에 맞는 CUDA PyTorch가 있어야 합니다.
- replay/development.tsv는 탭으로 구분하며 1열이 판 이름, 6열이 입력 폴더명, 8열이 실제 입력 DB의 SHA-256입니다. A·B 개발판만 실행합니다. metadata.yaml과 폴더명 뒤에 _0.db3를 붙인 파일이 필요합니다. 편향 사본은 원본과 해시가 다릅니다. B55는 설정 파일의 원래 이름이며 독립 경로 실행은 제외합니다.
- 재생 속도는 0.33배입니다. 순차 소나 정합과 방위, 보조 이동량, 소나 및 양안 카메라의 재방문 관측을 사용합니다. 재생 후 launch.log, rc, trace_check.txt, time_check.txt, score_v2.json, paired.csv를 함께 보세요. 카메라 중단, 추적 오류, 입력 누락이나 예외가 있으면 결과 사용을 보류합니다.
- replay/revision은 원본 소스의 기준 커밋입니다. 포함한 소스에는 종료 시 ROS를 중복 종료하지 않도록 core/slam.py와 core/dead_reckoning.py 두 파일을 수정했습니다. 실제 내용은 SHA256SUMS로 구별합니다. 전용 실행기는 서버의 예약·잠금·디스크 감시 스크립트를 포함하지 않습니다.

## 3. 같은 판의 최종 자세로 지도 만들기

Python 3.12.11 환경 두 개에 각각 mapping/score-requirements.txt와 mapping/fit-requirements.txt를 설치합니다. 첫 환경은 영상 준비와 채점, 둘째는 수치 계산에 씁니다. 같은 녹화의 시간순 fls, left, right 영상과 각 *_stamps.npy, caminfo.json, imu.npy, altitude.npy, pressure.npy 등 추출 폴더 전체를 준비합니다. DB는 2단계와 동일해야 합니다.

```bash
export KRIT_PYTHON=/path/to/score/bin/python
export KRIT_NUMBA_PYTHON=/path/to/fit/bin/python
export KRIT_SCENE=/path/to/bluerov2.scn
export KRIT_MAP_REFERENCE=/path/to/reference.npz
bash mapping/run_map.sh br6 out01/runs/br6K1m /path/to/br6/data \
  /bags/2026-12-17-eval-b-r6-bias-deviation-s0/2026-12-17-eval-b-r6-bias-deviation-s0_0.db3 map01
```

지도는 추정 좌표계에서 만든 뒤 첫 자세로 해도에 맞춰 채점합니다. map01/fits/br6_native 아래 map.png와 score_regions.json의 plan 및 plan15를 함께 봅니다. 표시 확률 0.5 이상인 칸 중 높이 차 0.3 m 이내의 비율과 전체 대상 중 표시한 비율을 나란히 확인하세요. conditional.json은 같은 이웃을 고정한 기여도 진단입니다. 소나만으로 다시 만든 지도와는 다릅니다.

## 4. 소나 부채꼴 영상에서 구조물 찾기

Python 3.12.11 별도 환경에 recognition/requirements.txt를 설치합니다. 폴더에는 000000.png부터 차례로 번호를 매긴 부채꼴 영상만 둡니다.

```bash
export YOLO_OFFLINE=true YOLO_AUTOINSTALL=false
python3 -B recognition/infer.py /models/best.pt /path/to/fan predictions.jsonl --device cpu
```

모델 해시와 클래스 순서를 검사합니다. 한 줄이 영상 한 장이며 cls 0은 침추, 1은 말뚝입니다. score는 신뢰도, xy는 윤곽 좌표입니다. 검출 한 건과 구조물 한 번 통과에 대한 판정은 단위가 다릅니다. 분류 결과가 위치 추정을 개선했다는 근거는 아직 없습니다.

