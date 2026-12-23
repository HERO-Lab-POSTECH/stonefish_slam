# 새 Ubuntu GPU 기기에서 시작하기

대상은 Ubuntu 22.04 x86-64와 NVIDIA GPU 한 장을 배정받은 전용 컴퓨터입니다. 12월 23일의 원속도(1배속) 값은 원 서버 한 대 — ROS 2 Humble, i7-14700 의 성능 코어 16개(0–15번), GPU 0번 NVIDIA GeForce RTX 4070, 드라이버 575.57.08 — 에서 냈습니다(그 판들의 `nvidia-smi` 기록으로 확인). 12월 22일 낮까지의 0.33배속 값은 같은 서버의 GPU 1번(RTX 4060)을 쓴 것으로 적혀 있으나 이 판을 쓰며 기록을 다시 확인하지는 못했습니다. 확인한 범위는 [실행 안내](README.md) 맨 위 표에 있습니다. 같은 도구가 준비되더라도 실제 처리 시간은 기기마다 다릅니다.

**이 문서를 처음부터 따라 한 기록이 한 번 있습니다**(12월 23일 06:38–06:56, 원 서버의 새 빈 폴더에서 기존 이미지 · 준비물을 쓰지 않고, 2 · 3 · 4 · 6절): 계정이나 토큰을 새로 넣은 걸음 없이 16분에 끝까지 갔고, 이 문서가 만든 이미지로 원속도 한 판이 `KEPT UP` 이었습니다. **다만 그때의 `Dockerfile.ubuntu`(12월 22일 판)로는 값이 12월 23일 밤의 값과 같지 않았습니다 — 같은 기기 · 같은 녹화 · 같은 소스인데도.** 그 조립 파일이 만드는 이미지와 그 밤에 쓴 서버 이미지는 라이브러리 판이 달랐습니다(아래 4절 표). **그래서 조립 파일 맨 뒤에 한 줄을 더했고**(세 라이브러리를 원 서버의 판으로), 그 조립 파일로 같은 순서를 다시 밟은 한 판(12월 23일 07:1x)은 재방문 시험 녹화의 지도가 그 밤의 것과 바이트까지 같았습니다. 이 묶음의 `Dockerfile.ubuntu` 는 그 줄이 든 것입니다. **그 뒤 이 묶음(선택 기능의 코드가 더해지기 전 소스로 된 앞 판 — 실행 도구 · 조립 파일은 같음)을 새 빈 폴더에 풀어 이 문서를 처음부터 그대로 한 번 더 따라 했습니다**(12월 23일 07:33–07:50, 2 · 3 · 4 · 6절, 멈춘 자리 없음, 준비 3분 16초 — 이미지 조립은 그 기기에 남아 있던 Docker 층을 다시 씀): 6절의 두 설정이 모두 `KEPT UP` 이었고 `logodds10` 의 지도는 그 밤의 것과 바이트까지 같았습니다(값은 [실행 안내](README.md) 3절 표). **모두 같은 서버 기기에서 한 판씩입니다.** 그 밤의 값 자체는 이 문서의 Dockerfile 이 아니라 원 서버의 스냅샷 이미지에서 낸 것입니다. 따라 해 보지 못한 것: 1절(드라이버 · Docker 설치 — 이미 돼 있던 기기), 5절(녹화 받기 — 같은 서버의 사본을 씀), 7절, 그리고 새 기기(다른 GPU · 드라이버).

1. 연구실 GitHub와 NAS의 읽기 권한을 받습니다. [NVIDIA 드라이버](https://www.nvidia.com/en-us/drivers/), [Docker Engine](https://docs.docker.com/engine/install/ubuntu/), [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)을 설치하고 Docker 런타임 설정까지 마칩니다. 기기 관리자와 함께 `nvidia-smi`, `docker info`(Runtimes 에 `nvidia`) 및 컨테이너 GPU 접근을 확인합니다 — 컨테이너 안에서 GPU 가 보이는지는 4절의 설치 스크립트가 끝에서 확인하므로(이미지 조립과 약 850 MB 내려받기 뒤), 먼저 보고 싶으면 가진 CUDA 이미지로 `docker run --rm --gpus device=0 <이미지> nvidia-smi` 를 쳐 보세요. 이후 명령은 Bash에서 실행합니다. 공유 서버에서는 실행하지 마세요(공유 서버에서 따라 한 위 기록은 시간을 재는 6절만 그 서버의 잠금 틀 안에서 돌렸습니다).
2. Git, curl, ca-certificates, GNU coreutils, Python 3.10 이상, tar, gzip을 준비합니다. 인계 폴더(이 파일이 있는 폴더)를 현재 디렉터리로 잡습니다. NAS 과제 폴더 KRIT_20261223의 두 압축 파일과 SHA256SUMS를 새 폴더로 가져옵니다. 아래 경로는 사용자 환경에 맞춥니다.
   - **NAS 과제 폴더가 기기에 붙어 있지 않으면** 세 파일(`SHA256SUMS` · `weights.tar.gz` 5,413,195 B · `simulation.tar.gz` 52,031,798 B)을 과제 담당자에게 받아 한 폴더에 두고 그 폴더를 `NAS_COPY` 로 줍니다. 위 기록도 NAS 를 붙이지 못해 인계자가 가진 사본 세 파일을 옮겨 썼습니다(실제 NAS 의 파일과 같은지는 그 기록에서 대조하지 않았습니다 — `SHA256SUMS` 대조가 통과하는지 보세요).
   - 메시지 저장소 `stonefish_sim` 은 공개 저장소라 자격 증명 없이 받아집니다(12월 23일 확인). **커밋을 고정합니다**: 위 기록이 쓴 커밋은 `8915a77ae6d0c220ee3464993d920b578433271f` 입니다. 그 밤의 값을 낸 서버의 메시지 설치본은 이미지 안이 아니라 호스트 폴더에 있던 것(2026년 8월 20–23일 빌드)이고 **어느 커밋에서 빌드됐는지는 모릅니다.** 그 설치본의 `stonefish_msgs` 메시지 정의는 이 커밋의 것과 바이트로 같고, `nav_interfaces` 는 그 설치본에 없었습니다(서버에서 대조한 기록에서 옮김). `nav_interfaces` 가 있고 없고는 값에 영향이 없었습니다 — 이 문서의 설치본에는 있고, 그 채로 지도가 바이트까지 같았습니다. 그 저장소의 `stonefish_msgs` · `nav_interfaces` 가 뒤에 바뀌면 녹화의 메시지 형과 어긋날 수 있습니다.
   - 아래 블록은 **스크립트 파일로 옮겨 돌리세요.** 첫 줄 `set -e` 를 대화형 셸에 그대로 붙이면 뒤의 명령 하나가 실패하는 순간 터미널이 닫힙니다. `mkdir "$D"` 는 폴더가 이미 있으면 실패합니다 — 다시 따라 할 때는 새 폴더 이름을 쓰세요. 뒤 절들은 여기서 `export` 한 변수(`D` 등)를 그대로 씁니다(셸을 새로 열면 다시 적어야 합니다).

```bash
set -e
export D="$HOME/krit-install-1223"
mkdir "$D"
export NAS_COPY=/absolute/path/to/KRIT_20261223
( cd "$NAS_COPY"
  sha256sum -c SHA256SUMS
  tar -xzf weights.tar.gz -C "$D"
  tar -xzf simulation.tar.gz -C "$D"
)
( cd "$D/weights"
  sha256sum -c model.sha256
)
git clone https://github.com/HERO-Lab-POSTECH/stonefish_sim.git "$D/stonefish_sim"
git -C "$D/stonefish_sim" checkout --detach 8915a77ae6d0c220ee3464993d920b578433271f
git -C "$D/stonefish_sim" rev-parse HEAD
bash run.sh check
```

3. 양안 모델은 [LightGlue](https://github.com/cvg/LightGlue/tree/5a650c444718caffc2669dc0094cde908f42dd73)와 SuperPoint의 사용 조건을 확인하고 허용된 경우에만 아래처럼 원 배포처에서 받습니다. SuperPoint는 사용 범위 제한이 있어 별도입니다. 조건을 확인하지 못하면 양안 단계는 보류합니다. 다른 모델로 바꾼 값을 기존 결과에 합치지 마세요. **이 확인은 사람이 하는 판단이고 이 문서가 대신해 주지 않습니다** — 위의 따라 한 기록은 「같은 과제가 같은 가중치를 이미 쓰고 있다」 는 것에 기대어 넘어갔을 뿐 조건 글을 읽어 판단하지 않았습니다. 인수자 쪽 용도에 조건이 맞는지는 과제 담당자와 확인하세요. 받는 데에는 계정이 필요 없습니다(공개 저장소 · 공개 배포 파일).

```bash
export KRIT_CAMERA="$D/camera"
P="$KRIT_CAMERA/weights/torch/hub/checkpoints"
mkdir -p "$P" "$KRIT_CAMERA/src"
git clone https://github.com/cvg/LightGlue.git "$KRIT_CAMERA/src/LightGlue"
git -C "$KRIT_CAMERA/src/LightGlue" checkout --detach 5a650c444718caffc2669dc0094cde908f42dd73
url=https://github.com/cvg/LightGlue/releases/download/v0.1_arxiv
curl -fL "$url/superpoint_v1.pth" -o "$P/superpoint_v1.pth"
curl -fL "$url/superpoint_lightglue.pth" -o "$P/superpoint_lightglue_v0-1_arxiv.pth"
( cd "$KRIT_CAMERA"
  sha256sum -c "$D/weights/camera.sha256"
)
```

4. 이미지, 메시지, GPU 라이브러리를 설치하고 소스를 빌드합니다. 설치 단계만 외부 패키지 저장소에 접근합니다. 설치 스크립트가 CUDA 가시성과 두 모델의 로드까지 확인합니다. 이미지에 설치한 Python 수치 라이브러리와 별도 GPU 패키지 버전은 Dockerfile.ubuntu와 prepare_ubuntu.sh에 있습니다. 원 서버 이미지와 이 절이 만드는 이미지에서 실제로 불러온 판은 아래 표에 있습니다. 따라 한 기록에서는 이 절이 7분 남짓 걸렸습니다(기반 이미지와 apt 약 4분, GPU 라이브러리 약 850 MB 내려받기, 이미지 3.67 GB · 폴더 약 8 GB — 맨 뒤 한 줄이 든 조립 파일로는 이미지 3.97 GB).

```bash
export KRIT_IMAGE=krit-humble:handover-1223 KRIT_GPU=0
bash prepare_ubuntu.sh "$D/stonefish_sim" "$D/runtime"
export KRIT_INSTALL="$D/runtime/msgs/install"
export KRIT_DEPS="$D/runtime/deps" KRIT_TORCH="$D/runtime/torch"
bash run.sh build "$D/work"
```

`prepare_ubuntu.sh` 는 `KRIT_IMAGE` 이름의 이미지가 이미 있거나 출력 폴더(`$D/runtime`)가 이미 있으면 멈춥니다. 중간에 실패해 다시 돌릴 때는 새 이미지 이름과 새 폴더를 쓰세요.

**이 절이 만드는 환경은 12월 23일 밤의 값을 낸 서버 이미지와 같은 이미지가 아닙니다.** `Dockerfile.ubuntu` 맨 뒤의 한 줄이 아래 표의 굵은 세 줄을 원 서버의 판으로 덮습니다. 그 줄이 없을 때 두 이미지에서 같은 명령으로 읽은 판(따라 한 기록):

| 라이브러리 | 그 밤의 서버 이미지 | 맨 뒤 한 줄이 **없는** 조립 파일(12월 22일 판)로 |
|:---|:---|:---|
| **gtsam(파이썬, pip)** | **4.2** | **4.3a1**(Dockerfile 이 고정한 값) |
| **OpenCV(파이썬)** | **5.0.0.93**(pip) | **4.5.4**(apt `python3-opencv`) |
| **scikit-learn** | **1.7.2** | **0.23.2**(apt `python3-sklearn`) |
| numpy · scipy | 1.23.5 · 1.8.0 | 같음 |
| torch · torchvision · kornia · kornia-rs | 2.13.0+cu126 · 0.28.0+cu126 · 0.8.2 · 0.2.0 | 같음(12월 23일에 받은 판) |
| gcc | 11.4.0-1ubuntu1~22.04.3 | 11.4.0-1ubuntu1~22.04.5 |
| libpcl-dev · libeigen3-dev · ros-humble-gtsam | 1.12.1 · 3.4.0 · 4.2.0 | 같음 |
| 빌드된 지도 모듈 `ray_processor…so` 의 SHA-256 | 97d430a8…4847 | c66dd176…6ddd(같은 소스, 다른 이미지) |

이 차이로 같은 기기 · 같은 녹화에서도 값이 달라졌습니다(값은 [실행 안내](README.md) 3절 「무엇이 나오면 맞게 돈 것인가」 표). **맨 뒤 한 줄(`pip install --no-deps gtsam==4.2 opencv-python==5.0.0.93 scikit-learn==1.7.2`)로 굵은 세 줄을 맞춘 이미지는 재방문 시험 녹화의 지도가 바이트까지 같았습니다**(한 판, 같은 서버 기기 — 다른 녹화 · 새 기기는 보지 않음). 표의 나머지 차이(gcc 패키지 판, 다시 빌드된 지도 모듈의 해시)와 표에 없는 차이(joblib 1.5.3 대 0.17.0, PyYAML 6.0.3 대 5.4.1, pillow 12.3.0 대 9.0.1 등)는 남은 채였습니다. 세 라이브러리 가운데 어느 것이 값을 바꾸는지는 가르지 못했습니다. 그 줄은 pip 이 경고하는 조합을 일부러 만듭니다(`opencv-python 5.0.0.93` 은 numpy 2 이상을 요구하는데 numpy 는 1.23.5, `scikit-learn 1.7.2` 대 joblib 0.17.0) — 세 라이브러리를 처음의 pip 줄에 함께 적으면 의존 충돌로 조립이 멈춥니다. 조립 뒤 `pip check` 가 그 충돌을 찍는 것은 정상입니다. 그 줄을 지우거나 판을 바꾸면 문턱 판정은 같았지만 값이 달라집니다. 이 묶음의 소스는 위에서 따라 한 묶음의 소스에 선택 기능(`depth_map.enable`, 기본 꺼짐)의 코드를 더한 것이라, 다시 빌드한 지도 모듈 `.so` 의 해시는 위 표의 값과 다릅니다(이 묶음의 소스를 원 서버에서 이 문서대로 빌드한 값: `ray_processor` b4f50bfe… · `octree_mapping` 84031d0f… — 그 판의 지도는 그 밤의 것과 같은 바이트) — 끈 상태의 지도가 같은지는 [실행 안내](README.md) 0절 표의 그 줄을 보세요. **이 문서와 실행 안내에 적힌 값은 모두 그 기능을 끈 상태의 값입니다** — 6절의 명령도 끈 채로 돕니다. **판이 고정돼 있지 않은 것**: `kornia-rs` · `packaging`(`prepare_ubuntu.sh` 가 판 없이 받음), apt 패키지 전부와 기반 이미지 `ros:humble-ros-base`(받는 날의 판). 받는 날이 달라지면 위 표의 오른쪽 칸도 달라질 수 있습니다. PCL · Eigen · libpointmatcher 밖의 ROS 패키지 판은 견주지 않았습니다.

**그 밤의 서버 이미지 자체는 Dockerfile 로 다시 지을 수 없습니다.** 그 밤의 서버 스냅샷 이미지(60.6 GB)는 Dockerfile 로 지은 것이 아니라 돌던 컨테이너를 저장한 스냅샷입니다: 2026년 6월 23일의 빌드 층 위에 8월 20일 26.9 GB, 9월 16일 24.5 GB, 11월 6일 3.55 GB 의 저장 층이 쌓여 있고(그 서버의 `docker history`), 그 안에서 손으로 설치한 것의 기록은 없습니다. 그 이미지의 라이브러리 조합은 pip 의 의존 규칙으로는 설치되지 않는 조합이기도 합니다(`opencv-python 5.0.0.93` 은 numpy 2 이상을 요구하는데 numpy 는 1.23.5 — 그 이미지의 `pip check` 가 같은 충돌을 찍습니다). 그 이미지 없이도 해시까지 같은 값이 나오는 것은 조립 파일의 마지막 줄로 재방문 시험 녹화에서 확인됐습니다(위).

5. **녹화는 이 묶음에도 NAS 에도 없습니다.** 녹화 없이 할 수 있는 것은 1 · 2 · 4절(파일 확인, 빌드, 기존 시험)까지이고, 원속도 재생(6절) · 주행 중 지도 채점 · 이전 0.33배속 재생 · 사후 지도는 녹화가 있어야 합니다. 폴더마다 metadata.yaml과 SQLite DB(`<폴더 이름>_0.db3`)가 함께 있어야 합니다. 재생기가 DB의 SHA-256을 `realtime/inputs.tsv`(원속도) · `replay/development.tsv`(0.33배속)의 값과 대조하고, 다르면 시작하지 않습니다.

| 무엇 | 폴더 이름(실제 이름 그대로) | DB 크기 | DB SHA-256 | 12월 23일에 있는 곳 |
|:---|:---|:---|:---|:---|
| **12월 23일 값의 녹화** — 재방문 시험 녹화의 항법 편향 1배 사본. 판 이름 `B64` | `2026-12-22-eval-blind-b64-bias-deviation-s2026122201` | 8,448,196,608 B | `1e54ecd6c92645647e4d46bfa348eaafbafd5a8091f85ffea7bb910afb159f8d` | 원 서버의 작업 폴더(보관소 아님 — 12월 23일 06:37 에 디스크로 복사한 사본), 인계자 개발 기기의 사본 하나. **오래 둘 자리가 정해지지 않았습니다 — 과제 담당자에게 받는 곳을 확인하세요. 이 문서만으로는 녹화를 받을 수 없고, 따라 한 기록도 여기서는 같은 서버의 사본을 썼습니다** |
| 그 사본의 원본(편향 없음) | `2026-12-22-eval-blind-b64` | 확인 안 됨 | 확인 안 됨 | 원 서버의 과제 작업 폴더 |
| 개발 B 경로 원본. 판 `br6K0m` | `2026-12-17-eval-b-r6` | 약 10.26 GB | `bbded7ee2ab27e40a7d06b4696c4c7c0f0ca33a8ab547006247245a5b0287071` | 연구실 Ubuntu 데이터 보관소 `2026-09-16_ksm-ubuntu_datasets/stonefish_bags/bags` |
| 개발 B 경로 편향 1배 사본. 판 `br6K1m` | `2026-12-17-eval-b-r6-bias-deviation-s0` | 약 7.39 GB | `13e5c0262986b8279112504992049a0dc711d3fffaf50af515eb07dc6d55213a` | 원 서버의 작업 폴더(보관소 아님). 원본에서 다시 만들 수 있음 |
| 개발 A 경로 원본. 판 `ar6K0m` | `2026-12-17-eval-a-r6` | 약 15.93 GB | `24aaf37d8232f9f7b22cbd173a2ed83f8eacfae0d403ab146a68ce59f12c2140` | 같은 보관소 |
| 긴 경로 원본. 판 `lr1K0m` | `2026-12-08-lawnmower-r1` | 약 22.16 GB | `a3335cd90e3c5ce9a3eef84d959f198b7b7187dd467ab5bf1c87c3e015b92645` | 같은 보관소 |
| 개발 A 경로 편향 1배 사본. 판 `ar6K1m` | `realtime/inputs.tsv` 의 폴더 이름 | 확인 안 됨 | 같은 표의 3열 | 원 서버의 작업 폴더(보관소 아님) |
| 넓은 경로 원본 | `2026-12-20-eval-wide-r2` | 확인 안 됨 | 확인 안 됨 | 같은 보관소(그 밤 서버 기록에서 옮김 — 해시 · 자리를 이 문서를 쓰며 확인하지 못함) |
| 넓은 경로 편향 1배 사본. 판 `wr2K1m` | `realtime/inputs.tsv` 의 폴더 이름 | 확인 안 됨 | 같은 표의 3열 | 원 서버의 작업 폴더(보관소 아님) — 12월 23일 06:36 에 지웠다가 08:34 에 원본에서 다시 만든 것(다시 만든 DB 의 해시가 표와 같았다고 기록됨) |
| 그 밖의 사본 여섯: 개발 A 편향 2 · 4배, 개발 B 편향 2 · 4배, 개발 B 편향 + 잡음 2 · 4배 | `realtime/inputs.tsv` 의 폴더 이름 | 사본마다 약 7–12 GB | 같은 표의 3열 | **없음 — 12월 23일 06:36 에 원 서버에서 지웠습니다**(다시 만들 수 있는 것으로 다룸). 쓰려면 원본에서 다시 만들어야 합니다 |
| 개발 A 편향 + 잡음 2 · 4배 사본. 판 `ar6K2n` · `ar6K4n` | 같은 표 | — | 같은 표의 3열은 **옛 해시** | **재생 못 함**: 다시 만든 사본의 해시가 표의 값과 달랐고(그래서 이 두 조건은 12월 22–23일에 돌리지 못함), 지금 다시 만든 사본은 재생기가 거부합니다 |
| 구조물 평가 녹화 | `2026-12-21-struct-holdout-r1` | 확인 안 됨 | 확인 안 됨 | 같은 보관소 |

「약」 이 붙은 크기는 그 밤 서버 작업 기록에서 옮긴 값입니다. 편향 · 잡음 사본은 원본에서 `stonefish_slam/tools/eval_dataset/make_eval_bag.py` 로 만든 것입니다(만든 명령과 편향 값은 사본 폴더의 README.md). 사본을 다시 만들었을 때 같은 해시가 나오는지는 사본마다 확인이 필요합니다 — 개발 A 경로 편향 + 잡음 2배 · 4배 사본 둘은 다시 만든 해시가 `realtime/inputs.tsv` · `replay/development.tsv` 의 값과 달라 재생을 중단한 기록이 있습니다(표의 두 줄 해시는 옛 사본의 것). 그 밤 서버에서 다시 만든 나머지 사본 아홉은 표와 같은 해시가 나왔다고 기록돼 있습니다(이 문서를 쓰며 직접 대조하지는 못함). 재방문 시험 녹화의 사본을 원본에서 다시 만들었을 때 같은 해시가 나오는지는 확인하지 않았습니다.

6. 원속도(1배속)로 재생하며 위치 추정과 3차원 지도를 함께 돌립니다. 설정 둘 가운데 하나를 고릅니다(뜻은 [실행 안내](README.md) 3절).

```bash
BAG=/path/to/2026-12-22-eval-blind-b64-bias-deviation-s2026122201
export KRIT_CPUSET=0-15      # 판을 묶을 코어. 그 밤의 값은 i7-14700 의 성능 코어 0–15 에 묶어 낸 것 — 기기의 코어 구성에 맞추거나, 묶지 않으려면 이 줄을 빼세요
bash run.sh realtime "$D/work" logodds10 B64 "$BAG" "$D/rt-logodds10"
bash run.sh realtime "$D/work" iwlo35    B64 "$BAG" "$D/rt-iwlo35"
export KRIT_MAP_REFERENCE="$D/simulation/evaluation/reference.npz"
bash run.sh mapscore "$D/rt-logodds10" B64 "$D/rt-logodds10-score"
cat "$D/rt-logodds10-score/octree/table.md"
bash run.sh mapscore "$D/rt-iwlo35" B64 "$D/rt-iwlo35-score"
cat "$D/rt-iwlo35-score/octree/table.md"
```

한 판은 재생 368초에 기동 · 종료를 더해 약 7분입니다. **시간을 재는 판이 도는 동안 같은 기기에서 다른 계산을 돌리지 마세요**(실행 안내 3절). 같은 이미지 · 같은 입력으로 다시 돌린 판이 늘 같은 해시를 내는 것은 아닙니다 — 재방문 시험 녹화에서는 되풀이한 판이 모두 같았지만 넓은 경로에서는 여덟 번 가운데 한 번, 긴 경로에서는 네 번 가운데 두 번 달랐습니다(실행 안내 3절).

7. 사후 지도 · 분류는 Python 3.12.11과 venv를 별도로 준비한 뒤 진행합니다. **Ubuntu 22.04 의 기본 Python 은 3.10 이라 `python3.12` 가 없습니다** — 따로 설치해야 하고(예: deadsnakes PPA, pyenv, uv 가운데 기기 관리 방침에 맞는 것), 이 문서는 그 걸음을 확인하지 않았습니다. 이 절은 따라 한 기록에 들어 있지 않습니다. 설치된 패키지 목록을 보관하세요. 가중치를 불러올 때는 출처와 해시부터 확인합니다.

```bash
for env in score fit recognition; do
  python3.12 -m venv "$D/$env"
done
export KRIT_PYTHON="$D/score/bin/python" KRIT_NUMBA_PYTHON="$D/fit/bin/python"
"$KRIT_PYTHON" -m pip install -r mapping/score-requirements.txt
"$KRIT_NUMBA_PYTHON" -m pip install -r mapping/fit-requirements.txt
"$D/recognition/bin/python" -m pip install -r recognition/requirements.txt
export KRIT_SCENE="$D/simulation/data/robots/bluerov2/bluerov2.scn"
export KRIT_MAP_REFERENCE="$D/simulation/evaluation/reference.npz"
```

[실행 안내](README.md)의 사후 지도 단계에는 같은 판의 센서 추출 폴더도 요청해 사용하세요. 분류는 위 recognition 환경의 Python과 `$D/weights/best.pt`를 사용합니다. 장면을 새로 렌더링하려면 별도로 연구실 stonefish_bringup, stonefish_sim 및 평가 때의 제어기·시뮬레이터 확장이 필요합니다. 녹화 재생에는 렌더링이 필요하지 않습니다. 이 자료만으로 과거와 동일한 새 녹화를 만들 수 있다고 확인한 범위는 아닙니다.
