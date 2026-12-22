# 새 Ubuntu GPU 기기에서 시작하기

대상은 Ubuntu 22.04 x86-64와 NVIDIA GPU 한 장을 배정받은 전용 컴퓨터입니다. 기존 실험은 ROS 2 Humble, RTX 4060 8 GB, 드라이버 575.57.08에서 수행했습니다. 여기 제공하는 새 이미지 조립 절차는 별도 Ubuntu에서 검증이 남아 있습니다. 같은 도구가 준비되더라도 실제 센서 처리 지연은 달라질 수 있습니다.

1. 연구실 GitHub와 NAS의 읽기 권한을 받습니다. [NVIDIA 드라이버](https://www.nvidia.com/en-us/drivers/), [Docker Engine](https://docs.docker.com/engine/install/ubuntu/), [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)을 설치하고 Docker 런타임 설정까지 마칩니다. 기기 관리자와 함께 `nvidia-smi`, `docker info` 및 컨테이너 GPU 접근을 확인합니다. 이후 명령은 Bash에서 실행합니다. 공유 서버에서는 실행하지 마세요.
2. Git, curl, ca-certificates, GNU coreutils, Python 3.10 이상, tar, gzip을 준비합니다. 인계 폴더를 현재 디렉터리로 잡습니다. NAS 과제 폴더 KRIT_20261223의 두 압축 파일과 SHA256SUMS를 새 폴더로 가져옵니다. 아래 경로는 사용자 환경에 맞춥니다.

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
git -C "$D/stonefish_sim" rev-parse HEAD
bash run.sh check
```

3. 양안 모델은 [LightGlue](https://github.com/cvg/LightGlue/tree/5a650c444718caffc2669dc0094cde908f42dd73)와 SuperPoint의 사용 조건을 확인하고 허용된 경우에만 아래처럼 원 배포처에서 받습니다. SuperPoint는 사용 범위 제한이 있어 별도입니다. 조건을 확인하지 못하면 양안 단계는 보류합니다. 다른 모델로 바꾼 값을 기존 결과에 합치지 마세요.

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

4. 이미지, 메시지, GPU 라이브러리를 설치합니다. 설치 단계만 외부 패키지 저장소에 접근합니다. 설치 스크립트가 CUDA 가시성과 두 모델의 로드까지 확인합니다. 이미지에 설치한 Python 수치 라이브러리와 별도 GPU 패키지 버전은 Dockerfile.ubuntu와 prepare_ubuntu.sh에 있습니다. 원 서버의 GPU 패키지 설치 목록을 참고했으며 모든 실제 import 버전의 기록은 없습니다.

```bash
export KRIT_IMAGE=krit-humble:handover-1223 KRIT_GPU=0
bash prepare_ubuntu.sh "$D/stonefish_sim" "$D/runtime"
export KRIT_INSTALL="$D/runtime/msgs/install"
export KRIT_DEPS="$D/runtime/deps" KRIT_TORCH="$D/runtime/torch"
bash run.sh build "$D/work"
```

5. 원본 녹화는 NAS와 코드 묶음에서 제외했습니다. 과제 데이터 관리자에게 연구실 Ubuntu 데이터 보관소의 `2026-09-16_ksm-ubuntu_datasets/stonefish_bags/bags` 아래 `2026-12-17-eval-b-r6` 폴더를 요청합니다. metadata.yaml과 SQLite DB를 한 폴더로 받습니다. 예시는 가공이 필요 없는 무편향 B입니다. 재생기가 해시를 확인합니다.

```bash
bash run.sh replay "$D/work" br6K0m /path/to/2026-12-17-eval-b-r6 "$D/online-b"
cat "$D/online-b/runs/br6K0m/paired.csv"
```

A 원본은 2026-12-17-eval-a-r6입니다. 편향본은 채점 뒤 정리하는 자료여서 별도 생성과 해시 검사가 필요합니다. 특히 A 편향·잡음 2배는 생성 해시가 과거와 달라 재생을 중단했습니다. 입력표는 계획 목록이므로 채점 완료 목록과 구분하세요. 구조물 평가 녹화는 2026-12-21-struct-holdout-r1입니다.

6. 지도·분류는 Python 3.12.11과 venv를 별도로 준비한 뒤 진행합니다. 설치된 패키지 목록을 보관하세요. 가중치를 불러올 때는 출처와 해시부터 확인합니다.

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

[실행 안내](README.md)의 지도 단계에는 같은 판의 센서 추출 폴더도 요청해 사용하세요. 분류는 위 recognition 환경의 Python과 `$D/weights/best.pt`를 사용합니다. 장면을 새로 렌더링하려면 별도로 연구실 stonefish_bringup, stonefish_sim 및 평가 때의 제어기·시뮬레이터 확장이 필요합니다. 녹화 재생에는 렌더링이 필요하지 않습니다. 이 자료만으로 과거와 동일한 새 녹화를 만들 수 있다고 확인한 범위는 아닙니다.

