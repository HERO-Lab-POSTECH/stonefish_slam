#!/usr/bin/env bash
# Run on a dedicated Linux amd64 host. No generated files in this source tree.
set -euo pipefail
test "$#" = 2 || { echo "Usage: bash prepare_ubuntu.sh SIM_SOURCE NEW_DIRECTORY"; exit 2; }
test "$(uname -sm)" = "Linux x86_64"
: "${KRIT_IMAGE:?Set a new local Docker image tag}"
: "${KRIT_CAMERA:?Set the camera model root}"
: "${KRIT_GPU:?Set the dedicated GPU index}"
[[ $KRIT_GPU =~ ^[0-9]+$ ]]
root=$(cd "$(dirname "$0")" && pwd -P)
bash "$root/run.sh" check
sim=$(realpath "$1")
test -f "$sim/stonefish_msgs/msg/DVL.msg"
test -f "$sim/nav_interfaces/msg/LIGnav.msg"
(cd "$KRIT_CAMERA"; sha256sum -c "$root/replay/B55_model.sha256")
if docker image inspect "$KRIT_IMAGE" >/dev/null 2>&1; then echo 'Choose an unused KRIT_IMAGE tag'; exit 2; fi
mkdir "$2"
out=$(realpath "$2")
mkdir -p "$out/msgs/src" "$out/torch" "$out/deps"
cp -R "$sim/stonefish_msgs" "$sim/nav_interfaces" "$out/msgs/src/"
docker build -t "$KRIT_IMAGE" - < "$root/Dockerfile.ubuntu"
base=(--rm --init --pull never --cpus=2 -u "$(id -u):$(id -g)" -e HOME=/tmp -e OMP_NUM_THREADS=1 -e OPENBLAS_NUM_THREADS=1)
docker run "${base[@]}" --network none -v "$out/msgs:/workspace" -w /workspace "$KRIT_IMAGE" bash -ec '
 source /opt/ros/humble/setup.bash
 colcon build --merge-install --parallel-workers 1 --packages-select nav_interfaces stonefish_msgs --cmake-args -DBUILD_TESTING=OFF
 test -s install/setup.bash'
docker run "${base[@]}" -v "$out/torch:/gpu" -v "$out/deps:/deps" "$KRIT_IMAGE" bash -ec '
 python3 -m pip install --no-cache-dir --target /gpu --index-url https://download.pytorch.org/whl/cu126 torch==2.13.0 torchvision==0.28.0
 python3 -m pip install --no-cache-dir --target /deps --no-deps kornia==0.8.2 kornia-rs packaging'
docker run "${base[@]}" --network none --gpus "device=$KRIT_GPU" -e NVIDIA_DRIVER_CAPABILITIES=compute,utility \
 -v "$out/torch:/cu126:ro" -v "$out/deps:/smr/deps:ro" -v "$KRIT_CAMERA/src/LightGlue:/lg:ro" \
 -v "$KRIT_CAMERA/weights/torch:/torch:ro" -e TORCH_HOME=/torch -e PYTHONPATH=/smr/deps:/lg \
 -v "$root/stonefish_slam/stonefish_slam/core:/core:ro" -w /core "$KRIT_IMAGE" python3 -B -c '
import torch, torchvision, kornia, numpy, gtsam
from learned_features import LearnedFrontEnd
assert torch.cuda.is_available() and torch.cuda.device_count()==1
print(torch.__version__, torchvision.__version__, kornia.__version__, numpy.__version__, torch.cuda.get_device_name())
print(LearnedFrontEnd().weights)'
printf 'export KRIT_INSTALL=%q KRIT_TORCH=%q KRIT_DEPS=%q\n' "$out/msgs/install" "$out/torch" "$out/deps"

