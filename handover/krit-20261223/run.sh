#!/usr/bin/env bash
# Standalone, dedicated Linux host only. Do not use on a shared scheduler.
set -euo pipefail
root=$(cd "$(dirname "$0")" && pwd -P)
action=${1:-help}
case "$action" in
  check) exec python3 -B "$root/verify.py" ;;
  build|replay) ;;
  *) echo "Usage: bash run.sh check | build NEW_WORKDIR | replay WORKDIR TAG BAG_DIR NEW_OUTPUT"; exit 2 ;;
esac
: "${KRIT_IMAGE:?Set KRIT_IMAGE to a local ROS Humble image}"
: "${KRIT_INSTALL:?Set KRIT_INSTALL to the ROS underlay install directory}"
test -f "$KRIT_INSTALL/setup.bash"
python3 -B "$root/verify.py"
common=(--rm --init --pull never --network none -u "$(id -u):$(id -g)" -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1
    -v "$(realpath "$KRIT_INSTALL"):/workspace/install:ro")
mount=/workspace/.wt/loc
if [[ $action == build ]]; then
  test "$#" = 2
  mkdir "$2"
  work=$(realpath "$2")
  mkdir -p "$work/src"
  cp -R "$root/stonefish_slam" "$work/src/"
  docker run "${common[@]}" --cpus=2 -v "$work:$mount" -w "$mount" "$KRIT_IMAGE" bash -ec '
    source /opt/ros/humble/setup.bash
    source /workspace/install/setup.bash
    MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --merge-install --packages-select stonefish_slam --parallel-workers 1 --cmake-args -DBUILD_TESTING=OFF
    test -x install/lib/stonefish_slam/slam_node'
  cp "$root/replay/revision" "$work/built"
  exit 0
fi
test "$#" = 5
work=$(realpath "$2")
tag=$3
input=$(realpath "$4")
cmp "$root/replay/revision" "$work/built"
diff -qr "$root/stonefish_slam" "$work/src/stonefish_slam"
: "${KRIT_CAMERA:?Set KRIT_CAMERA to the camera assets root}"
: "${KRIT_DEPS:?Set KRIT_DEPS to the kornia dependency directory}"
: "${KRIT_TORCH:?Set KRIT_TORCH to the matching PyTorch site-packages}"
: "${KRIT_GPU:?Set KRIT_GPU to one local GPU index}"
[[ $KRIT_GPU =~ ^[0-9]+$ ]] || exit 2
[[ $tag =~ ^(a|b)r6K[0-9]+[mn]$ ]] || exit 2
mapfile -t rows < <(awk -F '\t' -v t="$tag" '$1==t {print $6" "$8}' "$root/replay/development.tsv")
test "${#rows[@]}" = 1
read -r bag expected <<< "${rows[0]}"
test "$(basename "$input")" = "$bag"
test -s "$input/metadata.yaml"
(cd "$input"; printf '%s  %s\n' "$expected" "${bag}_0.db3" | sha256sum -c -)
(cd "$KRIT_CAMERA"; sha256sum -c "$root/replay/B55_model.sha256")
test -d "$KRIT_DEPS/kornia"
test -d "$KRIT_TORCH/torch"
mkdir "$5"
out=$(realpath "$5")
mkdir "$out/runs"
docker run "${common[@]}" --cpus=4 --gpus "device=$KRIT_GPU" -e NVIDIA_DRIVER_CAPABILITIES=compute,utility \
  -e OMP_NUM_THREADS=4 -e OPENBLAS_NUM_THREADS=4 -e MKL_NUM_THREADS=4 -e TORCH_HOME=/torch \
  -v "$work:$mount:ro" -v "$root/stonefish_slam/verification/location/timed_node.py:$mount/install/lib/stonefish_slam/slam_node:ro" \
  -v "$root/replay:/bundle:ro" -v "$input:/bags/$bag:ro" -v "$out/runs:/out/runs" \
  -v "$(realpath "$KRIT_DEPS"):/smr/deps:ro" -v "$(realpath "$KRIT_CAMERA")/src/LightGlue:/lg:ro" \
  -v "$(realpath "$KRIT_CAMERA")/weights/torch:/torch:ro" -v "$(realpath "$KRIT_TORCH"):/cu126:ro" \
  "$KRIT_IMAGE" bash /bundle/replay_inside.sh "$tag" "$bag" server
