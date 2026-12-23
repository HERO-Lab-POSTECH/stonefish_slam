#!/usr/bin/env bash
# Standalone, dedicated Linux host only. Do not use on a shared scheduler.
set -euo pipefail
root=$(cd "$(dirname "$0")" && pwd -P)
action=${1:-help}
case "$action" in
  check) exec python3 -B "$root/verify.py" ;;
  build|realtime|mapscore|replay) ;;
  *) cat <<'USAGE'
Usage: bash run.sh check
       bash run.sh build NEW_WORKDIR
       bash run.sh realtime WORKDIR SETTING TAG BAG_DIR NEW_OUTPUT      (1x replay with the live 3D map; SETTING = iwlo35 | logodds10)
       bash run.sh mapscore OUTPUT TAG NEW_SCORE_DIR                    (score the published map of a realtime run)
       bash run.sh replay WORKDIR TAG BAG_DIR NEW_OUTPUT                (earlier 0.33x replay, no live map)
USAGE
     exit 2 ;;
esac
: "${KRIT_IMAGE:?Set KRIT_IMAGE to a local ROS Humble image}"
python3 -B "$root/verify.py"
common=(--rm --init --pull never --network none -u "$(id -u):$(id -g)" -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1)
mount=/workspace/.wt/loc

if [[ $action == mapscore ]]; then
  # Evaluation only: reads the reference chart. Needs no GPU and no ROS underlay.
  test "$#" = 4
  : "${KRIT_MAP_REFERENCE:?Set KRIT_MAP_REFERENCE to simulation/evaluation/reference.npz}"
  run=$(realpath "$2")/runs/$3
  test -s "$run/map/final.bin"
  rect=$(awk -F '\t' -v t="$3" '$1==t {print $4; n++} END{exit n!=1}' "$root/realtime/inputs.tsv")
  [[ $rect =~ ^[a-z0-9]+$ ]] || { echo "No scoring rectangle is registered for $3"; exit 2; }
  mkdir "$4"
  docker run "${common[@]}" --cpus=2 -e KRIT_MAP_REFERENCE=/reference.npz \
    -v "$(realpath "$KRIT_MAP_REFERENCE"):/reference.npz:ro" -v "$root:/kit:ro" -v "$run:/run:ro" \
    -v "$(realpath "$4"):/score" "$KRIT_IMAGE" python3 -B /kit/realtime/map_score/score_run.py /run /score/octree "$rect"
  exit 0
fi

: "${KRIT_INSTALL:?Set KRIT_INSTALL to the ROS underlay install directory}"
test -f "$KRIT_INSTALL/setup.bash"
common+=(-v "$(realpath "$KRIT_INSTALL"):/workspace/install:ro")
if [[ $action == build ]]; then
  test "$#" = 2
  mkdir "$2"
  work=$(realpath "$2")
  mkdir -p "$work/src"
  cp -R "$root/stonefish_slam" "$work/src/"
  docker run "${common[@]}" --cpus="${KRIT_BUILD_CPUS:-2}" -v "$work:$mount" -w "$mount" "$KRIT_IMAGE" bash -ec '
    source /opt/ros/humble/setup.bash
    source /workspace/install/setup.bash
    MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --merge-install --packages-select stonefish_slam --parallel-workers 1 --cmake-args -DBUILD_TESTING=OFF
    test -x install/lib/stonefish_slam/slam_node'
  cp "$root/SOURCE_COMMIT" "$work/built"
  exit 0
fi

# realtime and replay share the checked inputs and the mounts.
if [[ $action == realtime ]]; then
  test "$#" = 6
  setting=$3; tag=$4; input=$(realpath "$5"); new=$6
  test -s "$root/realtime/settings/$setting.env"
  plan=$root/realtime/inputs.tsv; name_col=2; sha_col=3
else
  test "$#" = 5
  tag=$3; input=$(realpath "$4"); new=$5
  [[ $tag =~ ^(a|b)r6K[0-9]+[mn]$ ]] || exit 2
  plan=$root/replay/development.tsv; name_col=6; sha_col=8
fi
work=$(realpath "$2")
cmp "$root/SOURCE_COMMIT" "$work/built"
diff -qr "$root/stonefish_slam" "$work/src/stonefish_slam"
: "${KRIT_CAMERA:?Set KRIT_CAMERA to the camera assets root}"
: "${KRIT_DEPS:?Set KRIT_DEPS to the kornia dependency directory}"
: "${KRIT_TORCH:?Set KRIT_TORCH to the matching PyTorch site-packages}"
: "${KRIT_GPU:?Set KRIT_GPU to one local GPU index (realtime also accepts cpu: tool check only)}"
row=$(awk -F '\t' -v t="$tag" -v a="$name_col" -v b="$sha_col" '$1==t {print $a" "$b; n++} END{exit n!=1}' "$plan")
read -r bag expected <<< "$row"
test "$(basename "$input")" = "$bag"
test -s "$input/metadata.yaml"
(cd "$input"; printf '%s  %s\n' "$expected" "${bag}_0.db3" | sha256sum -c -)
(cd "$KRIT_CAMERA"; sha256sum -c "$root/replay/B55_model.sha256")
test -d "$KRIT_DEPS/kornia"
test -d "$KRIT_TORCH/torch"
mkdir "$new"
out=$(realpath "$new")
mkdir "$out/runs"
mounts=(-e OMP_NUM_THREADS=4 -e OPENBLAS_NUM_THREADS=4 -e MKL_NUM_THREADS=4 -e TORCH_HOME=/torch
  -v "$work:$mount:ro" -v "$root/replay:/bundle:ro" -v "$input:/bags/$bag:ro" -v "$out/runs:/out/runs"
  -v "$(realpath "$KRIT_DEPS"):/smr/deps:ro" -v "$(realpath "$KRIT_CAMERA")/src/LightGlue:/lg:ro"
  -v "$(realpath "$KRIT_CAMERA")/weights/torch:/torch:ro" -v "$(realpath "$KRIT_TORCH"):/cu126:ro")
if [[ $action == replay ]]; then
  [[ $KRIT_GPU =~ ^[0-9]+$ ]] || exit 2
  docker run "${common[@]}" --cpus=4 --gpus "device=$KRIT_GPU" -e NVIDIA_DRIVER_CAPABILITIES=compute,utility "${mounts[@]}" \
    -v "$root/stonefish_slam/verification/location/timed_node.py:$mount/install/lib/stonefish_slam/slam_node:ro" \
    "$KRIT_IMAGE" bash /bundle/replay_inside.sh "$tag" "$bag" server
  exit 0
fi
# realtime: no CPU quota (a quota throttles the node and it falls behind). KRIT_CPUSET pins the cores when given.
compute=(--name "${KRIT_NAME:-krit-kit-realtime-$tag-$setting}")
if [[ $KRIT_GPU == cpu ]]; then
  device=cpu
else
  [[ $KRIT_GPU =~ ^[0-9]+$ ]] || exit 2
  device=gpu
  compute+=(--gpus "device=$KRIT_GPU" -e NVIDIA_DRIVER_CAPABILITIES=compute,utility)
fi
if [[ -n ${KRIT_CPUSET:-} ]]; then compute+=(--cpuset-cpus "$KRIT_CPUSET"); fi
# KRIT_RATE (default 1) slows the replay on a machine that cannot keep up. A run at another rate is a tool check only.
rc=0
docker run "${common[@]}" "${compute[@]}" "${mounts[@]}" -e RT_RATE="${KRIT_RATE:-1}" \
  -v "$root/realtime:/rt:ro" -v "$root/SOURCE_COMMIT:/source_commit:ro" \
  -v "$root/realtime/rt_node.py:$mount/install/lib/stonefish_slam/slam_node:ro" \
  "$KRIT_IMAGE" bash /rt/inside.sh "$tag" "$bag" "$setting" "$device" || rc=$?
if [[ -s $out/runs/$tag/paired.csv ]]; then cat "$out/runs/$tag/paired.csv"; fi
if [[ -s $out/runs/$tag/map/summary.json ]]; then
  python3 -B "$root/realtime/completion.py" "$out/runs/$tag" || rc=$((rc > 0 ? rc : 1))
fi
echo "realtime run ended with code $rc (0 = complete and kept up)"
exit "$rc"
