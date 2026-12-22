#!/bin/bash
# One case in an already scheduled isolated ROS container. Never acquire a resource here.
set -eo pipefail
tag=$1
bag=$2
platform=$3
src=/workspace/.wt/loc/src/stonefish_slam
frozen=$src/verification/location
source /opt/ros/humble/setup.bash
source /workspace/install/setup.bash
source /workspace/.wt/loc/install/setup.bash
export PYTHONPATH="$frozen:/smr/deps:/lg:/bundle:$PYTHONPATH"
set -u
test -z "${PYTHONOPTIMIZE:-}"
(cd /bundle; sha256sum -c --quiet SHA256SUMS)
prefix=$(ros2 pkg prefix stonefish_slam)
test "$prefix" = /workspace/.wt/loc/install
test -x "$prefix/lib/stonefish_slam/slam_node"
cmp "$prefix/share/stonefish_slam/config/slam.yaml" "$src/config/slam.yaml"
cmp "$prefix/share/stonefish_slam/config/camera_vocabulary.npz" "$src/config/camera_vocabulary.npz"
plan=/bundle/development.tsv
node=$frozen/timed_node.py
case "$platform" in
  mac)
    test "$tag" != B55
    node=/bundle/image_timed_node.py
    ;;
  server)
    if [ "$tag" = B55 ]; then
        plan=/bundle/holdout.tsv
        test -s /handoff/recording.accepted
        test -s /handoff/bag.sha256
        (cd "/bags/$bag"; sha256sum -c /handoff/bag.sha256)
    fi
    ;;
  *) exit 1 ;;
esac
cmp "$node" "$prefix/lib/stonefish_slam/slam_node"
awk -F '\t' -v t="$tag" -v b="$bag" '$1==t && $6==b {n++} END{exit n!=1}' "$plan"
test -s "/bags/$bag/metadata.yaml"
test -s "/bags/$bag/${bag}_0.db3"
R=/out/runs/$tag
mkdir "$R"
cp /bundle/revision "$R/built_sha.txt"
sed "s|/runs/B55/|/runs/$tag/|" /bundle/B55_override.yaml > "$R/override.yaml"
if [ "$platform" = mac ]; then
    printf '%s\n' '    loop.camera.device: cpu' '    loop.camera.torch_threads: 1' >> "$R/override.yaml"
fi
date +%s%N > "$R/start_ns"
bash /bundle/checked_inner.sh "$tag" "$bag" 0.33 base loc
date +%s%N > "$R/stop_ns"
grep -q '^play rc=0 ' "$R/rc"
grep -q 'bag metadata ok' "$R/rc"
if grep -q 'MISMATCH' "$R/rc"; then exit 2; fi
if grep -aEq 'loop camera: off|stereo rig unusable|Traceback \(most recent call last\)' "$R/launch.log"; then exit 3; fi
test -s "$R/loop_dump.pkl"
python3 "$frozen/check_camera_trace.py" "$R" > "$R/trace_check.txt"
python3 "$frozen/check_timing.py" "$R" > "$R/time_check.txt"
python3 /bundle/smr_score_v2.py "$R"
python3 "$frozen/paired_online.py" "$R" > "$R/paired.csv"
cat "$R/paired.csv"
