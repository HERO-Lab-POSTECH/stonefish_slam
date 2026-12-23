#!/bin/bash
# One 1x replay case with the live 3D map, inside the ROS container that run.sh started.
# Reduced from the server run's rt/inside.sh (see DERIVATION.md): no schedule, lock, acceptance record or fixed tag.
set -eo pipefail
tag=$1
bag=$2
setting=$3
device=$4
src=/workspace/.wt/loc/src/stonefish_slam
frozen=$src/verification/location
source /opt/ros/humble/setup.bash
source /workspace/install/setup.bash
source /workspace/.wt/loc/install/setup.bash
export PYTHONPATH="/rt:$frozen:/smr/deps:/lg:/bundle:$PYTHONPATH"
set -u
test -z "${PYTHONOPTIMIZE:-}"
(cd /bundle; sha256sum -c --quiet SHA256SUMS)
(cd /rt; sha256sum -c --quiet SHA256SUMS)
prefix=$(ros2 pkg prefix stonefish_slam)
test "$prefix" = /workspace/.wt/loc/install
test -x "$prefix/lib/stonefish_slam/slam_node"
cmp /rt/rt_node.py "$prefix/lib/stonefish_slam/slam_node"
set -a; . "/rt/settings/$setting.env"; set +a
export RT_EXPECT=/rt/settings/$setting.json RT_PLAYER_PROFILE=player_shm44.xml
RT_RATE=${RT_RATE:-1}
for f in slam.yaml camera_vocabulary.npz "mapping/method_$RT_METHOD.yaml"; do
    cmp "$prefix/share/stonefish_slam/config/$f" "$src/config/$f"
done
awk -F '\t' -v t="$tag" -v b="$bag" '$1==t && $2==b {n++} END{exit n!=1}' /rt/inputs.tsv
test -s "/bags/$bag/metadata.yaml"
test -s "/bags/$bag/${bag}_0.db3"
R=/out/runs/$tag
mkdir "$R" "$R/map"
cp "$src/config/slam.yaml" "$src/config/mapping/method_$RT_METHOD.yaml" "$R/map/"
sha256sum "$prefix/share/stonefish_slam/launch/slam.launch.py" \
    "$prefix"/local/lib/python3.10/dist-packages/stonefish_slam/core/{slam,mapping_3d,dead_reckoning}.py \
    "$prefix"/local/lib/python3.10/dist-packages/stonefish_slam/*.so "$frozen/timed_node.py" > "$R/map/code.sha256"
cp /source_commit "$R/built_sha.txt"
cp "/rt/settings/$setting.env" "$R/arm.env"
# Localization overrides of the 12-22 runs, then the map setting's own lines (empty for iwlo35).
sed "s|/runs/B55/|/runs/$tag/|" /bundle/B55_override.yaml > "$R/override.yaml"
cat "/rt/settings/$setting.yaml" >> "$R/override.yaml"
if [ "$device" = cpu ]; then
    # No GPU: the stereo front end runs on the CPU. For checking that the tool runs; it does not keep up at 1x.
    printf '%s\n' '    loop.camera.device: cpu' '    loop.camera.torch_threads: 4' >> "$R/override.yaml"
fi
date +%s%N > "$R/start_ns"
bash /rt/inner.sh "$tag" "$bag" "$RT_RATE" base loc
date +%s%N > "$R/stop_ns"
grep -q '^play rc=0 ' "$R/rc"
grep -q 'bag metadata ok' "$R/rc"
if grep -q 'MISMATCH' "$R/rc"; then exit 2; fi
if grep -aEq 'loop camera: off|stereo rig unusable' "$R/launch.log"; then exit 3; fi
# The cell-centred ray model must be the one that ran (the Python ray path is the earlier model).
grep -aq 'running: octree: C++, ray model: C++ cell-centred model' "$R/launch.log" || exit 4
test -s "$R/loop_dump.pkl"
# An exception in the node fails the run, after the counts below are written: a node that fell behind is stopped
# in the middle of a keyframe and raises at its last publication, and the counts are what says so.
failed=0
if grep -aq 'Traceback (most recent call last)' "$R/launch.log"; then echo 'node_exception=1' >> "$R/rc"; failed=3; fi
# Keep incomplete coverage diagnosable even when a full-run scoring test refuses it.
check() {
    local label=$1
    shift
    if "$@"; then echo "$label=0" >> "$R/rc"; else echo "$label=$?" >> "$R/rc"; fi
}
check trace python3 "$frozen/check_camera_trace.py" "$R" > "$R/trace_check.txt"
check timing python3 "$frozen/check_timing.py" "$R" > "$R/time_check.txt"
check score python3 /bundle/smr_score_v2.py "$R"
check paired python3 "$frozen/paired_online.py" "$R" > "$R/paired.tmp"
if grep -qx 'paired=0' "$R/rc"; then cp "$R/paired.tmp" "$R/paired.csv"; fi
python3 -B /rt/report.py "$R" "/bags/$bag/metadata.yaml"
exit "$failed"
