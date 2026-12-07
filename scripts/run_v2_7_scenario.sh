#!/usr/bin/env bash
# Run ONLY the POSTECH algorithm (stonefish_slam) on the integration scenario bags —
# no KMU / KNU / trajectory_integration nodes.
#
#   lig_v2.7   : /lig_nav (nav_interfaces/LIGnav) = dead reckoning + /clock source
#   kaist_v2.7 : /vehicle_synced/image/fls2/image/compressed (sonar)
#                /vehicle_synced/dynamics/odometry (GT — evaluation only: SLAM runs on /lig_nav
#                in its own local frame and the error accumulator aligns the first pose)
#
# The two bags were recorded in the same mission, so they must be played together
# from the SAME --start-offset. Default 59200 = start of the fusion leg used for
# evaluation (59152 = start of the FLS/camera z-descent leg); bags end at ~59725.
#
# From 김민종 colcon_ws2 (08-26~27 work, received 2026-12-07), ported to main's launch:
#   - data source + nssm off come from config/v2_7_scenario_overrides.yaml stacked on
#     config/real_bag_overrides.yaml (main's slam.launch.py has no ssm/nssm_enable args)
#   - ICP chain icp_real_bag.yaml, which equals the icp.yaml his run used
#   - SLANT_CORRECTION is gone: his 'floor' is main's default sonar.projection: altitude
#     (same numbers, test/test_floor_projection_equivalence.py); 'none' = legacy has no switch here
#   - the 2D trajectory-error accumulator is started below with the bag's GT topic
#     (slam.launch.py evaluate:=true would look for /bluerov2/odometry)
# Needs nav_interfaces (stonefish_sim repo) built in the sourced workspace.
#
# Env: SCENARIO_DIR (holds kaist_v2.7/ and lig_v2.7/) or KAIST_BAG + LIG_BAG,
#      WS_SETUP (default: <workspace>/install/setup.bash, found from this script's place),
#      START_OFFSET, PLAY_SECONDS, RATE, RVIZ, RECORD,
#      EFFECTIVE_RANGE (m, 0 = full range), MAP_FUSION_2D (ema|max),
#      MAPPING_POSE_SOURCE (slam|odom), OVERRIDE_CONFIG (comma-separated profiles)
set -o pipefail

WS_SETUP="${WS_SETUP:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)/install/setup.bash}"
KAIST_BAG="${KAIST_BAG:-${SCENARIO_DIR:+$SCENARIO_DIR/kaist_v2.7}}"
LIG_BAG="${LIG_BAG:-${SCENARIO_DIR:+$SCENARIO_DIR/lig_v2.7}}"
if [ -z "$KAIST_BAG" ] || [ -z "$LIG_BAG" ]; then
    echo "usage: SCENARIO_DIR=<dir holding kaist_v2.7/ and lig_v2.7/> $0" >&2
    echo "   or: KAIST_BAG=<kaist_v2.7 bag> LIG_BAG=<lig_v2.7 bag> $0" >&2
    exit 2
fi
source /opt/ros/humble/setup.bash
source "$WS_SETUP"

START_OFFSET="${START_OFFSET:-59200}"
PLAY_SECONDS="${PLAY_SECONDS:-650}"   # 59200 -> end (~525 s) + margin
RATE="${RATE:-1.0}"
RVIZ="${RVIZ:-false}"
RECORD="${RECORD:-}"                  # non-empty = record results to this NEW bag dir
SHARE="$(ros2 pkg prefix --share stonefish_slam)" || exit 1
OVERRIDE_CONFIG="${OVERRIDE_CONFIG:-$SHARE/config/real_bag_overrides.yaml,$SHARE/config/v2_7_scenario_overrides.yaml}"

if [ -n "$RECORD" ] && [ -e "$RECORD" ]; then
    echo "[run] RECORD=$RECORD already exists — move it away or pick another name" >&2
    exit 2
fi

PIDS=()
cleanup() { for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done; sleep 1; }
trap cleanup EXIT

echo "[run] stonefish_slam — sim time, rviz=$RVIZ"
ros2 launch stonefish_slam slam.launch.py \
    vehicle_name:=bluerov2 \
    mode:=slam \
    use_sim_time:=true \
    rviz:="$RVIZ" \
    enable_2d_mapping:=true \
    enable_3d_mapping:=true \
    override_config:="$OVERRIDE_CONFIG" \
    icp_config_file:=icp_real_bag.yaml \
    effective_range:="${EFFECTIVE_RANGE:-0}" \
    map_fusion_2d:="${MAP_FUSION_2D:-ema}" \
    mapping_pose_source:="${MAPPING_POSE_SOURCE:-slam}" \
    evaluate:=false &
PIDS+=($!)
ros2 run stonefish_slam traj_2d_error_accumulator --ros-args \
    -p use_sim_time:=true \
    -p ground_truth_topic:=/vehicle_synced/dynamics/odometry \
    -p align_first_pose:=true &
PIDS+=($!)

echo "[run] waiting 12s for the node to come up..."; sleep 12

if [ -n "$RECORD" ]; then
    echo "[run] recording -> $RECORD"
    ros2 bag record -s mcap -o "$RECORD" \
        /stonefish_slam/slam/odom \
        /stonefish_slam/slam/pose \
        /stonefish_slam/mapping/map_2d_image \
        /stonefish_slam/mapping/map_3d_octomap \
        /vehicle_synced/dynamics/odometry \
        /lig_nav &
    PIDS+=($!); sleep 3
fi

echo "[run] play LIG(--clock) + kaist sensors from offset $START_OFFSET (rate $RATE)"
# --disable-keyboard-controls 필수: 재생기가 터미널을 잡으려다 (timeout 이 만드는
# 별도 프로세스 그룹에서) SIGTTIN 으로 정지(T state)되는 것을 막는다.
ros2 bag play "$LIG_BAG" --storage sqlite3 --disable-keyboard-controls \
    --start-offset "$START_OFFSET" --rate "$RATE" --clock 100 &
PIDS+=($!)
timeout --foreground "$PLAY_SECONDS" \
    ros2 bag play "$KAIST_BAG" --storage sqlite3 --disable-keyboard-controls \
    --start-offset "$START_OFFSET" --rate "$RATE"

echo "[run] draining 15s"; sleep 15
echo "[run] DONE"
