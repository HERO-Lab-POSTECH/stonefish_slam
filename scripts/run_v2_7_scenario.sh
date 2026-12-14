#!/usr/bin/env bash
# Run ONLY the POSTECH algorithm (stonefish_slam) on the integration scenario bags —
# no KMU / KNU / trajectory_integration nodes.
#
#   lig_v2.7   : /lig_nav (nav_interfaces/LIGnav) = dead reckoning + /clock source
#   kaist_v2.7 : /vehicle_synced/image/fls2/image/compressed (sonar)
#                /vehicle_synced/dynamics/odometry (GT — evaluation only: SLAM runs on /lig_nav
#                as it is, drift included, and the error accumulator aligns the first pose)
#
# The two bags were recorded in the same mission, so they must be played together
# from the SAME --start-offset. Default 59200 = start of the fusion leg used for
# evaluation (59152 = start of the FLS/camera z-descent leg); bags end at ~59725.
#
# From 김민종 colcon_ws2 (08-26~27 work, received 2026-12-07), ported to main's launch:
#   - data source + loop closure off come from config/v2_7_scenario_overrides.yaml stacked on
#     config/real_bag_overrides.yaml (main's slam.launch.py has no ssm/nssm_enable args)
#   - ICP chain icp_real_bag.yaml, which equals the icp.yaml his run used
#   - SLANT_CORRECTION is gone: his 'floor' is main's default sonar.projection: altitude
#     (same numbers, test/test_floor_projection_equivalence.py); 'none' = legacy has no switch here
#   - the 2D trajectory-error accumulator is started below with the bag's GT topic
#     (slam.launch.py evaluate:=true would look for /bluerov2/odometry)
# Needs nav_interfaces (stonefish_sim repo) built in the sourced workspace.
#
# Env: SCENARIO_DIR (holds kaist_v2.7/ and lig_v2.7/) or KAIST_BAG + LIG_BAG (bag directories),
#      WS_SETUP (default: <workspace>/install/setup.bash, found from this script's place),
#      START_OFFSET, END_OFFSET (bag time in s, like START_OFFSET; empty = to the bag's end),
#      RATE, RVIZ, RECORD,
#      RECORD_STORAGE (sqlite3 | mcap, default sqlite3),
#      OVERRIDE_CONFIG (comma-separated profiles),
#      LOG_DIR (launch.log goes here; default a new /tmp/run_v2_7.* dir),
#      READY_TIMEOUT (s to wait for the SLAM node, default 120),
#      STOP_TIMEOUT (s to wait after SIGINT before SIGTERM, default 20),
#      DRAIN_QUIET (s without a new keyframe, the queue empty, before stopping; default 15),
#      DRAIN_TIMEOUT (s to wait for that at most, default 600)
# Exit status 0 = the window was played and every node was still up at its end.
set -o pipefail

die() { echo "[run] $*" >&2; exit 1; }

WS_SETUP="${WS_SETUP:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)/install/setup.bash}"
KAIST_BAG="${KAIST_BAG:-${SCENARIO_DIR:+$SCENARIO_DIR/kaist_v2.7}}"
LIG_BAG="${LIG_BAG:-${SCENARIO_DIR:+$SCENARIO_DIR/lig_v2.7}}"
if [ -z "$KAIST_BAG" ] || [ -z "$LIG_BAG" ]; then
    echo "usage: SCENARIO_DIR=<dir holding kaist_v2.7/ and lig_v2.7/> $0" >&2
    echo "   or: KAIST_BAG=<kaist_v2.7 bag> LIG_BAG=<lig_v2.7 bag> $0" >&2
    exit 2
fi
# Check the inputs before anything starts: a wrong path must not cost a node start-up.
for bag in "$KAIST_BAG" "$LIG_BAG"; do
    [ -f "$bag/metadata.yaml" ] \
        || { echo "[run] $bag is not a rosbag2 bag directory (no metadata.yaml)" >&2; exit 2; }
done
[ -f "$WS_SETUP" ] || { echo "[run] WS_SETUP=$WS_SETUP not found" >&2; exit 2; }
source /opt/ros/humble/setup.bash
source "$WS_SETUP"

START_OFFSET="${START_OFFSET:-59200}"
END_OFFSET="${END_OFFSET:-}"
RATE="${RATE:-1.0}"
RVIZ="${RVIZ:-false}"
RECORD="${RECORD:-}"                  # non-empty = record results to this NEW bag dir
RECORD_STORAGE="${RECORD_STORAGE:-sqlite3}"
READY_TIMEOUT="${READY_TIMEOUT:-120}"
SHARE="$(ros2 pkg prefix --share stonefish_slam)" || exit 1
OVERRIDE_CONFIG="${OVERRIDE_CONFIG:-$SHARE/config/real_bag_overrides.yaml,$SHARE/config/v2_7_scenario_overrides.yaml}"
ros2 pkg prefix nav_interfaces >/dev/null 2>&1 \
    || die "nav_interfaces is not in the sourced workspace — /lig_nav can be neither played nor read"

# The play window is bag time. Humble's `ros2 bag play` has no end option, so the
# kaist player gets a wall-clock limit of (END_OFFSET - START_OFFSET) / RATE; the
# player's own start-up (a few seconds of wall time) comes off the end of the window.
PLAY_LIMIT=()
if [ -n "$END_OFFSET" ]; then
    play_wall=$(awk -v s="$START_OFFSET" -v e="$END_OFFSET" -v r="$RATE" 'BEGIN {
        if (r + 0 <= 0 || e + 0 <= s + 0) exit 1
        w = (e - s) / r; printf "%d", (w == int(w)) ? w : int(w) + 1 }') \
        || { echo "[run] need END_OFFSET > START_OFFSET and RATE > 0" \
                  "(got $START_OFFSET, $END_OFFSET, $RATE)" >&2; exit 2; }
    PLAY_LIMIT=(timeout -s INT -k 10 "$play_wall")
fi

if [ -n "$RECORD" ]; then
    if [ -e "$RECORD" ]; then
        echo "[run] RECORD=$RECORD already exists — move it away or pick another name" >&2
        exit 2
    fi
    case "$RECORD_STORAGE" in
        sqlite3) ;;
        mcap) ros2 pkg prefix rosbag2_storage_mcap >/dev/null 2>&1 \
                  || die "RECORD_STORAGE=mcap, but rosbag2_storage_mcap is not installed — use sqlite3" ;;
        *) die "RECORD_STORAGE=$RECORD_STORAGE — sqlite3 or mcap" ;;
    esac
fi

LOG_DIR="${LOG_DIR:-$(mktemp -d /tmp/run_v2_7.XXXXXX)}"
mkdir -p "$LOG_DIR" || die "cannot create LOG_DIR=$LOG_DIR"
export LAUNCH_LOG="$LOG_DIR/launch.log"
: > "$LAUNCH_LOG" || die "cannot write $LAUNCH_LOG"   # an old log must not answer the readiness check

# Every background job runs in its own session / process group (setsid) and is
# stopped as a group: SIGINT (what `ros2 launch` and `ros2 bag` shut down cleanly
# on, and pass on to their nodes), a bounded wait, then SIGTERM, then SIGKILL.
# Humble's `ros2 launch` / `ros2 run` do not forward SIGTERM, so killing only the
# job's own pid left slam_node, the static TF publisher and the accumulator running.
# Run this as a script (not sourced, no job control) so setsid needs no fork and
# $! is the group id. Without job control bash starts `&` jobs with SIGINT ignored,
# and `ros2 run` passes that on to its node, so the SIGINT would not reach it:
# env --default-signal=INT gives every job the default SIGINT back.
STOP_TIMEOUT="${STOP_TIMEOUT:-20}"    # s to wait after SIGINT before escalating
PGIDS=()

group_alive() {  # is any non-zombie process left in process group $1?
    ps -e -o pgid=,stat= | awk -v g="$1" '$1 == g && $2 !~ /^Z/ {found = 1} END {exit !found}'
}

start_group() {  # run "$@" in a new process group; its id lands in LAST_PGID
    setsid env --default-signal=INT "$@" &
    LAST_PGID=$!
    PGIDS+=("$LAST_PGID")
    local i
    for ((i = 0; i < 20; i++)); do   # setsid() runs right after the fork; wait for it
        [ "$(ps -o pgid= -p "$LAST_PGID" 2>/dev/null | tr -d ' ')" = "$LAST_PGID" ] && return 0
        kill -0 "$LAST_PGID" 2>/dev/null || return 0      # already gone: the caller checks
        sleep 0.05
    done
    echo "[run] '$1' did not become its own process group — is this script being run with job control?" >&2
    exit 1
}

stop_group() {
    local g=$1 i
    group_alive "$g" || return 0
    kill -INT -- "-$g" 2>/dev/null
    for ((i = 0; i < STOP_TIMEOUT * 2; i++)); do group_alive "$g" || return 0; sleep 0.5; done
    echo "[run] process group $g still alive ${STOP_TIMEOUT}s after SIGINT — SIGTERM" >&2
    kill -TERM -- "-$g" 2>/dev/null
    for ((i = 0; i < 10; i++)); do group_alive "$g" || return 0; sleep 0.5; done
    echo "[run] process group $g — SIGKILL" >&2
    kill -KILL -- "-$g" 2>/dev/null
}

cleanup() {
    local rc=$? i
    # A second INT/TERM while the groups are being stopped must not end this loop:
    # it is what sends SIGTERM and SIGKILL to a group that ignored SIGINT.
    # (Restoring the default action here let it kill the script and leave the nodes.)
    trap - EXIT
    trap '' INT TERM
    for ((i = ${#PGIDS[@]} - 1; i >= 0; i--)); do stop_group "${PGIDS[i]}"; done
    exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# `ros2 launch` keeps running when one of its nodes dies; it says so in the log.
node_died() { grep -q ': process has died' "$LAUNCH_LOG"; }

echo "[run] stonefish_slam — sim time, rviz=$RVIZ, log $LAUNCH_LOG"
# tee ignores SIGINT so that it keeps copying launch's shutdown output until EOF.
start_group bash -c 'ros2 launch "$@" 2>&1 | (trap "" INT; exec tee "$LAUNCH_LOG")' launch \
    stonefish_slam slam.launch.py \
    vehicle_name:=bluerov2 \
    mode:=slam \
    use_sim_time:=true \
    rviz:="$RVIZ" \
    enable_2d_mapping:=true \
    enable_3d_mapping:=true \
    override_config:="$OVERRIDE_CONFIG" \
    icp_config_file:=icp_real_bag.yaml \
    evaluate:=false
LAUNCH_PGID=$LAST_PGID
start_group ros2 run stonefish_slam traj_2d_error_accumulator --ros-args \
    -p use_sim_time:=true \
    -p ground_truth_topic:=/vehicle_synced/dynamics/odometry \
    -p align_first_pose:=true \
    -p queue_size:=2000   # 20 s of 100 Hz GT: the SLAM pose of a frame comes out seconds later
ACC_PGID=$LAST_PGID

echo "[run] waiting up to ${READY_TIMEOUT}s for the SLAM node..."
for ((i = 0; ; i++)); do
    grep -q 'SLAM node is initialized' "$LAUNCH_LOG" && break
    if node_died || ! group_alive "$LAUNCH_PGID"; then
        die "the launch failed before the SLAM node came up — $LAUNCH_LOG"
    fi
    ((i < READY_TIMEOUT * 2)) || die "the SLAM node is not up after ${READY_TIMEOUT}s — $LAUNCH_LOG"
    sleep 0.5
done
group_alive "$ACC_PGID" || die "traj_2d_error_accumulator exited at start"

if [ -n "$RECORD" ]; then
    echo "[run] recording ($RECORD_STORAGE) -> $RECORD"
    start_group ros2 bag record -s "$RECORD_STORAGE" -o "$RECORD" \
        /stonefish_slam/slam/odom \
        /stonefish_slam/slam/pose \
        /stonefish_slam/mapping/map_2d_image \
        /stonefish_slam/mapping/map_3d_octomap \
        /vehicle_synced/dynamics/odometry \
        /lig_nav
    RECORD_PGID=$LAST_PGID
    for ((i = 0; ; i++)); do   # the recorder makes the bag directory once its storage is open
        [ -d "$RECORD" ] && break
        group_alive "$RECORD_PGID" || die "ros2 bag record exited at start"
        ((i < 30)) || die "ros2 bag record has not created $RECORD after 15s"
        sleep 0.5
    done
fi

echo "[run] play LIG(--clock) + kaist sensors, bag time $START_OFFSET..${END_OFFSET:-end} (rate $RATE)"
# --disable-keyboard-controls: the players take no keyboard input. As background
# jobs of a script their stdin is /dev/null, where rosbag2 turns the controls off
# anyway ("stdin is not a terminal device"); when stdin is a terminal, each
# player would switch it to raw mode and read the keys typed into it.
start_group ros2 bag play "$LIG_BAG" --storage sqlite3 --disable-keyboard-controls \
    --start-offset "$START_OFFSET" --rate "$RATE" --clock 100
LIG_PID=$LAST_PGID
start_group "${PLAY_LIMIT[@]}" \
    ros2 bag play "$KAIST_BAG" --storage sqlite3 --disable-keyboard-controls \
    --start-offset "$START_OFFSET" --rate "$RATE"
KAIST_PID=$LAST_PGID

# Wait for the kaist player; the LIG player (the /clock source) must not fail meanwhile.
waiting=("$LIG_PID" "$KAIST_PID")
while :; do
    wait -n -p who "${waiting[@]}"; rc=$?
    if [ "$who" = "$LIG_PID" ]; then
        [ "$rc" -eq 0 ] || die "the LIG player failed (rc $rc)"
        waiting=("$KAIST_PID")
        continue
    fi
    case $rc in
        0) ;;        # the bag ended
        124) ;;      # END_OFFSET reached (timeout)
        *) die "the kaist player failed (rc $rc)" ;;
    esac
    break
done

# Stop only once the node has processed every keyframe it chose: it drops the ones still queued
# when it stops (main(): executor.shutdown), so a fixed 15 s drain made the result depend on load
# (rev-spread 12-09). Each keyframe logs `kf_queue=<waiting>` when its processing starts; wait
# until the newest such line says 0 and no keyframe has started for DRAIN_QUIET s. Done here, not
# in the node: the script already owns the stop and reads the log, whereas the node would have to
# take SIGINT over from rclpy and finish before `ros2 launch` escalates to SIGTERM.
# ponytail: DRAIN_QUIET (15 s, the old fixed drain) must exceed one keyframe's processing and the
# gap between keyframes while the sonar backlog is worked off; past it the last keyframe can still
# be cut. Upgrade path: a "processing done" line per keyframe, or a service the script can ask.
DRAIN_QUIET="${DRAIN_QUIET:-15}"
DRAIN_TIMEOUT="${DRAIN_TIMEOUT:-600}"
echo "[run] draining: keyframe queue empty and ${DRAIN_QUIET}s without a new keyframe (at most ${DRAIN_TIMEOUT}s)"
last_n=-1
quiet=0
for ((i = 0; i < DRAIN_TIMEOUT * 2; i++)); do   # 0.5 s steps: bash runs a trap only between commands
    # a node that dies with keyframes queued never logs kf_queue=0: fail now, not after DRAIN_TIMEOUT
    node_died && die "a node of the launch died while draining — $LAUNCH_LOG"
    group_alive "$LAUNCH_PGID" || die "the launch exited while draining — $LAUNCH_LOG"
    n=$(grep -c 'kf_queue=' "$LAUNCH_LOG")
    q=$(grep -o 'kf_queue=[0-9]*' "$LAUNCH_LOG" | tail -n 1)
    if [ "$n" = "$last_n" ]; then quiet=$((quiet + 1)); else quiet=0; last_n=$n; fi
    [ "${q:-kf_queue=0}" = "kf_queue=0" ] && ((quiet >= DRAIN_QUIET * 2)) && break
    sleep 0.5
done
((i < DRAIN_TIMEOUT * 2)) \
    || echo "[run] warning: ${q:-no keyframe} after ${DRAIN_TIMEOUT}s — stopping with keyframes queued" >&2
node_died && die "a node of the launch died during the run — $LAUNCH_LOG"
group_alive "$LAUNCH_PGID" || die "the launch exited during the run — $LAUNCH_LOG"
group_alive "$ACC_PGID" || die "traj_2d_error_accumulator exited during the run"
if [ -n "$RECORD" ]; then
    stop_group "$RECORD_PGID"      # SIGINT first: the recorder writes metadata.yaml on the way out
    [ -f "$RECORD/metadata.yaml" ] || die "$RECORD has no metadata.yaml — the recording was not closed"
    echo "[run] recorded $RECORD"
fi
echo "[run] DONE"
