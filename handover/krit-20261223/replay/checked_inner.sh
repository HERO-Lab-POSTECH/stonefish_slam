#!/bin/bash
# smr_inner.sh -- copy of camstereo/evalC/bin/e6_inner.sh (sha256 728be1a6..., the G13 / r6 replay procedure; the original
# is not touched) for the smr replays, changed in two places only, both so that ④ can be scored on the node's own last
# trajectory (lead 12-19 14:4x, operator: ④ = the result after every loop optimisation has finished):
#   1. the recorded topics add /stonefish_slam/slam/traj (slam.py publish_trajectory: every keyframe pose, in keyframe
#      order, published after each keyframe's graph and loop updates);
#   2. teardown order: the node is stopped (SIGINT, same 5 s after play end as before -- no drain) BEFORE the recorder, so
#      the node's last trajectory message is in the bag. In e6_inner.sh the recorder went first and a message published
#      in between was lost. The node's input and run are unchanged.
# Everything below is e6_inner.sh's text otherwise.
# Runs INSIDE the throwaway replay container (judge3). Copy of stack3/st_inner_j.sh, changed in: the install overlay is
# the WT argument (stackj3 = candidate, stack2 = the 6efe4f7 baseline); the run directory is /out/runs/<tag> (/out = judge3);
# the [HBIAS] check: role cand must log heading_bias.enable=True and loop.covariance_scale=<override value>, role base must
# log no [HBIAS] line (mismatch -> rc "HBIAS CONFIG MISMATCH", the run goes on, the table does not use it); the gyro lines
# of the start log and the dump file size are recorded. Everything else as st_inner_j.sh: stereo topics, the bag's own QoS,
# use_sim_time with --clock, the play rate (third argument), the node stopped 5 s after play ends (no drain).
# usage (inside the container): j3_inner.sh <tag> <bag> <rate> <cand|base> <wt>
TAG=$1; BAG=$2; RATE=$3; ROLE=$4; WT=$5; CAM=cam
source /opt/ros/humble/setup.bash; source /workspace/install/setup.bash; source /workspace/.wt/$WT/install/setup.bash
export PYTHONPATH=/smr/deps:/lg:$PYTHONPATH
R=/out/runs/$TAG
OVF=$R/override.yaml
{ echo "cpu.max $(cat /sys/fs/cgroup/cpu.max)"; echo "== cpu.stat before $(date +%T)"; cat /sys/fs/cgroup/cpu.stat; } > $R/cgroup.txt
echo "built $(cat $R/built_sha.txt)" > $R/commit.txt
echo "install $(ros2 pkg prefix stonefish_slam)" >> $R/commit.txt
OVR="override_config:=$OVF"
echo "rate $RATE role $ROLE override $OVF:" >> $R/commit.txt
grep -v '^#' $OVF >> $R/commit.txt
TOPICS="/bluerov2/fls/image /bluerov2/imu /bluerov2/dvl /bluerov2/pressure /bluerov2/altitude /bluerov2/odometry"
[ "$CAM" = "cam" ] && TOPICS="$TOPICS /bluerov2/stereo/left/image_color /bluerov2/stereo/left/camera_info /bluerov2/stereo/right/image_color /bluerov2/stereo/right/camera_info"
setsid ros2 launch stonefish_slam slam.launch.py vehicle_name:=bluerov2 use_sim_time:=true rviz:=false \
  evaluate:=false enable_2d_mapping:=false enable_3d_mapping:=false $OVR > $R/launch.log 2>&1 &
LP=$!
for i in $(seq 120); do grep -q 'SLAM node is initialized' $R/launch.log && break; sleep 1; done
HB=$(grep -a '\[HBIAS\] config' $R/launch.log | head -1)
echo "hbias config: ${HB:-none}" >> $R/commit.txt
grep -a -i 'gyro' $R/launch.log | head -5 >> $R/commit.txt
grep -a '\[LOOP\] config' $R/launch.log | head -1 >> $R/commit.txt
WANT=$(sed -n 's/^ *loop.covariance_scale: *//p' $OVF)
if [ "$ROLE" = cand ]; then
  case "$HB" in *"heading_bias.enable=True"*"loop.covariance_scale=$WANT"*) ;; *) echo "HBIAS CONFIG MISMATCH (cand, want scale $WANT)" >> $R/rc;; esac
else
  grep -qa '\[HBIAS\]' $R/launch.log && echo "HBIAS CONFIG MISMATCH (base logs [HBIAS])" >> $R/rc
fi
grep -aq 'SLAM node is initialized' "$R/launch.log" &&
grep -aq "Sonar localization with auxiliary stereo, arrival log $R/loop_dump.camera.jsonl" "$R/launch.log" &&
grep -aq 'SSM sequential: sonar_main .*odom_heading_sigma=0.00436' "$R/launch.log" &&
grep -aq 'loop camera: stereo, left .* right .*stereo_cov_scale 21.36, stereo_time_offset -0.028 .*2f7359f70e625dc7' "$R/launch.log" &&
test ! -e "$R/rc" && kill -0 "$LP" || { echo "initialization failed before play"; exit 3; }
setsid ros2 bag record -s sqlite3 -o $R/bag /stonefish_slam/slam/odom /bluerov2/odometry /dead_reck/odom /bluerov2/altitude \
  /stonefish_slam/slam/traj > $R/record.log 2>&1 &
RP=$!
sleep 4
echo "play start $(date +%T) rate $RATE topics: $TOPICS" >> $R/rc
ros2 bag play /bags/$BAG --storage sqlite3 --clock --rate $RATE --disable-keyboard-controls \
  --topics $TOPICS > $R/play.log 2>&1
echo "play rc=$? $(date +%T)" >> $R/rc
{ echo "== cpu.stat at play end $(date +%T)"; cat /sys/fs/cgroup/cpu.stat; } >> $R/cgroup.txt
sleep 5
kill -INT -- -$LP 2>/dev/null
for i in $(seq 30); do kill -0 $LP 2>/dev/null || break; sleep 1; done
sleep 2
kill -INT -- -$RP 2>/dev/null
for i in $(seq 30); do kill -0 $RP 2>/dev/null || break; sleep 1; done
echo "teardown launch=$LP record=$RP (node first, then recorder)" >> $R/rc
{ echo "== cpu.stat after $(date +%T)"; cat /sys/fs/cgroup/cpu.stat; } >> $R/cgroup.txt
grep -a 'fft workers' $R/launch.log | head -1 >> $R/cgroup.txt
[ -f $R/bag/metadata.yaml ] && echo 'bag metadata ok' >> $R/rc || echo 'bag metadata MISSING' >> $R/rc
echo "dump $(ls -l $R/loop_dump.pkl 2>&1 | awk '{print $5, $NF}')" >> $R/rc
true
