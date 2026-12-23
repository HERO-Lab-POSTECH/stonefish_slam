#!/bin/bash
# Derived from frozen checked_inner.sh. Synchronous map + independent raw subscriber.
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
echo "cpuset $(awk '/Cpus_allowed_list/ {print $2}' /proc/self/status) cpus=unlimited OMP_NUM_THREADS=$OMP_NUM_THREADS OPENBLAS_NUM_THREADS=$OPENBLAS_NUM_THREADS MKL_NUM_THREADS=$MKL_NUM_THREADS" >> "$R/cgroup.txt"
python3 -B /rt/receiver.py "$R/map" > "$R/map/receiver.log" 2>&1 &
MP=$!
ARGS=(vehicle_name:=bluerov2 use_sim_time:=true rviz:=false evaluate:=false enable_2d_mapping:=false enable_3d_mapping:=true mode:=slam update_method:=$RT_METHOD "$OVR")
echo "ros2 launch stonefish_slam slam.launch.py ${ARGS[*]}" >> "$R/commit.txt"
setsid ros2 launch stonefish_slam slam.launch.py "${ARGS[@]}" > $R/launch.log 2>&1 &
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
for i in $(seq 100); do test -s "$R/map/receiver_ready" && break; sleep 0.1; done
test -s "$R/map/receiver_ready" && grep -aq RT_MAP_READY "$R/launch.log" && kill -0 "$MP" || exit 4
setsid ros2 bag record -s sqlite3 -o $R/bag /stonefish_slam/slam/odom /bluerov2/odometry /dead_reck/odom /bluerov2/altitude \
  /stonefish_slam/slam/traj > $R/record.log 2>&1 &
RP=$!
sleep 4
mark() { python3 -B -c 'import time,sys; print(sys.argv[1]+"="+str(time.monotonic_ns()))' "$1" >> "$R/rc"; }
kill -0 "$MP" && kill -0 "$RP" && kill -0 "$LP" || exit 5
if [ -n "${RT_PLAYER_PROFILE:-}" ]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE=/rt/$RT_PLAYER_PROFILE
  echo "player profile $(sha256sum "$FASTRTPS_DEFAULT_PROFILES_FILE")" >> "$R/commit.txt"
fi
mark play_start_ns
echo "play start $(date +%T) rate $RATE topics: $TOPICS" >> $R/rc
ros2 bag play /bags/$BAG --storage sqlite3 --clock --rate $RATE --disable-keyboard-controls \
  --topics $TOPICS > $R/play.log 2>&1
play_rc=$?
mark play_end_ns
echo "play rc=$play_rc $(date +%T)" >> $R/rc
{ echo "== cpu.stat at play end $(date +%T)"; cat /sys/fs/cgroup/cpu.stat; } >> $R/cgroup.txt
sleep 5
mark sigint_ns
kill -INT -- -$LP 2>/dev/null
for i in $(seq 30); do kill -0 $LP 2>/dev/null || break; sleep 1; done
sleep 2
kill -INT -- -$RP 2>/dev/null
for i in $(seq 30); do kill -0 $RP 2>/dev/null || break; sleep 1; done
touch "$R/map/stop_receiver"
wait "$MP" || exit 6
echo "teardown launch=$LP record=$RP (node first, then recorder)" >> $R/rc
{ echo "== cpu.stat after $(date +%T)"; cat /sys/fs/cgroup/cpu.stat; } >> $R/cgroup.txt
grep -a 'fft workers' $R/launch.log | head -1 >> $R/cgroup.txt
[ -f $R/bag/metadata.yaml ] && echo 'bag metadata ok' >> $R/rc || echo 'bag metadata MISSING' >> $R/rc
echo "dump $(ls -l $R/loop_dump.pkl 2>&1 | awk '{print $5, $NF}')" >> $R/rc
true
