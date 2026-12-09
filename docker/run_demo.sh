#!/bin/bash
# Usage (inside the container): run_demo.sh [seq ...]   seq in: run spin short_corridor long_corridor
# Bags are expected in /data/<seq>.bag (mount the folder downloaded with docker/fetch_data.sh).
# Env: KEEP_BAGS=1 keeps the ~1 GB/min high-rate odometry bags. METHODS="hr2kilo hr2kilo_H fastlio2" (default), RATE=1.0 (rosbag play rate)
source /opt/ros/noetic/setup.bash; source /catkin_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:${ROS_PORT:-11564}
SEQS=${@:-run spin}; METHODS=${METHODS:-"hr2kilo hr2kilo_H fastlio2"}; RATE=${RATE:-1.0}
OUT=/data/results; mkdir -p $OUT; chmod a+rwx $OUT
roscore -p ${ROS_PORT:-11564} >/dev/null 2>&1 & CORE=$!; sleep 4
fail=0; summary=()
for s in $SEQS; do
  bag=/data/$s.bag; [ -f $bag ] || { echo "[demo] missing $bag"; fail=1; continue; }
  for m in $METHODS; do
    case $m in
      hr2kilo)   L="roslaunch /opt/demo/launch/hr2kilo_headless.launch high_rate:=false"; T=/aft_mapped_to_init;;
      hr2kilo_H) L="roslaunch /opt/demo/launch/hr2kilo_headless.launch high_rate:=true";  T=/aft_mapped_to_init;;
      fastlio2)  L="roslaunch /opt/demo/launch/fastlio_headless.launch"; T=/Odometry;;
    esac
    echo "[demo] === $s / $m ==="
    $L > $OUT/${s}_${m}.log 2>&1 & LP=$!; sleep 5
    rosbag record -O $OUT/${s}_${m}_odom.bag $T __name:=rec >/dev/null 2>&1 & sleep 2
    rosbag play -q -r $RATE $bag
    sleep 3; rosnode kill /rec >/dev/null 2>&1; sleep 2
    kill -INT $LP; wait $LP 2>/dev/null
    out=$(python3 /opt/demo/eval_traj.py $OUT/${s}_${m}_odom.bag $T "$s/$m") || fail=1
    echo "$out"; summary+=("$out")
    # high-rate odometry bags are ~1 GB per minute: drop them unless KEEP_BAGS=1
    [ $m = hr2kilo_H ] && [ "${KEEP_BAGS:-0}" != 1 ] && rm -f $OUT/${s}_${m}_odom.bag
    tm=$(grep -a "ave total" $OUT/${s}_${m}.log | tail -1 | sed -E 's/.*ave total: ([0-9.]+).*/\1/')
    [ -n "$tm" ] && { echo "[eval] $s/$m: mean processing time per scan = $tm ms"; summary+=("[eval] $s/$m: mean time/scan ${tm} ms"); }
  done
done
kill $CORE; wait 2>/dev/null
echo "[demo] ===== SUMMARY ====="; printf '%s\n' "${summary[@]}"
[ $fail = 0 ] && echo "[demo] RESULT: PASS" || echo "[demo] RESULT: FAIL"
