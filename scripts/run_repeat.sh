#!/bin/bash
# Repeat the GPS-free takeoff test N times and print a PASS/FAIL table.
# Usage:  bash run_repeat.sh <target_m> <runs>      e.g.  bash run_repeat.sh 1.0 10
# Needs vio_takeoff.py in the SAME folder as this script. Run it in a terminal where ROS is
# sourced, with the simulation, MAVROS and sim_vio_source.py running.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SCRIPT="$HERE/vio_takeoff.py"
TARGET=${1:-1.0}
RUNS=${2:-10}
CSV=~/repeat_results.csv
LOG=~/repeat_logs
if [ ! -f "$SCRIPT" ]; then echo "ERROR: $SCRIPT not found. Put vio_takeoff.py next to run_repeat.sh."; exit 2; fi
if ! grep -q "RESULT: " "$SCRIPT"; then echo "ERROR: $SCRIPT is the OLD version (no PASS/FAIL). Replace it with the new one."; exit 2; fi
mkdir -p "$LOG"
rm -f "$CSV"
pass=0
for i in $(seq 1 "$RUNS"); do
  echo "=== run $i of $RUNS at $TARGET m ==="
  timeout 180 python3 "$SCRIPT" --ros-args -p use_sim_time:=true \
      -p target:="$TARGET" -p dry_run:=false -p log_csv:="$CSV" > "$LOG/run_${TARGET}_$i.txt" 2>&1
  code=$?
  if [ "$code" -eq 0 ]; then
    pass=$((pass+1))
    grep "RESULT" "$LOG/run_${TARGET}_$i.txt" | sed 's/.*vio_takeoff\]: //'
  else
    echo "FAILED (exit code $code). Last lines of the log:"
    tail -n 4 "$LOG/run_${TARGET}_$i.txt" | sed 's/^/    /'
  fi
  sleep 10      # let the drone settle and the EKF recover between runs
done
echo "##### $TARGET m: $pass of $RUNS passed #####"
if [ -f "$CSV" ]; then echo "time,target_m,result,z_min,z_max,max_drift"; cat "$CSV"; fi
