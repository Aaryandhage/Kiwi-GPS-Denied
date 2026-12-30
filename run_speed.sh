#!/usr/bin/env bash
# Usage: ./run_speed.sh 0.5     (one flight at that speed, output saved to a log)
set -eo pipefail
V=${1:?give a speed in m/s, e.g. ./run_speed.sh 0.5}
R=$HOME/kiwi-gps-denied
OUT=$R/results/speed_sweep
TAG=v${V}_$(date +%Y%m%d_%H%M%S)
mkdir -p "$OUT"
source /opt/ros/humble/setup.bash
cd "$R"
python3 -u nav/nav_mission.py --ros-args -p use_sim_time:=true -p planner:=mppi \
  -p goal_x:=14.0 -p goal_y:=0.0 -p goal_z:=1.5 -p speed:="$(printf '%.2f' "$V")" -p dry_run:=false \
  -p eval_world:="$R/sim/worlds/iris_arducopter_mppi_test_single.world" \
  -p models_dir:="$R/sim/models" \
  -p log_traj:="$OUT/${TAG}_path.csv" -p log_csv:="$OUT/runs.csv" 2>&1 | tee "$OUT/${TAG}.log"
