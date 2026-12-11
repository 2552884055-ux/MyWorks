#!/usr/bin/env bash
set -eo pipefail
source devel/setup.bash
out="$PWD/logs/thesis-experiments/tof-sweep-braking"
mkdir -p "$out"
export ROS_MASTER_URI=http://127.0.0.1:11508 ROS_IP=127.0.0.1 ROS_LOG_DIR="$out/ros"
d=test/integration/mid360_reve/report/thesis_experiments_codex/exp07_planning_tof_control
roslaunch -p 11508 "$d/tof_sweep.launch" >"$out/launch.log" 2>&1 &
pid=$!
trap 'kill -INT "$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
for _ in {1..30}; do
    if rosparam get /use_sim_time >/dev/null 2>&1; then break; fi
    sleep .2
done
python3 "$d/tof_sweep.py" "$out/sweep.npy"
