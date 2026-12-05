#!/usr/bin/env bash
set -eo pipefail
source devel/setup.bash
d=test/integration/mid360_reve/report/thesis_experiments_codex/exp07_planning_tof_control
root="$PWD/logs/thesis-experiments"
out="$root/$1"
mkdir -p "$out"
export ROS_IP=127.0.0.1 ROS_MASTER_URI="http://127.0.0.1:$2" ROS_LOG_DIR="$out/ros" OPENBLAS_NUM_THREADS=1
export LD_LIBRARY_PATH="$root/ray-overlay/devel/lib:$LD_LIBRARY_PATH"
ldd devel/lib/ego_planner/ego_planner_node | rg "$root/ray-overlay/devel/lib/libplan_env.so" >"$out/library.log"
roslaunch -p "$2" "$d/ray_ablation.launch" clear:="$3" rviz:="${4:-false}" >"$out/launch.log" 2>&1 &
pid=$!
trap 'kill -INT "$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
for _ in {1..25}; do
    if rosparam get /thesis/ray_free_clear >/dev/null 2>&1; then break; fi
    sleep .2
done
python3 "$d/ray_capture.py" "$out/grid.npz"
