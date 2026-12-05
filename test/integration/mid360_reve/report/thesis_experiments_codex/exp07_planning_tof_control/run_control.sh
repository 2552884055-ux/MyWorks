#!/usr/bin/env bash
set -eo pipefail
source devel/setup.bash
if [ -f .build_deps/mavros-root/setup-local.bash ]; then source .build_deps/mavros-root/setup-local.bash; fi
out="$PWD/logs/thesis-experiments/control"
mkdir -p "$out"
export ROS_MASTER_URI=http://127.0.0.1:11507 ROS_IP=127.0.0.1 ROS_LOG_DIR="$out/ros" OPENBLAS_NUM_THREADS=1
roslaunch -p 11507 test/integration/mid360_reve/replay_ego_control.launch synthetic_tof:=false rviz:=false >"$out/launch.log" 2>&1 &
launch=$!
cleanup() {
    if [ -n "${rec:-}" ]; then kill -INT "$rec" 2>/dev/null || true; wait "$rec" || true; fi
    kill -INT "$launch" 2>/dev/null || true; wait "$launch" || true
}
trap cleanup EXIT
for _ in {1..45}; do
    if rosparam get /use_sim_time >/dev/null 2>&1; then break; fi
    sleep .2
done
rosbag record -O "$out/output.bag" /position_cmd /body_odometry /planning/bspline /tof/front /tof/rear /tof/left /tof/right \
    /thesis/tof_phase /offline_control/debug /offline_control/attitude_target >"$out/record.log" 2>&1 &
rec=$!
timeout 67 python3 test/integration/mid360_reve/report/thesis_experiments_codex/exp07_planning_tof_control/tof_feed.py
sleep 1
