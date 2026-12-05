#!/usr/bin/env bash
set -eo pipefail
source devel/setup.bash
experiment="$PWD/test/integration/mid360_reve/report/thesis_experiments_codex"
run="$PWD/logs/thesis-experiments/$1"
port="$2"
bag="$3"
shift 3
timing_args="$*"
mkdir -p "$run"
export ROS_MASTER_URI="http://127.0.0.1:$port" ROS_IP=127.0.0.1 ROS_LOG_DIR="$run/ros"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 ROSCONSOLE_CONFIG_FILE="$run/console.config"
printf '%s\n' 'log4j.logger.ros=INFO' 'log4j.logger.ros.fast_lio_global=DEBUG' >"$ROSCONSOLE_CONFIG_FILE"
cd "$experiment"
roslaunch -p "$port" replay.launch bag:="$bag" loop_profile:="$run/loop_profile.jsonl" "$@" >"$run/launch.log" 2>&1 &
launch=$!
cleanup() {
    if [ -n "${rec:-}" ]; then pkill -INT -P "$rec" 2>/dev/null || kill -INT "$rec" 2>/dev/null || true; wait "$rec" || true; fi
    if [[ " $timing_args " == *" timing:=true "* ]]; then python3 "$experiment/shutdown_clock.py" >/dev/null 2>&1 & fi
    kill -INT "$launch" 2>/dev/null || true
    wait "$launch" || true
}
trap cleanup EXIT
for _ in {1..35}; do
    if rosparam get /use_sim_time >/dev/null 2>&1; then break; fi
    sleep .2
done
rosparam dump "$run/parameters.yaml"
rosbag record -O "$run/output.bag" /Odometry /body_odometry /loop_backend/global_pose /loop_backend/home /loop_backend/home_match /tf /tf_static >"$run/record.log" 2>&1 &
rec=$!
sleep 9
while rosnode list 2>/dev/null | rg -xq '/thesis_player'; do sleep .5; done
sleep 3
cleanup
trap - EXIT
if [[ " $timing_args " == *" timing:=true "* ]]; then
    cp "$experiment/../../../../../src/FAST_LIO_GLOBAL/Log/fast_lio_time_log.csv" "$run/timing.csv"
fi
