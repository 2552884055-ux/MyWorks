#!/usr/bin/env bash
set -e
source /opt/ros/noetic/setup.bash
source /home/orangepi/MyWorks/devel/setup.bash

PX4_DIR="/home/orangepi/PX4-Autopilot"
SIM_DIR="/home/orangepi/MyWorks/test/sim_px4_fastlio_ego"

source "${PX4_DIR}/Tools/setup_gazebo.bash" "${PX4_DIR}" "${PX4_DIR}/build/px4_sitl_default"
export ROS_PACKAGE_PATH="${ROS_PACKAGE_PATH}:${PX4_DIR}:${PX4_DIR}/Tools/sitl_gazebo"
export GAZEBO_MODEL_PATH="${SIM_DIR}/models:${GAZEBO_MODEL_PATH}"

exec roslaunch "${SIM_DIR}/sim_px4_fastlio_ego.launch" "$@"
