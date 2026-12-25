#!/usr/bin/env bash
set -e
source /opt/ros/noetic/setup.bash
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
source "${WS_DIR}/devel/setup.bash"

PX4_DIR="${PX4_DIR:-/home/ym/PX4-Autopilot}"
SIM_DIR="${SCRIPT_DIR}"

if [[ -f "${PX4_DIR}/Tools/simulation/gazebo-classic/setup_gazebo.bash" ]]; then
    source "${PX4_DIR}/Tools/simulation/gazebo-classic/setup_gazebo.bash" "${PX4_DIR}" "${PX4_DIR}/build/px4_sitl_default"
    export ROS_PACKAGE_PATH="${ROS_PACKAGE_PATH}:${PX4_DIR}:${PX4_DIR}/Tools/simulation/gazebo-classic/sitl_gazebo-classic"
else
    source "${PX4_DIR}/Tools/setup_gazebo.bash" "${PX4_DIR}" "${PX4_DIR}/build/px4_sitl_default"
    export ROS_PACKAGE_PATH="${ROS_PACKAGE_PATH}:${PX4_DIR}:${PX4_DIR}/Tools/sitl_gazebo"
fi
export GAZEBO_MODEL_PATH="${SIM_DIR}/models:${GAZEBO_MODEL_PATH}"

# Auto-detect local X11 display when launched from SSH / VS Code remote terminal
if [[ -z "${DISPLAY:-}" ]]; then
    detected_display="$(who | awk -v u="${USER:-$(id -un)}" '$1==u && $2 ~ /^:[0-9]+/ {print $2; exit}')"
    if [[ -n "$detected_display" ]]; then
        export DISPLAY="$detected_display"
        if [[ -z "${XAUTHORITY:-}" && -f "/run/user/$(id -u)/gdm/Xauthority" ]]; then
            export XAUTHORITY="/run/user/$(id -u)/gdm/Xauthority"
        fi
    fi
fi

# Ensure sim_bridge.py connects to the same ROS master if -p <port> is passed
prev=""
for arg in "$@"; do
    if [[ "$prev" == "-p" ]]; then
        export ROS_MASTER_URI="http://127.0.0.1:${arg}"
        export ROS_IP="${ROS_IP:-127.0.0.1}"
        break
    fi
    prev="$arg"
done

# Run sim_bridge.py directly from sim/ without putting simulation scripts in src/FAST_LIO_GLOBAL
python3 "${SIM_DIR}/scripts/sim_bridge.py" &
BRIDGE_PID=$!
cleanup() {
    kill "$BRIDGE_PID" 2>/dev/null || true
    wait "$BRIDGE_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

roslaunch "${SIM_DIR}/sim_px4_fastlio_ego.launch" "$@"
