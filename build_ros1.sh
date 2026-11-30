#!/usr/bin/env bash
# Build all packages using ROS Noetic and optional workspace-local dependencies.
set -eo pipefail
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$workspace_dir"
build_args=("$@")
set --
source /opt/ros/noetic/setup.bash

if [[ -f "$workspace_dir/.build_deps/mavros-root/setup-local.bash" ]]; then
    source "$workspace_dir/.build_deps/mavros-root/setup-local.bash"
fi

local_ros_prefix="$workspace_dir/.build_deps/prefix/opt/ros/noetic"
if [[ -d "$local_ros_prefix" ]]; then
    export CMAKE_PREFIX_PATH="$local_ros_prefix:${CMAKE_PREFIX_PATH:-}"
fi

if [[ ! -f src/livox_ros_driver2/package.xml ]]; then
    cp src/livox_ros_driver2/package_ROS1.xml src/livox_ros_driver2/package.xml
fi

dependency_options=()
if [[ -f "$local_ros_prefix/share/octomap/octomap-config.cmake" ]]; then
    dependency_options+=("-Doctomap_DIR=$local_ros_prefix/share/octomap")
fi
if [[ -f "$workspace_dir/.build_deps/livox-build/sdk_core/liblivox_lidar_sdk_static.a" ]]; then
    dependency_options+=(
        "-DLIVOX_LIDAR_SDK_LIBRARY=$workspace_dir/.build_deps/livox-build/sdk_core/liblivox_lidar_sdk_static.a"
        "-DLIVOX_LIDAR_SDK_INCLUDE_DIR=$workspace_dir/.build_deps/Livox-SDK2/include"
    )
fi

cmake_options=(-DROS_EDITION=ROS1 -DCMAKE_BUILD_TYPE=Release "${dependency_options[@]}")
build_host=$(hostname -s)
if [[ ${build_host,,} != visbotowl ]]; then
    exec catkin_make "${cmake_options[@]}" "${build_args[@]}"
fi

# Keep compiler children on one allowed CPU. CPU 0 is a low-power core on this board.
set -- "${build_args[@]}"
build_args=()
while (( $# )); do
    case "$1" in
        -j|--jobs)
            if [[ ${2:-} =~ ^[0-9]+$ ]]; then shift; fi
            ;;
        -j[0-9]*|--jobs=*) ;;
        *) build_args+=("$1") ;;
    esac
    shift
done
build_cpu=$(awk '/^Cpus_allowed_list:/ {split($2, cpus, /[-,]/); print cpus[1]}' /proc/self/status)
export CMAKE_BUILD_PARALLEL_LEVEL=1
exec taskset -c "$build_cpu" nice -n 19 ionice -c 3 chrt --idle 0 \
    catkin_make -j1 -l1 "${cmake_options[@]}" "${build_args[@]}"
