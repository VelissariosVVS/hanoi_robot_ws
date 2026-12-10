#!/usr/bin/env bash
set -eo pipefail

workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
if [[ ${ROS_DISTRO:-galactic} != galactic ]]; then
    printf 'Open a shell without the %s overlay to build Galactic.\n' "$ROS_DISTRO" >&2
    exit 1
fi
source /opt/ros/galactic/setup.bash
cd "$workspace"

case "${1:-all}" in
    controller)
        packages=(--packages-select hanoi_robot_description)
        ;;
    all)
        packages=(--packages-up-to hanoi_task_planning
                  moveit_task_constructor_capabilities moveit_task_constructor_visualization)
        ;;
    *)
        printf 'Usage: %s [all|controller]\n' "$0" >&2
        exit 2
        ;;
esac

export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
export MAKEFLAGS="${MAKEFLAGS:--j$CMAKE_BUILD_PARALLEL_LEVEL}"
colcon build --executor sequential "${packages[@]}" \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
