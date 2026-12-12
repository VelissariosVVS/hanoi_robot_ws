#!/usr/bin/env bash
set -eo pipefail
cd /opt/hanoi_ws
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
ros2 launch hanoi_moveit_config move_group.launch.py local_mock:=true rviz:=false > /tmp/move_group.log 2>&1 &
launch_pid=$!
cleanup() {
    if [[ $? != 0 ]]; then
        cat /tmp/move_group.log
    fi
    kill -INT "$launch_pid" 2>/dev/null || true
}
trap cleanup EXIT
timeout 30 ros2 run hanoi_moveit_config hanoi_scene.py
python3 -u tests/check_mock.py
