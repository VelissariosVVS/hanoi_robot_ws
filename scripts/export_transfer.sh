#!/usr/bin/env bash
# Build the laptop planner in a disposable container, leaving the image unchanged.
set -eo pipefail
cd "$(dirname "$0")/.."
mkdir -p log
output=$(mktemp log/transfer.XXXXXX)
trap 'rm -f "$output"' EXIT
runner=(docker)
if [[ ! -w /var/run/docker.sock ]]; then
    runner=(sudo docker)
fi
"${runner[@]}" run --rm -i --network none --pull never \
    -v "$PWD/src/hanoi_task_planning:/opt/hanoi_ws/src/hanoi_task_planning:ro" \
    -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=44 "${1:-hanoi-galactic:thor-preview}" \
    bash -ec '
        source install/setup.bash >&2
        colcon build --packages-select hanoi_task_planning --cmake-clean-cache \
            --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF >&2 </dev/null
        source install/setup.bash >&2
        python3 - --transfer
    ' < scripts/export_approach.py > "$output"
python3 -m json.tool "$output" >/dev/null
mv "$output" log/transfer.json
echo "Saved log/transfer.json"
