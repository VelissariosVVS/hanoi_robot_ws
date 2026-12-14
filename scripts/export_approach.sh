#!/usr/bin/env bash
# Run from the laptop. The container has no network or hardware access.
set -eo pipefail
cd "$(dirname "$0")/.."
mkdir -p log
output=$(mktemp log/approach.XXXXXX)
trap 'rm -f "$output"' EXIT
runner=(docker)
if [[ ! -w /var/run/docker.sock ]]; then
    runner=(sudo docker)
fi
"${runner[@]}" run --rm -i --network none --pull never \
    -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=44 "${1:-hanoi-galactic:thor-preview}" \
    bash -c 'source install/setup.bash >&2 && python3 -' \
    < scripts/export_approach.py > "$output"
python3 -m json.tool "$output" >/dev/null
mv "$output" log/approach.json
echo "Saved log/approach.json"
