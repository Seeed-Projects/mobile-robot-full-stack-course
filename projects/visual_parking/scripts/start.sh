#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
if [[ ${1:-} != --hardware ]]; then
    exec python3 scripts/replay.py "$@"
fi
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$PWD/log/ros"
mkdir -p "$ROS_LOG_DIR"
exec python3 tools/parking_dashboard.py --bind 127.0.0.1 "$@"
