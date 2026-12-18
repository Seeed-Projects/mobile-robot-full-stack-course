#!/usr/bin/env bash
set -eo pipefail
parking_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$parking_root"
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=75 ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$PWD/log/ros"
mkdir -p log/acceptance
install/automatic_parking/lib/automatic_parking/parking_supervisor --ros-args \
  -r __ns:=/automatic_parking -p replay_execution:=true -p geometry_verified:=true \
  >/dev/null 2>log/acceptance/replay-supervisor.log &
replay_pid=$!
trap 'kill -TERM "$replay_pid" 2>/dev/null || true; wait "$replay_pid" 2>/dev/null || true' EXIT
timeout 38 python3 -B tools/smoke_replay.py
