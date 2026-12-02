#!/usr/bin/env bash
# Record before moving the robot; see ROSBAG_zh_CN.md / ROSBAG.md.
set -euo pipefail
if [[ $# -lt 2 || ( "$1" != sim && "$1" != real ) ]]; then
  printf 'Usage: %s sim|real OUTPUT_DIRECTORY [EXTRA_TOPIC ...]\n' "$0" >&2
  exit 2
fi
m6_source="$1"
m6_output="$2"
shift 2
m6_module_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if ! command -v ros2 >/dev/null || [[ "${ROS_DISTRO:-}" != humble ]]; then
  printf 'Source ROS 2 Humble (and your driver workspace) first.\n' >&2
  exit 2
fi
if [[ -e "$m6_output" ]]; then
  printf 'Bag output already exists: %s. Choose a new directory.\n' "$m6_output" >&2
  exit 2
fi
mkdir -p -- "$(dirname -- "$m6_output")"
m6_options=(-s sqlite3 -o "$m6_output" --max-bag-duration 300
  --qos-profile-overrides-path "$m6_module_dir/j501_navigation/config/bag_qos.yaml")
m6_topics=(/wheel/odometry /imu/data /livox/lidar /joint_states
  /tf /tf_static /odom /scan /map /amcl_pose /initialpose
  /perception/ground /perception/obstacles /perception/boxes /perception/detections
  /plan /local_costmap/costmap /local_costmap/costmap_updates
  /global_costmap/costmap /global_costmap/costmap_updates
  /localization/metrics /localization_ready /planner_selector /controller_selector
  /lab/estimated_path /lab/reference_path /lab/algorithm_markers /cmd_vel)
if [[ "$m6_source" == sim ]]; then
  m6_options+=(--use-sim-time)
  m6_topics+=(/clock /simulation/ground_truth)
fi
printf 'Start the experiment only after the recorder subscribes to its required inputs.\n'
printf 'Stop motion, finish saving results, then Ctrl+C this recorder and run ros2 bag info.\n'
exec ros2 bag record "${m6_options[@]}" "${m6_topics[@]}" "$@"
