# M6 Practical Prerequisite: Record a rosbag Before Each Experiment

[中文](ROSBAG_zh_CN.md) | [M6 outline](README.md) | [6.1 Mapping and navigation](6.1_Nav2_Setup_and_Configuration/README_en_US.md)

The M6 single-robot workflow includes Gazebo Fortress simulation. For either simulated or physical data, start and check the source, start recording, then begin the survey, relocalization, or navigation. Record mapping and navigation in separate bags because restarting resets time and TF. Use a new bag for each algorithm/parameter trial. Initial acquisition can run mapping online while preserving raw inputs for later recomputation.

![Acquisition, recording, inspection, and two replay modes](images/bag_workflow.svg)

*Teaching illustration. Existing PNG, JSON, and map files are result artifacts; sensor replay requires an actual recorded and inspected bag.*

## 0. Use an Existing Bag

**Pass the recorded bag directory to `ros2 bag play`.** The player publishes its messages as ROS topics, which the processing nodes subscribe to. The current `replay.launch.py` starts algorithms and has no `bag:=` or `bag_path:=` argument; select the input path in the player command.

For example, `record_bag.sh sim "$SESSION/bag"` creates this structure:

```text
build/m06_sessions/mapping_sim_01/
├── config/                     # Separately archived settings, outside the bag
└── bag/                        # Point BAG here
    ├── metadata.yaml
    ├── bag_0.db3
    └── bag_1.db3                # Additional files when recording splits
```

Pass the `bag/` directory containing `metadata.yaml` and every data segment. Preserve the whole directory when copying between machines; point to this level after extracting downloaded data too. An absolute path on local, removable, or mounted storage works directly, such as `BAG="/data/m6/run_01/bag"`; it need not live in the source tree. Keep double quotes for paths containing spaces.

For an existing bag with raw 3D inputs, build the workspace once, then use these two terminals for offline mapping. Run from the course repository root, stop live simulation/drivers first, and choose the same unused replay domain in both terminals. Terminal A starts processing:

```bash
M6=docs/M06-Localization-Navigation-and-Path-Planning
source "$M6/modules/setup.bash"
export ROS_DOMAIN_ID=73
export ROS_LOCALHOST_ONLY=1
ros2 launch j501_navigation replay.launch.py mode:=mapping lidar:=3d
```

Terminal B selects, inspects, and plays your bag:

```bash
M6=docs/M06-Localization-Navigation-and-Path-Planning
source "$M6/modules/setup.bash"
export ROS_DOMAIN_ID=73
export ROS_LOCALHOST_ONLY=1
BAG="$PWD/build/m06_sessions/mapping_sim_01/bag"  # Replace with your bag directory.
ros2 bag info "$BAG"
ros2 bag play "$BAG" --clock 100 --rate 0.5 --delay 3 \
  --qos-profile-overrides-path "$M6/modules/j501_navigation/config/bag_qos.yaml" \
  --topics /wheel/odometry /imu/data /livox/lidar /tf_static
```

`BAG` is a shell variable in B; `ros2 bag play "$BAG"` supplies the actual input. New terminals do not inherit variables from another terminal, so configure each one explicitly. Use `bag info` to check all four input topics and their required types/extrinsics. Hardware adaptation is covered in sections 1 and 5. Processing produces new `/odom`, `/scan`, detections, and `/map`.

| Task | Terminal A | Terminal B |
| --- | --- | --- |
| Rebuild a map from raw 3D inputs | `replay.launch.py mode:=mapping lidar:=3d` | The four input topics above |
| Rebuild a map from raw 2D inputs | `replay.launch.py mode:=mapping lidar:=2d` | Replace `/livox/lidar` with `/scan` in the play command |
| Recompute 3D detection only | `replay.launch.py mode:=perception lidar:=3d` | The same raw 3D input topics |
| Inspect original localization, paths, and detections | RViz with `use_sim_time:=true` | The output replay allowlist in section 4 |

Supply bags, maps, and settings separately: use `ros2 bag play "$BAG"` for recorded input, `run_navigation.sh map:=/absolute/path/office.yaml` to load a map for live navigation, and `replay.launch.py ekf_params:=... perception_params:=... slam_params:=...` for offline processing settings. Selecting a bag directory does not automatically load neighboring parameter/map files. See section 5 for saving the recomputed map and pose graph.

## 1. Prepare the Environment and Start the Source

Run these commands from your own course repository root:

```bash
M6=docs/M06-Localization-Navigation-and-Path-Planning
./"$M6"/modules/build.sh
source "$M6/modules/setup.bash"
ros2 bag record --help
ros2 bag play --help
```

If the CLI or sqlite3 plugin is missing, install the matching Humble packages: `ros-humble-ros2bag`, `ros-humble-rosbag2-transport`, and `ros-humble-rosbag2-storage-default-plugins`. The recorder uses sqlite3, with no MCAP requirement. Check available disk space for 3D clouds. The helper splits files every 300 seconds; replay the entire bag directory.

In terminal A start simulation, without running `survey` yet:

```bash
M6=docs/M06-Localization-Navigation-and-Path-Planning
./"$M6"/modules/run_mapping.sh
```

For hardware, start the validated M3 chassis, wheel odometry, IMU, LiDAR, and TF publishers instead. The existing `run_mapping.sh` / `run_navigation.sh` always start simulation with simulation time; they are not hardware launchers. Hardware nodes use `use_sim_time:=false`, with sensor stamps synchronized to system time.

In terminal B (source the workspace in every new terminal):

```bash
M6=docs/M06-Localization-Navigation-and-Path-Planning
source "$M6/modules/setup.bash"
ros2 topic list -t
ros2 topic info /wheel/odometry --verbose
ros2 topic info /imu/data --verbose
ros2 topic info /livox/lidar --verbose
ros2 topic info /tf_static --verbose
ros2 run tf2_ros tf2_echo base_footprint laser_link
```

Stop continuous `tf2_echo` with Ctrl+C. For simulation, also run `ros2 topic echo /clock --once` and ensure Gazebo is running. For hardware, check the actual sensor frame. Recomputation expects `Odometry`, `Imu`, `PointCloud2`, and matching extrinsics. Preserve native Livox `CustomMsg`, driver message definitions, per-point timing, and raw IMU when applicable; convert them before using this module's `PointCloud2` detector. Renaming a topic does not convert its type.

## 2. Start Recording Before Motion

In terminal C source the workspace, choose a new session name, and record:

```bash
M6=docs/M06-Localization-Navigation-and-Path-Planning
source "$M6/modules/setup.bash"
SESSION="$PWD/build/m06_sessions/mapping_sim_01"
mkdir -p "$SESSION"
./"$M6"/modules/record_bag.sh sim "$SESSION/bag"
```

For hardware choose `real`, optionally adding original driver topics:

```bash
./"$M6"/modules/record_bag.sh real \
  "$PWD/build/m06_sessions/mapping_real_01/bag" /livox/imu
```

`sim` adds `--use-sim-time` and records `/clock`; no messages are written before the first clock arrives. `real` uses system receipt time and omits those options and simulator truth. The helper stays in the foreground and does not move the robot. Missing topics do not acquire invented data. Confirm recorder subscriptions to the required cloud, odometry, IMU, and TF inputs before starting `survey` or hardware acquisition in B.

The helper runs the following core command with the additional output topics listed below:

```bash
# Simulation; remove --use-sim-time and /clock for hardware.
ros2 bag record -s sqlite3 -o build/m06_sessions/manual_sim_01/bag \
  --use-sim-time --max-bag-duration 300 \
  --qos-profile-overrides-path "$M6/modules/j501_navigation/config/bag_qos.yaml" \
  /clock /wheel/odometry /imu/data /livox/lidar /tf /tf_static /odom /scan
```

Use either the helper or the manual example for a session.

| Recorded data | Purpose and checks |
| --- | --- |
| `/wheel/odometry`, `/imu/data`, `/livox/lidar` | Raw EKF/3D inputs; use `/scan` as the LiDAR input for a 2D trial |
| `/tf_static`, `/tf`, `/joint_states` | Extrinsics, original dynamic transforms, joint states; check sensor frame connectivity |
| `/odom`, `/scan`, `/map`, `/amcl_pose`, `/initialpose` | Original estimated odometry, projection, map, and localization |
| `/perception/ground`, `/perception/obstacles`, `/perception/boxes`, `/perception/detections` | Detection output, frame statistics, processing duration |
| `/plan`, local/global costmaps and updates | Reference path and obstacle response |
| `/localization/metrics`, `/localization_ready`, algorithm selectors, `/lab/*` display outputs | Localization checks, selected algorithms, visual evidence |
| `/cmd_vel` | Control-output evidence; excluded from replay allowlists below |
| `/clock`, `/simulation/ground_truth` (simulation only) | Acquisition time and independent evaluation; truth never enters EKF, SLAM, or detection |

`bag_qos.yaml` uses reliable/transient-local QoS for `/tf_static` so a recorder joining after static publication can receive extrinsics, and preserves map/readiness/selector state. Other topics use rosbag2 adaptation. Do not force Reliable subscriptions onto Best Effort sensors. If a topic name exists but no data arrive, check types, publishers, and QoS with `topic info --verbose`.

## 3. Archive Context, Stop, and Inspect

In B archive context using the same session directory as C:

```bash
SESSION="$PWD/build/m06_sessions/mapping_sim_01"
git rev-parse HEAD > "$SESSION/git-revision.txt"
ros2 topic list -t > "$SESSION/topics.txt"
cp -a "$M6/modules/j501_navigation/config" "$SESSION/config"
ros2 param dump /ekf_filter_node > "$SESSION/ekf-runtime.yaml"
ros2 param dump /slam_toolbox > "$SESSION/slam-runtime.yaml"
```

For navigation dump `/amcl`, `/planner_server`, and `/controller_server` instead, and archive the actual map `.yaml + .pgm`, frames, goal, algorithms, status, JSON reports, and failures. Hardware also needs driver versions, actual topics/types/frames, calibration/covariance, and clock synchronization details. A bag does not contain parameter files, map files, or complete service/Action interactions; keep this context separately.

After surveying, stop motion and save the map/pose graph while SLAM is running. For navigation, wait for completion and export the figure. Then Ctrl+C the recorder in C, wait for clean exit and `metadata.yaml`, and only then stop A. Do not span a Gazebo restart and clock reset within one bag.

```bash
BAG="$PWD/build/m06_sessions/mapping_sim_01/bag"
ros2 bag info "$BAG"
```

Check all split files, coverage of the full experiment, nonzero required input counts, static sensor transforms, and consistent message stamps/frames. Rate × duration provides a rough count check; also inspect recorder drop warnings. JSON/screenshots cannot replace a bag. If an interrupted recording lacks metadata, check complete database files before trying `ros2 bag reindex "$BAG"`, then inspect again. Reindexing cannot recover data never recorded.

## 4. Replay Original Outputs to Inspect Results

Stop the original simulation and robot drivers. Use a separate, unused replay domain in every replay terminal (example `73`):

```bash
M6=docs/M06-Localization-Navigation-and-Path-Planning
source "$M6/modules/setup.bash"
export ROS_DOMAIN_ID=73
export ROS_LOCALHOST_ONLY=1
BAG="$PWD/build/m06_sessions/navigation_sim_01/bag"
rviz2 --ros-args -p use_sim_time:=true
```

Start RViz first, then configure the same environment and an explicit bag path in another terminal:

```bash
M6=docs/M06-Localization-Navigation-and-Path-Planning
source "$M6/modules/setup.bash"
export ROS_DOMAIN_ID=73
export ROS_LOCALHOST_ONLY=1
BAG="$PWD/build/m06_sessions/navigation_sim_01/bag"  # Replace with your navigation bag directory.
ros2 bag info "$BAG"
ros2 bag play "$BAG" --clock 100 --rate 1.0 --delay 3 \
  --qos-profile-overrides-path "$M6/modules/j501_navigation/config/bag_qos.yaml" \
  --topics /tf /tf_static /odom /scan /livox/lidar /map /amcl_pose \
  /perception/ground /perception/obstacles /perception/boxes /perception/detections \
  /plan /local_costmap/costmap /local_costmap/costmap_updates \
  /global_costmap/costmap /global_costmap/costmap_updates \
  /localization/metrics /localization_ready /planner_selector /controller_selector \
  /lab/estimated_path /lab/reference_path /lab/algorithm_markers
```

Set RViz Fixed Frame to `map`, then add Map, LaserScan, PointCloud2, Path, MarkerArray, and TF displays. Use Best Effort for clouds and Transient Local for persistent maps. This mode replays results directly; do not also run EKF, SLAM, AMCL, or the detector to publish duplicates. Hardware bags use `use_sim_time:=true` for offline consumers too. The player generates `/clock` from recorded timing; the allowlist excludes the recorded `/clock` to keep one clock publisher, along with velocity commands and simulator truth.

Single-frame PNG/JSON detections are not complete sensor histories. For rendering an existing snapshot, use `plot_algorithm_view.py`; for parameter changes, use the next section.

## 5. Recompute EKF, Detection, and SLAM from Raw Inputs

Stop the previous player. Keep the separate replay domain and restart processing nodes for each trial to clear TF/filter state and time jumps. In A:

```bash
M6=docs/M06-Localization-Navigation-and-Path-Planning
source "$M6/modules/setup.bash"
export ROS_DOMAIN_ID=73
export ROS_LOCALHOST_ONLY=1
ros2 launch j501_navigation replay.launch.py mode:=mapping lidar:=3d
```

This launches only EKF, cloud processing, and SLAM Toolbox with simulation time. It starts no Gazebo, bridge, driver, controller, or survey client. In B play only the inputs:

```bash
M6=docs/M06-Localization-Navigation-and-Path-Planning
source "$M6/modules/setup.bash"
export ROS_DOMAIN_ID=73
export ROS_LOCALHOST_ONLY=1
BAG="$PWD/build/m06_sessions/mapping_sim_01/bag"  # Replace with your raw-input bag directory.
ros2 bag info "$BAG"
ros2 bag play "$BAG" --clock 100 --rate 0.5 --delay 3 \
  --qos-profile-overrides-path "$M6/modules/j501_navigation/config/bag_qos.yaml" \
  --topics /wheel/odometry /imu/data /livox/lidar /tf_static
```

Exclude original `/tf`, `/odom`, `/scan`, `/map`, and detections. The new EKF owns `odom → base_footprint`, SLAM owns `map → odom`, and 3D processing regenerates `/scan`. Recorded `/tf_static` supplies fixed chassis/sensor extrinsics. A sensor on moving joints needs its own transform reconstruction; this fixed-LiDAR workflow is insufficient for it.

For a 2D bag use `lidar:=2d` and play `/wheel/odometry /imu/data /scan /tf_static`, without 3D processing. For 6.3 detection comparisons use `mode:=perception lidar:=3d` and the same 3D raw-input allowlist. Inspect in `base_footprint`; perception mode does not publish `map → odom`. Supply archived or modified settings with `ekf_params:=/absolute/path/ekf.yaml`, `perception_params:=...`, and `slam_params:=...`.

Hardware requires aligned input topics, types, frames, extrinsics, units, and covariance; adapt the parameter files first. Native `CustomMsg` or Fast-LIO requires its own adaptation chain, which this launcher does not implement.

To preserve recomputed outputs, start another recorder in a new directory before playback, identify the source bag/configuration, and retain the original bag. To save a recomputed map, press Space near the end of playback to pause the player while retaining its clock publisher and SLAM node. In another same-domain terminal run:

```bash
mkdir -p build/m06_maps/replay
ros2 run nav2_map_server map_saver_cli -f "$PWD/build/m06_maps/replay/office" \
  --ros-args -p use_sim_time:=true -p save_map_timeout:=15.0
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$PWD/build/m06_maps/replay/office_posegraph'}"
```

Use these native commands for replay/hardware, rather than the course `save_map` helper that adds simulator-spawn evaluation metadata. Stop the player/nodes after saving. Reduce `--rate` if processing falls behind, and compare the same source, settings, and processed frame counts. Asynchronous scheduling can still affect results; bitwise equality is not guaranteed. Do not loop a bag into persistent SLAM/detector state.

## 6. Per-Lesson Use and Acceptance

| Location | Required practical addition |
| --- | --- |
| 6.1 Mapping/localization | Record before `survey`; after navigation restart record a new bag before `relocalize`; submit both bag-info reports, maps, settings, and results |
| 6.2 Planning/control | Record before each online planning/motion comparison; retain initial map/pose and path JSON. Standalone `grid_plan` has no ROS source and needs input/JSON records only |
| 6.3 Detection/avoidance | Record before inserting/moving obstacles; preserve raw clouds and detections. Recompute detection settings from one bag, then validate avoidance live |
| 6.4 Communication/formation | Record talker/listener topics first; future dual-robot bags need namespaced sensors/TF, synchronization, and both trajectories. The single-robot helper uses absolute topics |
| Images/maps/validation | Attach source bag path, source kind, revision, settings, and generation command. Mark historical results with missing bags and reacquire later |

A bag is a fixed observation sequence. It supports detection, EKF, and SLAM comparisons; changing a controller does not change subsequent recorded observations and cannot demonstrate a new navigation feedback loop. Validate controller changes in live simulation/hardware and record a new trial. M6 currently provides no historical rosbag dataset; existing validation JSON and screenshots are not complete bags.
