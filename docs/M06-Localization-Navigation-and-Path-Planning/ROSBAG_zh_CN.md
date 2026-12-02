# M6 实操前置：先录制 rosbag，再运行实验

[English](ROSBAG.md) | [M6 首页](README_zh_CN.md) | [6.1 建图与导航](6.1_Nav2_Setup_and_Configuration/README_zh_CN.md)

M6 的单车主线已经包含 Gazebo Fortress 仿真。无论数据来自仿真还是实车，都先启动数据源并确认输入，再启动录包，最后才开始巡航、重定位或导航。建图和导航重启了时钟与 TF，应分别录成两个 bag；每次算法或参数对照也单独录制。首次采集时可以同时在线建图，保存的原始输入用于之后离线重算。

![采集、录制、检查与两种回放方式](images/bag_workflow.svg)

*图：操作流程示意。已有 PNG、JSON 和地图是结果材料；只有实际保存并检查过的 bag 才能作为传感器回放输入。*

## 0. 已有 bag：从这里开始

**把录制好的 bag 目录传给 `ros2 bag play`。** 播放器将消息重新发布为 ROS 话题，算法节点按话题接收。当前 `replay.launch.py` 负责启动算法，没有 `bag:=` 或 `bag_path:=` 参数；bag 路径在播放器命令中指定。

例如，课程录制命令 `record_bag.sh sim "$SESSION/bag"` 产生以下目录：

```text
build/m06_sessions/mapping_sim_01/
├── config/                     # 另行留存的配置，不是 bag 本体
└── bag/                        # BAG 指向这一层
    ├── metadata.yaml
    ├── bag_0.db3
    └── bag_1.db3                # 录制分片时可能有多个文件
```

传入包含 `metadata.yaml` 和全部数据分片的 `bag/` 目录。复制到另一台机器时保留整个目录；解压下载的数据后也指向这一层。可直接使用本机、移动硬盘或挂载目录中的绝对路径，例如 `BAG="/data/m6/run_01/bag"`，无需放进源码目录。路径含空格时仍保留双引号。

已有三维原始输入 bag 时，先完成一次构建，然后按下面两个终端操作即可开始离线建图。所有命令从课程仓库根目录执行；先结束实时仿真 / 驱动，并为两个终端选择相同且未占用的回放域。终端 A 启动算法：

```bash
M6=docs/M06-Localization-Navigation-and-Path-Planning
source "$M6/modules/setup.bash"
export ROS_DOMAIN_ID=73
export ROS_LOCALHOST_ONLY=1
ros2 launch j501_navigation replay.launch.py mode:=mapping lidar:=3d
```

终端 B 指定自己的 bag 路径，先检查再播放：

```bash
M6=docs/M06-Localization-Navigation-and-Path-Planning
source "$M6/modules/setup.bash"
export ROS_DOMAIN_ID=73
export ROS_LOCALHOST_ONLY=1
BAG="$PWD/build/m06_sessions/mapping_sim_01/bag"  # 改为你的 bag 目录
ros2 bag info "$BAG"
ros2 bag play "$BAG" --clock 100 --rate 0.5 --delay 3 \
  --qos-profile-overrides-path "$M6/modules/j501_navigation/config/bag_qos.yaml" \
  --topics /wheel/odometry /imu/data /livox/lidar /tf_static
```

`BAG` 是终端 B 的 shell 变量，真正传入数据的位置是 `ros2 bag play "$BAG"`；新终端不会继承另一个终端中的变量，必须分别设置环境。`bag info` 应确认这四个输入话题及对应消息类型 / 外参齐全，实车接口适配要求见第 1、5 节。播放后由新算法输出 `/odom`、`/scan`、检测结果和 `/map`。

| 要做的实验 | 终端 A | 终端 B |
| --- | --- | --- |
| 三维原始数据重新建图 | `replay.launch.py mode:=mapping lidar:=3d` | 上面的四个输入话题 |
| 二维原始数据重新建图 | `replay.launch.py mode:=mapping lidar:=2d` | 将播放命令中的 `/livox/lidar` 换成 `/scan` |
| 只重新运行三维检测 | `replay.launch.py mode:=perception lidar:=3d` | 同一组三维原始输入话题 |
| 查看已有定位、路径和检测输出 | 启动使用 `use_sim_time:=true` 的 RViz | 第 4 节的输出回放白名单 |

bag 路径、地图和参数分别传入：输入 bag 用 `ros2 bag play "$BAG"`；实时导航加载已有地图用 `run_navigation.sh map:=/absolute/path/office.yaml`；离线算法配置用 `replay.launch.py ekf_params:=... perception_params:=... slam_params:=...`。传入 bag 目录不会自动选择外部参数文件或旁边的地图。重算后保存地图与位姿图的命令见第 5 节。

## 1. 准备环境并启动数据源

以下命令均从自己的课程仓库根目录执行，不依赖作者机器路径。

```bash
M6=docs/M06-Localization-Navigation-and-Path-Planning
./"$M6"/modules/build.sh
source "$M6/modules/setup.bash"
ros2 bag record --help
ros2 bag play --help
```

缺少 `ros2 bag` 或 sqlite3 插件时，安装对应 Humble 包：`ros-humble-ros2bag`、`ros-humble-rosbag2-transport`、`ros-humble-rosbag2-storage-default-plugins`。录包使用 sqlite3，不要求 MCAP 插件。三维点云体积较大，应先确认目标磁盘空间；脚本按 300 秒分片，回放时传整个 bag 目录。

终端 A 启动仿真数据源，暂不运行 `survey`：

```bash
M6=docs/M06-Localization-Navigation-and-Path-Planning
./"$M6"/modules/run_mapping.sh
```

实车则启动 M3 已验证的底盘、轮速、IMU、雷达与 TF 发布程序。当前 `run_mapping.sh` / `run_navigation.sh` 固定启动仿真并使用仿真时间，不能作为实车启动入口。实车在线节点用 `use_sim_time:=false`，确认传感器时间已与系统时间对齐。

终端 B（每个新终端都要 source）：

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

`tf2_echo` 持续输出，确认后 Ctrl+C。仿真另运行 `ros2 topic echo /clock --once`，确认 Gazebo 没有暂停。实车使用实际传感器的 frame 检查 TF，不照抄 `laser_link`。本课离线重算要求 `Odometry`、`Imu`、`PointCloud2` 和对应外参；真实 Livox `CustomMsg` 应连同驱动消息包、逐点时刻和原始 IMU 一起保留，完成转换后才能进入本课 `PointCloud2` 检测节点。单纯重命名话题不能转换消息类型。

## 2. 在运动前开始录制

终端 C 加载环境，创建本次实验目录并录制；每次使用新名称：

```bash
M6=docs/M06-Localization-Navigation-and-Path-Planning
source "$M6/modules/setup.bash"
SESSION="$PWD/build/m06_sessions/mapping_sim_01"
mkdir -p "$SESSION"
./"$M6"/modules/record_bag.sh sim "$SESSION/bag"
```

真实数据源改为 `real`，例如额外保留驱动原始话题：

```bash
./"$M6"/modules/record_bag.sh real \
  "$PWD/build/m06_sessions/mapping_real_01/bag" /livox/imu
```

`sim` 会添加 `--use-sim-time` 并记录 `/clock`；收到首条时钟之前 recorder 不写入消息。`real` 使用系统接收时间，不添加上述选项，也不记录仿真真值。脚本在前台运行，不主动移动机器人；只为实际发现的话题建立记录，不存在的话题不会自动生成数据。确认 recorder 已订阅点云、轮速、IMU、TF 等必需输入后，再在 B 开始 6.1 的 `survey` 或实车采集运动。

脚本等价于以下核心命令，并额外加入后表的算法输出：

```bash
# 仿真；实车去掉 --use-sim-time 和 /clock
ros2 bag record -s sqlite3 -o build/m06_sessions/manual_sim_01/bag \
  --use-sim-time --max-bag-duration 300 \
  --qos-profile-overrides-path "$M6/modules/j501_navigation/config/bag_qos.yaml" \
  /clock /wheel/odometry /imu/data /livox/lidar /tf /tf_static /odom /scan
```

不要同时运行脚本与这个示例来重复录包。

| 记录内容 | 用途与检查 |
| --- | --- |
| `/wheel/odometry`、`/imu/data`、`/livox/lidar` | 重跑 EKF 与三维处理的原始输入；二维实验改以 `/scan` 为雷达输入 |
| `/tf_static`、`/tf`、`/joint_states` | 外参、原运行动态坐标关系和关节状态；确认传感器 frame 可连通 |
| `/odom`、`/scan`、`/map`、`/amcl_pose`、`/initialpose` | 对照原运行里程计、投影、地图和定位 |
| `/perception/ground`、`/perception/obstacles`、`/perception/boxes`、`/perception/detections` | 检测效果、每帧统计和处理耗时 |
| `/plan`、局部 / 全局 costmap 及 updates | 规划路线与障碍响应 |
| `/localization/metrics`、`/localization_ready`、算法选择与 `/lab/*` 显示输出 | 定位判定、所选算法和效果图复查 |
| `/cmd_vel` | 原运行控制输出的分析证据；后文回放白名单不包含此话题 |
| `/clock`、`/simulation/ground_truth`（仅仿真） | 采集时钟与独立评估；真值不输入 EKF、SLAM 或检测 |

`bag_qos.yaml` 为 `/tf_static` 保留 `reliable + transient_local`，避免录制晚于静态 TF 发布时丢失外参；同时保留地图与定位就绪等持久状态。其他话题使用 rosbag2 自动适配，传感器的 Best Effort 不能随意强改成 Reliable。若只有话题名却无数据，检查 `topic info --verbose` 中的类型、发布者和 QoS。

## 3. 留档、停车、检查 bag

在 B 中给同一次实验留档（将路径改为 C 中的同一 `SESSION`）：

```bash
SESSION="$PWD/build/m06_sessions/mapping_sim_01"
git rev-parse HEAD > "$SESSION/git-revision.txt"
ros2 topic list -t > "$SESSION/topics.txt"
cp -a "$M6/modules/j501_navigation/config" "$SESSION/config"
ros2 param dump /ekf_filter_node > "$SESSION/ekf-runtime.yaml"
ros2 param dump /slam_toolbox > "$SESSION/slam-runtime.yaml"
```

导航阶段改为导出 `/amcl`、`/planner_server` 和 `/controller_server` 的参数，并保存本次使用的地图 `.yaml + .pgm`、坐标系、目标、算法、成功状态、JSON 报告和失败原因。实车另保存驱动版本、实际话题 / 类型 / frame、标定与协方差、时间同步方式。bag 不包含参数、地图文件和服务 / Action 的完整交互，仍需这些旁路材料。

完成巡航后先停车，在 SLAM 仍运行时保存地图与位姿图；导航则等待结束并导出效果图。随后在 C 按 Ctrl+C，等待 recorder 正常退出并生成 `metadata.yaml`，再结束 A。不要让一个录包跨越 Gazebo 重启产生的时钟归零。

```bash
BAG="$PWD/build/m06_sessions/mapping_sim_01/bag"
ros2 bag info "$BAG"
```

检查所有分片存在、持续时间覆盖完整实验，必需输入消息数非零；`/tf_static` 至少含传感器外参，消息中的时间与 frame 与其他输入一致。频率乘以时长可作粗略数量核对，但还应关注 recorder 丢消息提示。只有 JSON 或截图不能代替 bag；`metadata.yaml` 缺失时检查是否异常终止，确认数据库分片完整后再用 `ros2 bag reindex "$BAG"` 修复索引，修复后仍需验收。未录到的数据无法由索引恢复。

## 4. 回放原运行输出，复查结果

结束原仿真和机器人驱动。使用独立回放域；所有回放终端都设置同一个域，示例 `73` 应选为本机未使用的值：

```bash
M6=docs/M06-Localization-Navigation-and-Path-Planning
source "$M6/modules/setup.bash"
export ROS_DOMAIN_ID=73
export ROS_LOCALHOST_ONLY=1
BAG="$PWD/build/m06_sessions/navigation_sim_01/bag"
rviz2 --ros-args -p use_sim_time:=true
```

先启动 RViz，再在另一个终端明确设置同一环境与 bag 路径，回放导航 bag：

```bash
M6=docs/M06-Localization-Navigation-and-Path-Planning
source "$M6/modules/setup.bash"
export ROS_DOMAIN_ID=73
export ROS_LOCALHOST_ONLY=1
BAG="$PWD/build/m06_sessions/navigation_sim_01/bag"  # 改为你的导航 bag 目录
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

在 RViz 设置 Fixed Frame 为 `map`，添加 Map、LaserScan、PointCloud2、Path、MarkerArray 与 TF；点云使用 Best Effort，持久地图使用 Transient Local。此方式直接重播已有结果，不启动 EKF、SLAM、AMCL 或检测来重复发布。同样适用于实车 bag：离线节点仍用 `use_sim_time:=true`。播放器按录制时的时间轴发布 `/clock`，白名单排除已录的 `/clock`，保证只有一个时钟源；也排除速度命令与仿真真值。

PNG / JSON 的单帧检测不等于整段传感器记录。若仅需重绘既有算法效果图，可以运行 `plot_algorithm_view.py` 读取快照 JSON；若要改参数重算，使用下一节。

## 5. 从原始输入重新运行 EKF、检测与 SLAM

先停止第 4 节的播放器。保持独立回放域，在所有终端重新启动所需节点，避免残留 TF、滤波状态和时间回跳。终端 A：

```bash
M6=docs/M06-Localization-Navigation-and-Path-Planning
source "$M6/modules/setup.bash"
export ROS_DOMAIN_ID=73
export ROS_LOCALHOST_ONLY=1
ros2 launch j501_navigation replay.launch.py mode:=mapping lidar:=3d
```

这个入口只启动 EKF、点云处理和 SLAM Toolbox，全部使用仿真时间；不启动 Gazebo、桥接、实车驱动、控制器或巡航程序。终端 B 只播放输入：

```bash
M6=docs/M06-Localization-Navigation-and-Path-Planning
source "$M6/modules/setup.bash"
export ROS_DOMAIN_ID=73
export ROS_LOCALHOST_ONLY=1
BAG="$PWD/build/m06_sessions/mapping_sim_01/bag"  # 改为你的原始输入 bag 目录
ros2 bag info "$BAG"
ros2 bag play "$BAG" --clock 100 --rate 0.5 --delay 3 \
  --qos-profile-overrides-path "$M6/modules/j501_navigation/config/bag_qos.yaml" \
  --topics /wheel/odometry /imu/data /livox/lidar /tf_static
```

不播放原 `/tf`、`/odom`、`/scan`、`/map` 或检测输出；新的 EKF 发布 `odom → base_footprint`，新的 SLAM 发布 `map → odom`，三维处理重新生成 `/scan`。静态底盘与传感器外参由 bag 的 `/tf_static` 提供。如果外参依赖活动关节，需要另行重建该链，不能套用本固定雷达流程。

纯二维 bag 用 `lidar:=2d`，播放 `/wheel/odometry /imu/data /scan /tf_static`，不再启动三维检测。6.3 仅比较点云参数时用 `mode:=perception lidar:=3d`，播放同一份三维原始输入，在 RViz 用 `base_footprint` 观察；这个模式不生成 `map → odom`。可通过 `ekf_params:=/absolute/path/ekf.yaml`、`perception_params:=...`、`slam_params:=...` 传入留档配置或新参数。

实车 bag 只有在输入话题、消息类型、frame、外参、单位和协方差与配置对齐后才能复用；先修改上述参数文件。真实 `CustomMsg` 或 Fast-LIO 需要各自的适配链，当前入口不提供转换。

若需保存重算结果，在独立终端、开始播放前先录新的输出目录；明确源 bag 和参数。不要覆盖原始 bag。SLAM 重新建图后，在播放末段按空格暂停播放器，保留其时钟发布及 SLAM 节点，另一个同域终端执行：

```bash
mkdir -p build/m06_maps/replay
ros2 run nav2_map_server map_saver_cli -f "$PWD/build/m06_maps/replay/office" \
  --ros-args -p use_sim_time:=true -p save_map_timeout:=15.0
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$PWD/build/m06_maps/replay/office_posegraph'}"
```

回放及实车数据使用这组原生命令，不调用会附加仿真出生点评估元数据的课程 `save_map` 工具。保存后再退出播放器和节点。遇到处理积压先降低 `--rate`，比较同一源 bag、参数和处理帧数；算法调度与异步处理仍可能影响输出，不能承诺逐位一致。不要用 `--loop` 连播来复用旧 SLAM 或检测状态。

## 6. 各课如何使用及验收

| 位置 | 必须增加的实际操作 |
| --- | --- |
| 6.1 建图 / 重定位 | 在 `survey` 前录建图 bag；重新启动导航后，先开新 bag 再执行 `relocalize`；提交两份 `bag info`、地图、参数和结果 |
| 6.2 规划 / 控制 | 每个在线对照试验在规划或运动前录新 bag，保留初始地图 / 位姿与路径 JSON；纯 `grid_plan` 无 ROS 数据源时只保存输入和 JSON |
| 6.3 检测 / 避障 | 在插入或移动障碍物之前录制，记录原始点云与检测输出；同一原始 bag 离线重算检测参数，再实时验证绕行 |
| 6.4 通信 / 编队 | talker / listener 也可先录通信话题；未来双车需分别保留命名空间传感器、TF、时间同步与两条轨迹，不能直接套单车绝对话题脚本 |
| 图片、地图与 validation | 附源 bag 路径、采集来源、代码版本、参数与生成命令；历史结果没有 bag 时明确标注，后续重新采集补齐 |

bag 是固定的观测序列。离线重算检测、EKF 或 SLAM 可以比较算法；重新运行控制器不会改变 bag 中的后续观测，不能证明新的导航闭环成功。改变控制器后应在实时仿真或实车重新执行并录制。M6 尚未提供可分发的历史 rosbag；已有 `validation/*.json` 和截图不应被称为完整 bag 数据集。
