# Navigation result assets / 导航结果素材

[录包与回放](../../../ROSBAG_zh_CN.md) | [Recording and replay](../../../ROSBAG.md) | [Validation provenance](../validation/README.md)

这里的 Gazebo / RViz 截图、地图和结果图来自已有仿真记录。仓库没有随附这些历史实验的原始 rosbag；JSON 可以复绘已保存的曲线和快照，但不足以重新运行传感器处理。新增采集先录 bag，并在相应实验记录中附 bag 路径、`ros2 bag info`、来源（sim / real）、代码版本、参数和生成命令。新生成图片应引用同一次实验的数据。

These screenshots, maps, and plots document existing simulation runs. Original historical rosbags are not included. JSON can redraw stored traces/snapshots but cannot rerun sensor processing. Record before future experiments and attach the bag location, `ros2 bag info`, sim/real source, revision, settings, and generation command to each run. Derive figures from the same identified run.

| 素材 / Asset | 数据或生成入口 / Source or generator |
| --- | --- |
| `algorithm_view.png`、`algorithm_view_rviz.png` | `validation/algorithm_view/`；`/algorithm_view/save` 与 `j501_navigation/plot_algorithm_view.py` |
| `lidar_workflow.png` | `validation/lidar_workflow/`；`tools/plot_lidar_workflow.py` |
| `mapping_drift_comparison.png` | `validation/ekf_mapping/`；`tools/plot_mapping_drift.py` |
| `planning_results.png`、`arrival_cone_avoidance.png` | 单独规划 / 控制 JSON 与 `tools/plot_results.py`；不能合并为一次试验 / separate trials |
| `gazboo.png`、`arrival_cone.png` | 仿真界面截图；不是算法输入 / simulation screenshots, not algorithm inputs |
| `office_map.png` | 固定场景算法示意；实际课程建图结果另存 / fixture illustration, distinct from acquired SLAM maps |

上层 `images/` 中的架构图和公式图是教学示意，见 [素材源说明](../../../images/README.md)，不需要伪造对应的采集 bag。

Architecture/formula figures under `images/` are teaching illustrations; see their [source notes](../../../images/README.md). They do not represent bag acquisitions.
