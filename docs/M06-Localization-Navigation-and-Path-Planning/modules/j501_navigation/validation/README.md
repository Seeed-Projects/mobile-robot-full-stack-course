# Validation records and bag provenance / 验证记录与录包来源

[中文录包实操](../../../ROSBAG_zh_CN.md) | [English recording lab](../../../ROSBAG.md)

现有 `ekf_mapping/`、`lidar_workflow/`、`algorithm_view/`、全局规划、控制与失败 JSON 是历史仿真结果，未附原始 rosbag。不能由这些 JSON 还原完整点云、IMU 或 TF 序列，也不能宣称完成了基于历史 bag 的算法回归。原有数值保持其原实验口径；后续按录包页重新采集补齐。

Existing mapping, detection, planning, control, and failure records are historical simulation outputs without original bags. They cannot reconstruct complete cloud/IMU/TF sequences or establish a regression against a historical bag. Interpret original values within their recorded scope; reacquire with the recording workflow for future comparisons.

每次新增实验至少留存以下材料；大 bag 放仓库 `build/m06_sessions/` 或外部数据存储，不直接提交 Git。

For each new run retain the following. Keep large bags in `build/m06_sessions/` or external data storage, outside Git.

| 材料 / Evidence | 必需内容 / Required content |
| --- | --- |
| 数据来源 / Acquisition | sim / real、运行阶段、日期、代码版本、ROS / 驱动版本 |
| bag 位置与完整性 / Location and integrity | 实际可访问路径 / 下载地址、`metadata.yaml`、所有分片、`ros2 bag info` 输出；共享时提供校验和 |
| 传感器接口 / Inputs | 话题、消息类型、frame、时间域与同步方式、QoS、外参和协方差 |
| 参数与地图 / Settings and maps | 源配置、运行时参数 dump、地图 YAML / PGM、位姿图、初始位姿与目标 |
| 实验结果 / Results | Action / 服务结果、检测 / 定位 JSON、图片、失败原因；标明使用何种坐标系与评估真值 |
| 重算说明 / Recompute | 源 bag、输入白名单、回放速率、节点启动命令、参数差异、处理帧数；新输出单独存放 |

服务与 Action 的完整交互不由普通话题 bag 自动保存，应继续保留客户端 JSON 和调用命令。真值只供独立评估。尚未运行的实车与双车实验明确写“未开展”。

Ordinary topic bags do not automatically preserve complete service/Action interactions; retain client JSON and invocation commands. Truth is for independent evaluation only. Mark unperformed hardware/dual-robot experiments as pending.
