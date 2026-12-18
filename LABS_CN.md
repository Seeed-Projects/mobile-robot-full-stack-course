# 移动机器人实验索引

[← 回到案例墙](README_CN.md#案例墙) · **中文** · [English](LABS.md)

[视觉系统](#视觉系统) · [AI 感知](#ai-感知) · [建图与定位](#建图与定位) · [路径规划](#路径规划) · [视觉语言导航](#视觉语言导航) · [底盘控制](#底盘控制)

点标题进入课程，点动图查看细节。

## 视觉系统

| [M2.1 · 四路同步](docs/M02-Fundamentals-of-Vision-Systems/2.1_GMSL2_Automotive-Grade_Multi-Camera_Integration/README_zh_CN.md) | [M2.3 · 畸变校正](docs/M02-Fundamentals-of-Vision-Systems/2.3_Camera_Calibration/README_zh_CN.md) |
| :---: | :---: |
| [![四路同步](assets/showcase/labs/02-array.webp)](assets/showcase/labs/02-array.webp) | [![畸变校正](assets/showcase/labs/03-undistort.webp)](assets/showcase/labs/03-undistort.webp) |
| `实拍` 比较四个画面中同一只时钟的读数。 | `回放` 看棋盘格边缘的弯线如何被拉直。 |

| [M2.3 · 双目校正](docs/M02-Fundamentals-of-Vision-Systems/2.3_Camera_Calibration/README_zh_CN.md) | [M2.2 · 深度投影](docs/M02-Fundamentals-of-Vision-Systems/2.2_Depth_Cameras_and_3D_Visual_Perception/README_zh_CN.md) |
| :---: | :---: |
| [![双目校正](assets/showcase/labs/04-stereo.webp)](assets/showcase/labs/04-stereo.webp) | [![深度投影](assets/showcase/labs/05-depth.webp)](assets/showcase/labs/05-depth.webp) |
| `原理动画` 左右图像的对应点逐渐落到同一行。 | `原理动画` 用合成房间演示如何把像素投回三维空间。 |

## AI 感知

| [M4.2 · 多目标跟踪](docs/M04-AI-Vision-And-Edge-Acceleration/4.2_Multi-Object_Tracking/README_zh_CN.md) | [M4.4 · 6D 位姿](docs/M04-AI-Vision-And-Edge-Acceleration/4.4_Isaac_ROS_FoundationPose_and_Acceleration/README_zh_CN.md) |
| :---: | :---: |
| [![多目标跟踪](assets/showcase/labs/07-tracking.webp)](assets/showcase/labs/07-tracking.webp) | [![6D 位姿](assets/showcase/labs/08-pose.webp)](assets/showcase/labs/08-pose.webp) |
| `算法示例` 两个人交错走过，观察追踪编号是否保持一致。 | `回放` 旋转 RViz 视角，检查单帧数据中的三维框朝向。 |

**[M4.3 · 道路语义分割](docs/M04-AI-Vision-And-Edge-Acceleration/4.3_Semantic_Segmentation_and_Drivable_Area_Analysis/README_zh_CN.md)**

[![道路语义分割](assets/showcase/labs/09-segment.webp)](assets/showcase/labs/09-segment.webp)

`回放` 绿色掩码标出模型预测的道路区域，通行前还需检查障碍物。

## 建图与定位

| [M3.1 · 激光扫描](docs/M03-LiDAR-and-Multi-Sensor-Fusion/3.1_LiDAR_Integration_and_Point_Cloud_Preprocessing/README_zh_CN.md) | [M3.4 · 定位漂移](docs/M03-LiDAR-and-Multi-Sensor-Fusion/3.4_EKF_and_State_Estimation/README_zh_CN.md) |
| :---: | :---: |
| [![激光扫描](assets/showcase/labs/11-lidar.webp)](assets/showcase/labs/11-lidar.webp) | [![定位漂移](assets/showcase/labs/12-localization.webp)](assets/showcase/labs/12-localization.webp) |
| `原理动画` 每条射线停在与房间几何体相交的第一个点。 | `仿真` 用仿真真值对照 EKF 和 SLAM 的位置估计。 |

| [M6.1 · 建图轨迹](docs/M06-Localization-Navigation-and-Path-Planning/6.1_Nav2_Setup_and_Configuration/README_zh_CN.md) | [M5.4 · 语义点云](docs/M05-3D-Reconstruction-and-SLAM/5.4_Semantic_Mapping_From_Geometry_to_Scene_Understanding/README_zh_CN.md) |
| :---: | :---: |
| [![建图轨迹](assets/showcase/labs/13-survey.webp)](assets/showcase/labs/13-survey.webp) | [![语义点云](assets/showcase/labs/14-semantics.webp)](assets/showcase/labs/14-semantics.webp) |
| `仿真` 把 571 个位姿按时间顺序画到最终地图上。 | `原理动画` 在合成点云中按物体类别着色。 |

## 路径规划

**[M6.2 · 三种全局规划器](docs/M06-Localization-Navigation-and-Path-Planning/6.2_Global_and_Local_Path_Planning/README_zh_CN.md)**

[![三种全局规划器](assets/showcase/labs/15-search.webp)](assets/showcase/labs/15-search.webp)

`算法示例` 每帧展开相同数量的节点。比较搜索范围和路径长度，播放时长不代表计算耗时。

| [M6.3 · 锥桶绕障](docs/M06-Localization-Navigation-and-Path-Planning/6.3_Dynamic_Obstacle_Avoidance_and_Pedestrian_Prediction/README_zh_CN.md) | [M6.2 · 路线对照](docs/M06-Localization-Navigation-and-Path-Planning/6.2_Global_and_Local_Path_Planning/README_zh_CN.md) |
| :---: | :---: |
| [![锥桶绕障](assets/showcase/labs/16-detour.webp)](assets/showcase/labs/16-detour.webp) | [![路线对照](assets/showcase/labs/17-stuck.webp)](assets/showcase/labs/17-stuck.webp) |
| `仿真` 同一障碍下，这次 MPPI 绕行到达，DWB 中途停滞。 | `仿真` 白色虚线是初始路线，橙点标出检测到的锥桶。 |

## 视觉语言导航

| [M7.2 · 记忆选帧](docs/M07-Vision-Language-Navigation/7.2_Semantic_Grounding_and_Learned_VLN/README_zh_CN.md) | [M7.2 · 位置编码](docs/M07-Vision-Language-Navigation/7.2_Semantic_Grounding_and_Learned_VLN/README_zh_CN.md) |
| :---: | :---: |
| [![记忆选帧](assets/showcase/labs/18-memory.webp)](assets/showcase/labs/18-memory.webp) | [![位置编码](assets/showcase/labs/19-pointing.webp)](assets/showcase/labs/19-pointing.webp) |
| `原理动画` 同时保留近期的局部细节和更早的房间布局。 | `原理动画` 将图像上的目标点映射到网格。 |

**[M7.2 · 合成局部轨迹](docs/M07-Vision-Language-Navigation/7.2_Semantic_Grounding_and_Learned_VLN/README_zh_CN.md)**

[![合成局部轨迹](assets/showcase/labs/20-trajectory.webp)](assets/showcase/labs/20-trajectory.webp)

`原理动画` 每次转弯都改变下一步的前进方向。

## 底盘控制

**[手柄驾驶](hardware/robot_drivers/README.md)**

[![操作员用手柄控制小车转向](assets/showcase/07-teleoperation.webp)](assets/showcase/07-teleoperation.webp)

`实拍` 观察左右驱动轮的转速变化，以及小车转弯时车头的朝向。

[回到索引顶部](#移动机器人实验索引) · [回到案例墙](README_CN.md#案例墙)
