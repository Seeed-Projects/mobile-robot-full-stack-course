<div align="center">

# 移动机器人全栈开发实战

### 基于 reComputer J501（Jetson AGX Orin）的具身智能与自主系统开源课程

用 ROS 2 接入相机与雷达，跟踪目标、建图导航，再让仿真车按指令找白沙发。

[![Status • Work in Progress](assets/showcase/course/status.svg)](#课程目录) [![Platform • reComputer J501](assets/showcase/course/platform.svg)](#核心硬件) [![JetPack • 6.2](assets/showcase/course/jetpack.svg)](docs/M01-Platform-and-Dev-Environment/1.2_System_Flashing_and_Basic_Configuration/README_zh_CN.md) [![ROS 2 • Humble](assets/showcase/course/ros.svg)](docs/M01-Platform-and-Dev-Environment/1.4_Getting_Started_with_ROS2_Humble/README_zh_CN.md) [![License • TBD](assets/showcase/course/license.svg)](#开源许可)

**中文** · [English](README.md) · [上手](#快速开始) · [路线](#课程路线) · [目录](#课程目录) · [硬件](#核心硬件) · [实验](LABS_CN.md) · [YouTube 视频合集](https://www.youtube.com/playlist?list=PLKtFIhq2blJk)

</div>

[![J501 双臂实车与课程路线，从相机、激光雷达到 SLAM、Nav2、视觉语言导航和主动视觉](assets/showcase/course/banner-zh.png)](#课程路线)

## 案例墙

| `仿真` [VLN 找沙发](docs/M07-Vision-Language-Navigation/7.3_From_Navigation_Prediction_to_Closed_Loop_Control/README_zh_CN.md) | `实拍` [SO-101 机械臂抓取](docs/M09-Robot-Arms/9.1_SO101_Pick_and_Place/README_zh_CN.md) |
| :---: | :---: |
| [![小车在住宅仿真中穿过房门，确认白色沙发后继续靠近。加速回放。](assets/showcase/01-vln-sofa.webp)](assets/showcase/originals/vln_sim_demo.gif) | [![SO-101 从围栏外夹起香蕉模型，放进车上的收纳盒。](assets/showcase/07-so101-grasp.gif)](assets/showcase/07-so101-grasp.gif) |
| `实拍` **[激光建图](docs/M06-Localization-Navigation-and-Path-Planning/6.1_Nav2_Setup_and_Configuration/README_zh_CN.md)** | `实拍` **[云台跟踪](docs/M08-PTZ-and-Active-Vision/8.1_Gimbal_Motor_Control_and_Active_Target_Tracking/README_zh_CN.md)** |
| [![实车穿过工位，左上角的激光栅格地图随车更新。](assets/showcase/03-lidar-mapping.webp)](assets/showcase/03-lidar-mapping.webp) | [![双轴云台跟随移动的香蕉，右上角显示车载画面和检测框。](assets/showcase/04-gimbal-tracking.webp)](assets/showcase/04-gimbal-tracking.webp) |
| `回放` **[双摄标定](docs/M02-Fundamentals-of-Vision-Systems/2.3_Camera_Calibration/README_zh_CN.md)** | `实拍` **[BEV 环视](docs/M02-Fundamentals-of-Vision-Systems/2.4_Multi-Camera_BEV_Stitching/README_zh_CN.md)** |
| [![同一对车头实拍图中，两版检测算法找到的共同角点从 13 个增加到 28 个。](assets/showcase/05-stereo-matches.webp)](assets/showcase/05-stereo-matches.webp) | [![有人从静止的小车旁经过。左侧 V1.3 和右侧 V1.4 处理同一组四路鱼眼画面。](assets/showcase/06-surround-view.webp)](assets/showcase/06-surround-view.webp) |
| `三维` **[双臂车装配](#小车最新进展)** | `实拍` **[视觉倒车入库](docs/M10-Integrated-Projects/10.2_Vision_Based_Parking/README_zh_CN.md)** |
| [![从 J501 主控拆解到车架、电池、传感器和两台选配 SO-101 机械臂。](assets/showcase/02-j501-assembly.webp)](assets/showcase/originals/outlook.gif) | [![左侧为现场监护下的实车倒车，右侧为另一次实验的环视回放。](assets/showcase/08-visual-parking.gif)](assets/showcase/08-visual-parking.gif) |

## 项目概览

这门课带你用 **reComputer J501 和 ROS 2** 搭一台移动机器人。你会先接好相机和激光雷达，学着识别画面里的物体，再让小车边走边画出房间的地图。

有了地图，你可以在仿真里选一个目的地，看小车怎么绕开障碍物、开到指定位置。你还可以试试不在地图上标出终点，只告诉小车“去找冰箱”，让它根据沿途拍到的画面自己选路。

在 [M9](docs/M09-Robot-Arms/README_zh_CN.md) 里，你会用 SO-101 机械臂夹起一根香蕉模型，放进收纳盒。把香蕉往远处挪一点，夹爪就够不着了。[M10](docs/M10-Integrated-Projects/README_zh_CN.md) 的第一个实验让小车先开到合适的位置，再伸臂抓取。第二个实验用环视相机帮小车倒车入库。

## 快速开始

课程分为 **10 个模块**。不用等整车装好就能开始。

- **还没有小车**　打开[一次导航实验的记录](docs/M07-Vision-Language-Navigation/code/evidence/README_zh_CN.md)。模型先后给出了五条路线，控制器只接受了前四条。对照当时的相机画面和检查结果，看看第五条为什么没被采用。

- **想在电脑上跑一遍导航**　跟着 [6.1 导航仿真](docs/M06-Localization-Navigation-and-Path-Planning/6.1_Nav2_Setup_and_Configuration/README_zh_CN.md)，在 Ubuntu 22.04 上用 ROS 2 Humble 和 Gazebo Fortress 给房间画张地图。保存地图，重启仿真，再看小车能不能找到自己在图上的位置。

- **刚拿到 J501**　先[装好 JetPack](docs/M01-Platform-and-Dev-Environment/1.2_System_Flashing_and_Basic_Configuration/README_zh_CN.md)，再[运行第一个 ROS 2 节点](docs/M01-Platform-and-Dev-Environment/1.4_Getting_Started_with_ROS2_Humble/README_zh_CN.md)。如果已经装好了底盘，先按 [SDK 指南](hardware/robot_drivers/README.md)核对接线和 CAN 接口，再试着[读取电机状态](hardware/robot_drivers/examples/read_status.py)，这一步不用让车轮转起来。

- **想让小车按指令找东西**　先看 [LightNav 怎么根据画面和指令选路](docs/M07-Vision-Language-Navigation/7.2_Semantic_Grounding_and_Learned_VLN/README_zh_CN.md)。按[实验手册](docs/M07-Vision-Language-Navigation/7.3_From_Navigation_Prediction_to_Closed_Loop_Control/LAB_GUIDE_zh_CN.md)准备好模型权重和仿真场景，就可以在 [7.3 语言导航仿真](docs/M07-Vision-Language-Navigation/7.3_From_Navigation_Prediction_to_Closed_Loop_Control/README_zh_CN.md)里试试“去找冰箱”了。

## 课程特色

| 方向 | 动手做什么 |
| --- | --- |
| **传感器接入** | 在四路鱼眼画面里读同一只钟，检查相机是否同步。 |
| **边缘推理** | 在 Jetson 上用 TensorRT 部署 YOLO，比较检测框和跟踪编号。 |
| **建图与定位** | 走完一圈回到原点，观察回环优化怎样修正地图。 |
| **自主导航** | 在规划路径上放一个地图里没有的锥桶，对比 DWB 和 MPPI 的反应。 |
| **语言指令** | 跟着 LightNav 的一次预测，看图像和指令如何变成下一段轨迹。 |
| **实机控制** | 把检测框偏离画面中心的距离换算成云台转角，让目标回到画面中央。 |

## 课程路线

[![M1 到 M10 的学习路线。M9 学习机械臂抓取，M10 练习移动抓取和倒车入库。](assets/showcase/course/roadmap-zh.png)](assets/showcase/course/roadmap-zh.png)

第一次接触移动机器人，建议从 M1 开始，顺着图里的实线箭头学。

**学完 M4，就能直接做 M7 的“找冰箱”仿真实验。** M6 讲小车怎么认路、怎么避开障碍物，可以先学，也可以做完实验再回头看。这就是 M6 和 M7 之间那条虚线的意思。

## 课程目录

**33 节课提供中英双语入口。** 点击课号直接阅读讲义。1.3 会引导你到 Jetson 基础课程安装常用工具。

| 课程模块 | 实验目标与讲义 | 进度 |
| --- | --- | --- |
| **[M1 平台与环境](docs/M01-Platform-and-Dev-Environment/1.1_Hardware_Platform_Overview/README_zh_CN.md)** | 配置 JetPack，运行第一个 ROS 2 节点。 [1.1 硬件平台](docs/M01-Platform-and-Dev-Environment/1.1_Hardware_Platform_Overview/README_zh_CN.md) · [1.2 系统烧录](docs/M01-Platform-and-Dev-Environment/1.2_System_Flashing_and_Basic_Configuration/README_zh_CN.md) · [1.3 基础工具](docs/M01-Platform-and-Dev-Environment/1.3_Installation_of_Common_Tools/README_zh_CN.md) · [1.4 ROS 2 节点](docs/M01-Platform-and-Dev-Environment/1.4_Getting_Started_with_ROS2_Humble/README_zh_CN.md) | 可学 |
| **[M2 相机与标定](docs/M02-Fundamentals-of-Vision-Systems/README.md)** | 同步四路相机，拼接鸟瞰图。 [2.1 GMSL2](docs/M02-Fundamentals-of-Vision-Systems/2.1_GMSL2_Automotive-Grade_Multi-Camera_Integration/README_zh_CN.md) · [2.2 深度相机](docs/M02-Fundamentals-of-Vision-Systems/2.2_Depth_Cameras_and_3D_Visual_Perception/README_zh_CN.md) · [2.3 相机标定](docs/M02-Fundamentals-of-Vision-Systems/2.3_Camera_Calibration/README_zh_CN.md) · [2.4 BEV 环视](docs/M02-Fundamentals-of-Vision-Systems/2.4_Multi-Camera_BEV_Stitching/README_zh_CN.md) | 可学 |
| **[M3 传感器融合](docs/M03-LiDAR-and-Multi-Sensor-Fusion/README.md)** | 融合雷达、IMU 与轮速数据。 [3.1 点云预处理](docs/M03-LiDAR-and-Multi-Sensor-Fusion/3.1_LiDAR_Integration_and_Point_Cloud_Preprocessing/README_zh_CN.md) · [3.2 IMU 与 CAN-FD](docs/M03-LiDAR-and-Multi-Sensor-Fusion/3.2_IMU_GNSS_and_CAN-FD_Integration/README_zh_CN.md) · [3.3 时空对齐](docs/M03-LiDAR-and-Multi-Sensor-Fusion/3.3_Multi-Sensor_Time_Synchronization_and_Spatial_Alignment/README_zh_CN.md) · [3.4 EKF](docs/M03-LiDAR-and-Multi-Sensor-Fusion/3.4_EKF_and_State_Estimation/README_zh_CN.md) | 可学 |
| **[M4 AI 视觉](docs/M04-AI-Vision-And-Edge-Acceleration/README.md)** | 部署目标检测、跟踪与分割模型。 [4.1 YOLO 与 TensorRT](docs/M04-AI-Vision-And-Edge-Acceleration/4.1_YOLO_Object_Detection_and_TensorRT_Deployment/README_zh_CN.md) · [4.2 多目标跟踪](docs/M04-AI-Vision-And-Edge-Acceleration/4.2_Multi-Object_Tracking/README_zh_CN.md) · [4.3 语义分割](docs/M04-AI-Vision-And-Edge-Acceleration/4.3_Semantic_Segmentation_and_Drivable_Area_Analysis/README_zh_CN.md) · [4.4 Isaac ROS 位姿](docs/M04-AI-Vision-And-Edge-Acceleration/4.4_Isaac_ROS_FoundationPose_and_Acceleration/README_zh_CN.md) · [4.5 原生 6D 位姿](docs/M04-AI-Vision-And-Edge-Acceleration/4.5_Native_FoundationPose_6D_Pose/README_zh_CN.md) | 可学 |
| **[M5 三维重建与 SLAM](docs/M05-3D-Reconstruction-and-SLAM/README.md)** | 用回环修正轨迹，构建三维地图。 [5.1 运动估计](docs/M05-3D-Reconstruction-and-SLAM/5.1_Motion_Estimation_VO_VIO_LIO/README_zh_CN.md) · [5.2 回环优化](docs/M05-3D-Reconstruction-and-SLAM/5.2_Complete_SLAM_Loop_Closure_and_Optimization/README_zh_CN.md) · [5.3 几何地图](docs/M05-3D-Reconstruction-and-SLAM/5.3_3D_Geometric_Mapping_Point_Cloud_to_Dense_Reconstruction/README_zh_CN.md) · [5.4 语义地图](docs/M05-3D-Reconstruction-and-SLAM/5.4_Semantic_Mapping_From_Geometry_to_Scene_Understanding/README_zh_CN.md) · [5.5 重定位](docs/M05-3D-Reconstruction-and-SLAM/5.5_Map_Management_Relocalization_and_Navigation_Interface/README_zh_CN.md) | 可学 |
| **[M6 自主导航](docs/M06-Localization-Navigation-and-Path-Planning/README_zh_CN.md)** | 用 Nav2 建图、定位和绕障。 [6.1 Nav2 配置](docs/M06-Localization-Navigation-and-Path-Planning/6.1_Nav2_Setup_and_Configuration/README_zh_CN.md) · [6.2 路径规划](docs/M06-Localization-Navigation-and-Path-Planning/6.2_Global_and_Local_Path_Planning/README_zh_CN.md) · [6.3 动态避障](docs/M06-Localization-Navigation-and-Path-Planning/6.3_Dynamic_Obstacle_Avoidance_and_Pedestrian_Prediction/README_zh_CN.md) · [6.4 多机编队](docs/M06-Localization-Navigation-and-Path-Planning/6.4_Multi-Robot_Collaboration_and_Formation_Navigation/README_zh_CN.md) | 可学 |
| **[M7 视觉语言导航 VLN](docs/M07-Vision-Language-Navigation/README_zh_CN.md)** | 在 MuJoCo 中运行 LightNav 闭环控制。 [7.1 VLN 基础](docs/M07-Vision-Language-Navigation/7.1_VLN_Fundamentals/README_zh_CN.md) · [7.2 LightNav 原理](docs/M07-Vision-Language-Navigation/7.2_Semantic_Grounding_and_Learned_VLN/README_zh_CN.md) · [7.3 闭环控制](docs/M07-Vision-Language-Navigation/7.3_From_Navigation_Prediction_to_Closed_Loop_Control/README_zh_CN.md) | 可学 |
| **[M8 主动视觉](docs/M08-PTZ-and-Active-Vision/README_zh_CN.md)** | 用检测框误差控制双轴云台。 [8.1 云台目标跟踪](docs/M08-PTZ-and-Active-Vision/8.1_Gimbal_Motor_Control_and_Active_Target_Tracking/README_zh_CN.md) · 8.2 云台与底盘协同（编写中） | M8.1 |
| **[M9 机械臂操作](docs/M09-Robot-Arms/README_zh_CN.md)** | 用深度图确定抓取点，检查夹爪能否够到目标。 [9.1 SO-101 抓取与放置](docs/M09-Robot-Arms/9.1_SO101_Pick_and_Place/README_zh_CN.md) | 9.1 可学 |
| **[M10 综合项目](docs/M10-Integrated-Projects/README_zh_CN.md)** | [10.1 移动底盘与机械臂协同抓取](docs/M10-Integrated-Projects/10.1_Mobile_Manipulation/README_zh_CN.md) · [10.2 基于环视视觉的倒车入库](docs/M10-Integrated-Projects/10.2_Vision_Based_Parking/README_zh_CN.md) | 可学 |

## 核心硬件

先按要做的实验选硬件。M6 导航仿真无需实车，8.1 云台跟踪无需移动底盘，底盘装配无需机械臂。

| 类别 | 课程配置 |
| --- | --- |
| 计算平台 | reComputer Robotics J5012，Jetson AGX Orin，JetPack 6.2，ROS 2 Humble |
| 视觉 | 从一台相机开始。按实验选用 CSI、GMSL2 或 RGB-D 相机。 |
| 定位 | 激光雷达、IMU 和轮速计，户外定位可加 GNSS。 |
| 执行机构 | DM-H65 差速底盘、双轴云台。双臂车额外安装两台 SO-101。 |
| 通信 | 传感器按需接入 CAN-FD、UART 或以太网。底盘驱动使用经典 CAN。 |
| 供电 | 底盘电池和各设备对应的供电模块。具体电压按设备规格核对。 |

### 底盘 BOM

以下价格均为源文档提供的参考价格，不包含运输费用、税费、进口关税，也未考虑商品价格波动。

#### 机械与电气部件

| 部件名称 | 型号 / 规格 | 数量 | 参考单价 | 参考总价 | 购买链接 |
| --- | --- | ---: | ---: | ---: | --- |
| 轮毂电机（含驱动器） | DM-H65 | 2 | USD 102.00 | USD 204.00 | [淘宝](https://item.taobao.com/item.htm?id=1002963236796) |
| 万向轮 | 2 英寸 | 4 | USD 1.25 | USD 5.00 | [淘宝](https://item.taobao.com/item.htm?id=983591596145) |
| 直线光轴导轨 | 10 × 100 mm | 4 | USD 1.65 | USD 6.60 | [天猫](https://detail.tmall.com/item.htm?id=1059125228704&skuId=6265384679529) |
| SCS 箱式直线滑块 | 10 mm | 4 | USD 1.20 | USD 4.80 | [天猫](https://detail.tmall.com/item.htm?id=768281961318&skuId=5270283392468) |
| 压缩弹簧 | 1 × 12 × 90 mm | 4 | USD 0.80 | USD 3.20 | [天猫](https://detail.tmall.com/item.htm?id=681532707350&skuId=5054730067587) |
| 锂电池 | 48 V, 20 Ah | 1 | USD 45.00 | USD 45.00 | [淘宝](https://item.taobao.com/item.htm?id=742408712433) |
| 螺丝螺母套装 | M5 × 8 | 50 | -- | CNY 3.69 | [天猫](https://detail.tmall.com/item.htm?id=733911022247) |
| 螺丝螺母套装 | M5 × 16 | 20 | -- | CNY 3.42 | [天猫](https://detail.tmall.com/item.htm?id=670156781468) |

**参考小计：269.60 美元 + 7.11 元人民币**

#### 铝型材与连接件

源文档仅提供以下部件的参考总价，未提供单件价格。

| 部件名称 | 长度 | 数量 | 参考总价 | 购买链接 |
| --- | ---: | ---: | ---: | --- |
| 欧标 20 系列银色阳极氧化铝型材 | 450 mm | 8 | CNY 50.00 | [淘宝](https://item.taobao.com/item.htm?id=758268175413) |
| 欧标 20 系列银色阳极氧化铝型材 | 490 mm | 4 | CNY 27.00 | [淘宝](https://item.taobao.com/item.htm?id=758268175413) |
| 欧标 20 系列银色阳极氧化铝型材 | 116 mm | 8 | CNY 13.00 | [淘宝](https://item.taobao.com/item.htm?id=758268175413) |
| 欧标 20 系列角码 | 未注明 | 50 | CNY 35.00 | [淘宝](https://item.taobao.com/item.htm?id=758268175413) |

**参考小计：125.00 元人民币**


> 注意：以上费用仅供参考，实际采购成本以购买时的商品价格、运输费用及相关税费为准。

#### 底盘结构

![底盘 CAD 三视图。左上为正视图，左下为侧视图，右侧为俯视图。](assets/showcase/hardware/chassis-cad.jpg)

车架用 20 系列铝型材和角码搭成。左右各一台 DM-H65 轮毂电机，靠两侧车轮的转速差来转弯。四个万向轮支撑车身，48 V 电池给底盘供电。

### 小车最新进展

| 双臂小车 · 仿真模型 | 侧视图 |
| :---: | :---: |
| ![装有相机、雷达及两台 SO-101 的 VLN 仿真整车](assets/showcase/hardware/vln-assembly.png) | ![两台 SO-101 收拢时的底盘和车顶布局](assets/showcase/hardware/vln-side.png) |

**实车**　小车装有两台 SO-101 机械臂。抓取时，底盘先靠近目标，再由一只机械臂把物体放进车上的收纳盒。倒车时，四路鱼眼相机拼出的俯视图能帮助小车对准车位。[查看两项实车实验](docs/M10-Integrated-Projects/README_zh_CN.md)

### DM-H65 底盘 Python SDK

Python SDK 通过 SocketCAN 控制差速底盘，提供命令行诊断、WebUI 和 ROS 2 速度桥接。先核对示例中的 CAN 通道与实车配置。WebUI 和 ROS 2 速度控制互斥。

[安装与诊断](hardware/robot_drivers/README.md) · [只读状态示例](hardware/robot_drivers/examples/read_status.py) · [Python API](hardware/robot_drivers/docs/PYTHON_API.md) · [ROS 2 接入](hardware/robot_drivers/docs/ROS2.md)

## 仓库结构

- `docs/`  —  M01 至 M10 的讲义与实验记录
- [`projects/`](projects/)  —  机械臂抓取和视觉倒车的源码与离线样例
- `hardware/bom/`  —  物料与参考价格
- `hardware/cad/`  —  机械设计与 Onshape 装配图
- `hardware/robot_drivers/`  —  底盘 SDK、WebUI 与示例
- `assets/`  —  课程配图、案例动图与路线图
- `README.md` · `README_CN.md`  —  中英文课程首页
- `LABS.md` · `LABS_CN.md`  —  18 个实验的独立索引
- `CONTRIBUTING.md` · `LICENSE`  —  参与方式与许可说明

## 适合人群与前置知识

适合第一次接触 ROS 2 的同学、想把视觉模型部署到机器人上的工程师，以及做移动机器人、巡检车或服务机器人的开发者和高校实验室。建议熟悉 Linux 命令行、Python、Git 和基础线性代数。Jetson、Docker 和 ROS 2 可以随课程学习。

## 安全须知

> 实车上电前核对供电、接线和急停，清空车轮与机械臂的活动范围。新策略先在仿真里验证，再限速、有人看护地测试。不要在人群中试跑未经验证的策略。

## 参与贡献

复现实验时遇到问题，请附上课号、硬件型号、软件版本、复现步骤和日志。修订讲义时请同步更新中英文页面。提交前阅读[贡献指南](CONTRIBUTING.md)。

## 社区交流

欢迎分享你的地图、运行记录和改装方案。 [Discord](https://discord.gg/9PQnDAHmkK) · [Facebook](https://www.facebook.com/groups/rebotarm)

## 开源许可

**许可条款尚未确定。** 使用或分发代码、讲义、数据和硬件设计前，请分别核对[仓库许可说明](LICENSE)、子目录条款及[素材来源](assets/showcase/credits/NOTES.txt)。

## 致谢

感谢 ROS 2、Nav2、Gazebo、NVIDIA Jetson、Isaac ROS、OpenCV、PyTorch、Open3D、ORB-SLAM3、FAST-LIO、MuJoCo 和 LightNav 社区，以及提供实车记录、复现实验和修订双语讲义的贡献者。

[回到顶部 ↑](#移动机器人全栈开发实战) · [案例墙](#案例墙) · [课程目录](#课程目录) · [实验索引](LABS_CN.md)
