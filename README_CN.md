<div align="center">

# 移动机器人全栈开发实战

### 基于 reComputer J501（Jetson AGX Orin）的具身智能与自主系统开源课程

从传感器接入、AI 感知、SLAM、自主导航，到语义理解、主动视觉和机械臂抓取，构建完整的移动机器人开发闭环。

[![Status](https://img.shields.io/badge/Status-Work%20in%20Progress-orange)](#项目简介)
[![Platform](https://img.shields.io/badge/Platform-reComputer%20J501-76B900)](#核心硬件)
[![JetPack](https://img.shields.io/badge/JetPack-6.2-76B900)](#核心硬件)
[![ROS](https://img.shields.io/badge/ROS%202-Humble-22314E)](#核心硬件)
[![License](https://img.shields.io/badge/License-TBD-lightgrey)](#开源许可)

</div>

---

![image](./assets/images/readme_cn.png)

## 项目简介

本项目是一套面向机器人开发者、AI 工程师和高校学生的开源实战课程，以 **Seeed Studio reComputer J501（Jetson AGX Orin 32GB/64GB）** 为核心计算平台，覆盖：

```text
感知 → 认知 → 决策 → 执行 → 部署
```

课程强调真实机器人上的系统集成，而不是单独讲解某一个算法。内容将逐步开放，如果您对此项目感兴趣，欢迎 Star 与共创。

---

## 课程特点

- **完整技术栈**：覆盖 Jetson、ROS 2、视觉、雷达、SLAM、Nav2、VLN、机械臂和部署优化。
- **严格递进**：从传感器和坐标系基础开始，逐步进入导航、语义理解和抓取。
- **真实硬件实战**：以 J501、相机、雷达、底盘、云台和机械臂为主要验证平台。
- **每章可验证**：每个模块都提供代码、配置、实验步骤、预期结果和常见问题。
- **面向工程应用**：课程最后加入 TensorRT、DeepStream、Isaac ROS、系统监控和 OTA。

---

## 课程路线

```mermaid
flowchart LR
    M1[M1 平台与环境]
    M2[M2 视觉系统]
    M3[M3 多传感器融合]
    M4[M4 AI 感知]
    M5[M5 SLAM 与重建]
    M6[M6 自主导航]
    M7[M7 视觉语言导航与学习式决策]
    M8[M8 主动视觉]
    M9[M9 机械臂操作]
    M10[M10 综合项目]
    M11[M11 工程化部署]

    M1 --> M2
    M1 --> M3
    M2 --> M4
    M2 --> M5
    M3 --> M5
    M5 --> M6
    M4 --> M7
    M6 -. 可选导航背景 .-> M7
    M4 --> M8
    M6 --> M8
    M4 --> M9
    M7 --> M10
    M8 --> M10
    M9 --> M10
    M10 --> M11
```

---

## 课程目录

课程共规划 **11 个模块，约 43 课时**。从 **2026 年 7 月 22 日**开始，按每两周完成一个模块的节奏推进；如无重大调整，全部模块计划于 **2026 年 12 月 22 日**前完成。

| 模块 | 主题 | 主要内容 | 进度 |
|---|---|---|---|
| M1 | 平台入门与开发环境 | J501、JetPack、Docker、ROS 2 | ✅ Completed |
| M2 | 视觉系统基础 | CSI、GMSL2、RGB-D、标定、BEV | ✅ Completed |
| M3 | [雷达与多传感器融合](docs/M03-LiDAR-and-Multi-Sensor-Fusion/README.md) | LiDAR、IMU、GNSS、CAN-FD、PTP、EKF | ✅ Completed |
| M4 | AI 视觉与边缘加速 | YOLO、跟踪、分割、6D 位姿、Isaac ROS | ✅ Completed |
| M5 | 三维重建与 SLAM | ORB-SLAM3、Fast-LIO、R3LIVE、3DGS、语义地图 | ✅ Completed |
| M6 | [决策层：定位导航与路径规划](docs/M06-Localization-Navigation-and-Path-Planning/README_zh_CN.md) | 激光建图、保存地图、AMCL 重定位、全局 / 局部规划、点云障碍检测 | ✅ Completed |
| M7 | [视觉语言导航](docs/M07-Vision-Language-Navigation/README_zh_CN.md) · [代码](docs/M07-Vision-Language-Navigation/code/README_zh_CN.md) | VLN基础、LightNav原理、Jetson底盘仿真与冰箱导航Demo | ✅ Completed |
| M8 | 云台与主动视觉 | 云台控制、目标跟踪、底盘协同 | ⏳ 计划中 |
| M9 | 机械臂与操作 | MoveIt 2、Pinocchio、手眼标定、GraspNet | ⏳ 计划中 |
| M10 | 综合项目 | 巡检、BEV+3DGS、VLN、语义抓取 | ⏳ 计划中 |
| M11 | 部署优化与工程化 | ONNX、TensorRT、DeepStream、监控、OTA | ⏳ 计划中 |

> 进度状态将在每个模块发布后更新为 `✅ 已完成`，并补充对应文档、代码、配置、测试结果和演示视频。

---

## 核心硬件

| 类别 | 推荐配置 |
|---|---|
| 主控 | [reComputer Robotics J5012](https://www.seeedstudio.com/reComputer-Robotics-J5012-with-GMSL-extension-board-p-6682.html) |
| 视觉 | CSI / GMSL2 / RGB-D 相机 |
| 定位 | 激光雷达、IMU、GNSS |
| 执行 | 移动底盘、二轴云台、reBot 或兼容机械臂 |
| 总线 | CAN-FD、UART、以太网 |
| 供电 | 机器人移动供电系统 |

无需一次购买全部硬件。前期模块可以仅使用 J501 和单路相机，导航和机械臂相关硬件可在后续逐步增加。

![image](./assets/images/amr_structural_frame.jpg)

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

### DM-H65 底盘 Python SDK

课程仓库已经集成可直接安装的 [DM-H65 两轮底盘 Python SDK](hardware/robot_drivers/README.md)，包含 SocketCAN 通信、左右轮差速控制、命令行诊断、Jetson 开机服务和远程调试 WebUI。该集成仅包含 Python 版本，不包含 C++ 实现。

---

## 仓库结构

```text
mobile-robot-full-stack-course/
├── hardware/             # 硬件相关文件
├── docs/                 # 课程文档
├── projects/             # 综合项目
├── hardware/             # 移动底盘 Python 驱动与 WebUI
├── assets/               # 图片和视频
├── README.md
├── README_CN.md
├── CONTRIBUTING.md
└── LICENSE
```

---


## 适合人群与前置基础

适合以下学习者：

- ROS 2 和机器人开发初学者；
- AI、计算机视觉和边缘计算工程师；
- AMR、AGV、巡检机器人和服务机器人开发者；
- 高校学生、教师和实验室团队。

建议具备 Linux、Python、Git 和基础线性代数知识。ROS 2、Docker 和 Jetson 基础将在课程中介绍。

---

## 开源许可

本项目将以完全开源的方式发布，课程自主开发的内容均会公开，包括：

- 课程文档与实验说明；
- ROS 2 源代码与配置文件；
- Dockerfile、安装脚本和部署工具；
- 模型转换、测试与性能评估脚本；
- 综合项目代码与系统集成方案；
- 可公开分发的示例数据、图片和演示资源。

具体许可证将在仓库根目录的 LICENSE 以及各子目录的许可说明中明确。代码、文档、数据和硬件设计文件可以根据内容类型采用不同的开源许可证。

---

## 安全说明

机器人系统涉及电池、电机、机械臂和高速运动部件。运行真实硬件前，请确保：

- 配置急停；
- 限制底盘和机械臂速度；
- 检查供电与接线；
- 清空运动范围；
- 先完成仿真或低速验证；
- 不在人员密集环境中运行未经验证的策略。

---

## 致谢

本课程将使用或参考 ROS 2、NVIDIA Jetson、Isaac ROS、Nav2、MoveIt 2、OpenCV、PyTorch、Open3D、ORB-SLAM3、Fast-LIO、LIO-SAM、3D Gaussian Splatting、GraspNet 和 LeRobot 等开源项目。

---

<div align="center">

**从“看见”到“理解”，从“自主移动”到“自主操作”。**

欢迎 Star、Watch、Fork 和参与共建。

</div>
