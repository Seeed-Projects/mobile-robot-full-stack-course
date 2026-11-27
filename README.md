<div align="center">

# Mobile Robot Full-Stack Development in Practice

### An open-source embodied intelligence and autonomous systems course based on reComputer J501 (Jetson AGX Orin)

Build a complete mobile robotics development loop from sensor integration, AI perception, SLAM, and autonomous navigation to semantic understanding, active vision, and robotic grasping.

[![Status](https://img.shields.io/badge/Status-Work%20in%20Progress-orange)](#project-status)
[![Platform](https://img.shields.io/badge/Platform-reComputer%20J501-76B900)](#hardware-and-software)
[![JetPack](https://img.shields.io/badge/JetPack-6.2-76B900)](#hardware-and-software)
[![ROS](https://img.shields.io/badge/ROS%202-Humble-22314E)](#hardware-and-software)
[![License](https://img.shields.io/badge/License-TBD-lightgrey)](#open-source-license)

</div>

---

![image](./assets/images/readme_en.png)

## Project Overview

This project is an open-source hands-on course for robotics developers, AI engineers, and university students. It uses **Seeed Studio reComputer J501 (Jetson AGX Orin 32GB/64GB)** as the core compute platform and covers:

```text
Perception -> Cognition -> Decision -> Actuation -> Deployment
```

The course emphasizes system integration on real robots rather than explaining only a single algorithm in isolation. The content will be opened progressively. If you are interested in this project, Star it and contribute with us.

---

## Course Highlights

- **Complete technology stack**: covers Jetson, ROS 2, vision, LiDAR, SLAM, Nav2, VLN, robotic arms, and deployment optimization.
- **Strict progression**: starts from sensors and coordinate-system fundamentals, then moves into navigation, semantic understanding, and grasping.
- **Real hardware practice**: uses J501, cameras, LiDAR, chassis, PTZ, and robotic arms as the main validation platform.
- **Verifiable chapter outputs**: each module provides code, configuration, experiment steps, expected results, and common issues.
- **Engineering-oriented**: the course ends with TensorRT, DeepStream, Isaac ROS, system monitoring, and OTA.

---

## Course Roadmap

```mermaid
flowchart LR
    M1[M1 Platform and Environment]
    M2[M2 Vision System]
    M3[M3 Multi-Sensor Fusion]
    M4[M4 AI Perception]
    M5[M5 SLAM and Reconstruction]
    M6[M6 Autonomous Navigation]
    M7[M7 Vision-Language Navigation and Learning-Based Decision-Making]
    M8[M8 Active Vision]
    M9[M9 Robotic Arm Manipulation]
    M10[M10 Integrated Projects]
    M11[M11 Engineering Deployment]

    M1 --> M2
    M1 --> M3
    M2 --> M4
    M2 --> M5
    M3 --> M5
    M5 --> M6
    M4 --> M7
    M6 -. optional navigation background .-> M7
    M4 --> M8
    M6 --> M8
    M4 --> M9
    M7 --> M10
    M8 --> M10
    M9 --> M10
    M10 --> M11
```

---

<a id="project-status"></a>

## Course Modules

The course is planned as **11 modules, about 43 class hours** in total. Starting from **July 22, 2026**, the plan is to complete one module every two weeks. If there are no major changes, all modules are planned to be completed before **December 22, 2026**.

| Module | Theme                                                                                                                                    | Main Content                                                                                   | Status                                                               |
| ------ | ---------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------- | -------------------------------------------------------------------- |
| M1     | Platform Introduction and Development Environment                                                                                        | J501, JetPack, Docker, ROS 2                                                                   | ✅ Completed                                                          |
| M2     | Vision System Foundations                                                                                                                | CSI, GMSL2, RGB-D, calibration, BEV                                                            | ✅ Completed                                                          |
| M3     | [LiDAR and Multi-Sensor Fusion](docs/M03-LiDAR-and-Multi-Sensor-Fusion/README.md)                                                       | LiDAR, IMU, GNSS, CAN-FD, PTP, EKF                                                             | ✅ Completed                                                          |
| M4     | AI Vision and Edge Acceleration                                                                                                          | YOLO, tracking, segmentation, 6D pose, Isaac ROS                                               | ✅ Completed                                                          |
| M5     | 3D Reconstruction and SLAM                                                                                                               | ORB-SLAM3, Fast-LIO, R3LIVE, 3DGS, semantic maps                                               | ✅ Completed                                                      |
| M6     | [Decision Layer: Localization, Navigation, and Path Planning](docs/M06-Localization-Navigation-and-Path-Planning/README.md) | LiDAR mapping, map saving, AMCL relocalization, global/local planning, point-cloud obstacle detection | ✅ Completed |
| M7     | [Vision-Language Navigation](docs/M07-Vision-Language-Navigation/README.md) · [Code](docs/M07-Vision-Language-Navigation/code/README.md) | VLN fundamentals, LightNav principles, Jetson chassis simulation, refrigerator navigation demo | ✅ Completed |
| M8     | PTZ and Active Vision                                                                                                                    | PTZ control, target tracking, chassis coordination                                             | ⏳ Planned                                                            |
| M9     | Robotic Arm and Manipulation                                                                                                             | MoveIt 2, Pinocchio, hand-eye calibration, GraspNet                                            | ⏳ Planned                                                            |
| M10    | Integrated Projects                                                                                                                      | inspection, BEV+3DGS, VLN, semantic grasping                                                   | ⏳ Planned                                                            |
| M11    | Deployment Optimization and Engineering                                                                                                  | ONNX, TensorRT, DeepStream, monitoring, OTA                                                    | ⏳ Planned                                                            |

> The progress status will be updated to `✅ Completed` after each module is released, together with the corresponding documentation, code, configurations, test results, and demo videos.

---

<a id="hardware-and-software"></a>

## Core Hardware

| Category | Recommended Configuration |
|---|---|
| Main Controller | [reComputer Robotics J5012](https://www.seeedstudio.com/reComputer-Robotics-J5012-with-GMSL-extension-board-p-6682.html) |
| Vision | CSI / GMSL2 / RGB-D cameras |
| Localization | LiDAR, IMU, GNSS |
| Actuation | Mobile chassis, 2-axis PTZ, reBot or compatible robotic arm |
| Bus | CAN-FD, UART, Ethernet |
| Power | Mobile robot power supply system |

You do not need to purchase all hardware at once. Early modules can be completed with only the J501 and a single camera. Navigation- and robotic-arm-related hardware can be added gradually later.

![image](./assets/images/amr_structural_frame.jpg)

### Chassis BOM

The following prices are reference prices from the source document. They exclude shipping, taxes, import duties, and price fluctuations.

#### Mechanical and Electrical Components

| Component | Model / Specification | Quantity | Reference Unit Price | Reference Total | Purchase Link |
| --- | --- | ---: | ---: | ---: | --- |
| Hub motor (with driver) | DM-H65 | 2 | USD 102.00 | USD 204.00 | [Taobao](https://item.taobao.com/item.htm?id=1002963236796) |
| Caster wheel | 2 in | 4 | USD 1.25 | USD 5.00 | [Taobao](https://item.taobao.com/item.htm?id=983591596145) |
| Linear shaft guide rail | 10 × 100 mm | 4 | USD 1.65 | USD 6.60 | [Tmall](https://detail.tmall.com/item.htm?id=1059125228704&skuId=6265384679529) |
| SCS box-type linear bearing block | 10 mm | 4 | USD 1.20 | USD 4.80 | [Tmall](https://detail.tmall.com/item.htm?id=768281961318&skuId=5270283392468) |
| Compression spring | 1 × 12 × 90 mm | 4 | USD 0.80 | USD 3.20 | [Tmall](https://detail.tmall.com/item.htm?id=681532707350&skuId=5054730067587) |
| Lithium battery | 48 V, 20 Ah | 1 | USD 45.00 | USD 45.00 | [Taobao](https://item.taobao.com/item.htm?id=742408712433) |
| Screw and nut set | M5 × 8 | 50 | -- | CNY 3.69 | [Tmall](https://detail.tmall.com/item.htm?id=733911022247) |
| Screw and nut set | M5 × 16 | 20 | -- | CNY 3.42 | [Tmall](https://detail.tmall.com/item.htm?id=670156781468) |

**Reference subtotal: USD 269.60 + CNY 7.11**

#### Aluminum Extrusions and Connectors

The source document provides only the following reference totals, not individual unit prices.

| Component | Length | Quantity | Reference Total | Purchase Link |
| --- | ---: | ---: | ---: | --- |
| European-standard 20-series silver anodized aluminum extrusion | 450 mm | 8 | CNY 50.00 | [Taobao](https://item.taobao.com/item.htm?id=758268175413) |
| European-standard 20-series silver anodized aluminum extrusion | 490 mm | 4 | CNY 27.00 | [Taobao](https://item.taobao.com/item.htm?id=758268175413) |
| European-standard 20-series silver anodized aluminum extrusion | 116 mm | 8 | CNY 13.00 | [Taobao](https://item.taobao.com/item.htm?id=758268175413) |
| European-standard 20-series corner bracket | Not specified | 50 | CNY 35.00 | [Taobao](https://item.taobao.com/item.htm?id=758268175413) |

**Reference subtotal: CNY 125.00**

> Note: These costs are for reference only. Actual procurement costs depend on purchase-time prices, shipping, and applicable taxes.

### DM-H65 Chassis Python SDK

The repository includes an installable [DM-H65 two-wheel chassis Python SDK](hardware/robot_drivers/README.md) with SocketCAN communication, differential-drive control, CLI diagnostics, Jetson services, and a remote debugging WebUI. This integration is Python-only; no C++ implementation is included.

---

## Repository Layout

```text
mobile-robot-full-stack-course/
├── hardware/             # Hardware-related files
├── docs/                 # Course documentation
├── projects/             # Integrated projects
├── hardware/             # Mobile chassis Python drivers and WebUI
├── assets/               # Images and videos
├── README.md
├── README_CN.md
├── CONTRIBUTING.md
└── LICENSE
```

---

## Intended Audience and Prerequisites

Suitable for:

- beginners in ROS 2 and robotics development;
- AI, computer vision, and edge computing engineers;
- developers of AMR, AGV, inspection robots, and service robots;
- university students, instructors, and lab teams.

Basic knowledge of Linux, Python, Git, and linear algebra is recommended. ROS 2, Docker, and Jetson basics will be introduced in the course.

---

<a id="open-source-license"></a>

## Open-Source License

This project will be released in a fully open-source manner. All self-developed course content will be made public, including:

- course documentation and lab instructions;
- ROS 2 source code and configuration files;
- Dockerfiles, installation scripts, and deployment tools;
- model conversion, testing, and performance evaluation scripts;
- integrated project code and system integration solutions;
- publicly distributable sample data, images, and demo resources.

The specific license terms will be defined in the root `LICENSE` file and in any subdirectory-specific license notes. Code, documentation, data, and hardware design files may use different open-source licenses depending on content type.

---

## Safety Notes

Robotic systems involve batteries, motors, robotic arms, and high-speed moving parts. Before operating real hardware, make sure to:

- configure an emergency stop;
- limit chassis and robotic-arm speed;
- check power and wiring;
- clear the motion range;
- finish simulation or low-speed validation first;
- avoid running unverified policies in crowded environments.

---

## Acknowledgements

This course will use or reference open-source projects including ROS 2, NVIDIA Jetson, Isaac ROS, Nav2, MoveIt 2, OpenCV, PyTorch, Open3D, ORB-SLAM3, Fast-LIO, LIO-SAM, 3D Gaussian Splatting, GraspNet, and LeRobot.

---

<div align="center">

**From “seeing” to “understanding,” from “autonomous mobility” to “autonomous manipulation.”**

Star, Watch, Fork, and contribute.

</div>
