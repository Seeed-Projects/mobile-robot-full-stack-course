<div align="center">

# Mobile Robot Full-Stack Development in Practice

### An open-source course in embodied AI and autonomous systems with reComputer J501 (Jetson AGX Orin)

Connect a camera and LiDAR with ROS 2, track objects, map a room and navigate it. Then ask the simulated robot to find a white sofa.

[![Status • Work in Progress](assets/showcase/course/status.svg)](#course-modules) [![Platform • reComputer J501](assets/showcase/course/platform.svg)](#core-hardware) [![JetPack • 6.2](assets/showcase/course/jetpack.svg)](docs/M01-Platform-and-Dev-Environment/1.2_System_Flashing_and_Basic_Configuration/README_en_US.md) [![ROS 2 • Humble](assets/showcase/course/ros.svg)](docs/M01-Platform-and-Dev-Environment/1.4_Getting_Started_with_ROS2_Humble/README_en_US.md) [![License • TBD](assets/showcase/course/license.svg)](#open-source-license)

**English** · [中文](README_CN.md) · [Start here](#getting-started) · [Roadmap](#course-roadmap) · [Curriculum](#course-modules) · [Hardware](#core-hardware) · [Labs](LABS.md) · [YouTube playlist](https://www.youtube.com/playlist?list=PLKtFIhq2blJk)

</div>

[![The J501 dual-arm robot. Cameras, LiDAR, SLAM, Nav2, VLN and active vision.](assets/showcase/course/banner-en.png)](#course-roadmap)

## Robot Showcase

| `SIM` [VLN sofa search](docs/M07-Vision-Language-Navigation/7.3_From_Navigation_Prediction_to_Closed_Loop_Control/README_en_US.md) | `REAL` [SO-101 pick and place](docs/M09-Robot-Arms/9.1_SO101_Pick_and_Place/README_en_US.md) |
| :---: | :---: |
| [![A simulated robot crosses the doorway and approaches the white sofa. Sped up.](assets/showcase/01-vln-sofa.webp)](assets/showcase/originals/vln_sim_demo.gif) | [![One SO-101 arm lifts a toy banana over the fence and places it in the tray.](assets/showcase/07-so101-grasp.gif)](assets/showcase/07-so101-grasp.gif) |
| `REAL` **[LiDAR mapping](docs/M06-Localization-Navigation-and-Path-Planning/6.1_Nav2_Setup_and_Configuration/README_en_US.md)** | `REAL` **[Gimbal tracking](docs/M08-PTZ-and-Active-Vision/8.1_Gimbal_Motor_Control_and_Active_Target_Tracking/README_en_US.md)** |
| [![The occupancy grid updates as the robot drives between desks.](assets/showcase/03-lidar-mapping.webp)](assets/showcase/03-lidar-mapping.webp) | [![A pan-tilt camera tracks a moving banana. The inset shows the detection box.](assets/showcase/04-gimbal-tracking.webp)](assets/showcase/04-gimbal-tracking.webp) |
| `REPLAY` **[Stereo matching](docs/M02-Fundamentals-of-Vision-Systems/2.3_Camera_Calibration/README_en_US.md)** | `REAL` **[Surround view](docs/M02-Fundamentals-of-Vision-Systems/2.4_Multi-Camera_BEV_Stitching/README_en_US.md)** |
| [![Two detectors match 13 and 28 shared corners on the same pair of front camera images.](assets/showcase/05-stereo-matches.webp)](assets/showcase/05-stereo-matches.webp) | [![A person passes a parked robot. Two stitching versions use the same four camera feeds.](assets/showcase/06-surround-view.webp)](assets/showcase/06-surround-view.webp) |
| `3D` **[J501 assembly](#robot-updates)** | `REAL` **[Vision-guided reversing](docs/M10-Integrated-Projects/10.2_Vision_Based_Parking/README_en_US.md)** |
| [![The J501, chassis, battery, sensors and two optional SO-101 arms come together.](assets/showcase/02-j501-assembly.webp)](assets/showcase/originals/outlook.gif) | [![Supervised reversing next to a BEV replay from a separate run.](assets/showcase/08-visual-parking.gif)](assets/showcase/08-visual-parking.gif) |

## Project Overview

Build a mobile robot with **reComputer J501 and ROS 2**. Start by connecting a camera and a LiDAR sensor. Then teach the robot to recognize objects and map a room as it moves.

In simulation, pick a destination on the map and watch the robot navigate around obstacles to get there. Then try giving it just one instruction, “Find the refrigerator.” This time, the robot uses its camera to choose a route as it goes.

In [M9](docs/M09-Robot-Arms/README.md), an SO-101 arm picks up a toy banana and places it in a tray. What happens if you move the banana beyond the gripper’s reach? In [M10](docs/M10-Integrated-Projects/README.md), the base drives closer before the arm takes over. A second project uses surround-view cameras to reverse into a parking bay.

## Getting Started

The course has **10 modules**. You can get started before you finish building the robot.

- **No robot yet?** Open a [recorded navigation run](docs/M07-Vision-Language-Navigation/code/evidence/README.md). The model proposed five paths, but the controller accepted only the first four. Compare the camera frames and path checks to see why it rejected the fifth.

- **Try navigation on your computer.** Follow [lesson 6.1](docs/M06-Localization-Navigation-and-Path-Planning/6.1_Nav2_Setup_and_Configuration/README_en_US.md) to map a room in Gazebo Fortress using ROS 2 Humble on Ubuntu 22.04. Save the map, restart the simulation and see if the robot can find its position on the map.

- **Just got a J501?** [Install JetPack](docs/M01-Platform-and-Dev-Environment/1.2_System_Flashing_and_Basic_Configuration/README_en_US.md) and [run your first ROS 2 node](docs/M01-Platform-and-Dev-Environment/1.4_Getting_Started_with_ROS2_Humble/README_en_US.md). If the chassis is assembled, use the [SDK guide](hardware/robot_drivers/README_EN.md) to check the wiring and CAN interface. Then [read the motor status](hardware/robot_drivers/examples/read_status.py) without turning the wheels.

- **Give the robot a task in plain language.** See [how LightNav uses camera images and instructions to choose a route](docs/M07-Vision-Language-Navigation/7.2_Semantic_Grounding_and_Learned_VLN/README_en_US.md). Follow the [lab guide](docs/M07-Vision-Language-Navigation/7.3_From_Navigation_Prediction_to_Closed_Loop_Control/LAB_GUIDE.md) to set up the model weights and scene, then try “Find the refrigerator” in the [lesson 7.3 simulation](docs/M07-Vision-Language-Navigation/7.3_From_Navigation_Prediction_to_Closed_Loop_Control/README_en_US.md).

## Course Highlights

| Topic | Try it yourself |
| --- | --- |
| **Camera timing** | Read one clock in four fisheye views to check that the cameras agree. |
| **Edge AI** | Run YOLO with TensorRT on Jetson and follow each detected object by its track ID. |
| **Mapping** | Return to the starting point and see how loop closure corrects a map. |
| **Navigation** | Put an unmapped cone in the robot’s path and compare DWB with MPPI. |
| **Language** | Trace a LightNav prediction from a camera frame and an instruction to a set of waypoints. |
| **Actuation** | Turn image error into pan and tilt commands that bring a moving target back to center. |

## Course Roadmap

[![Course roadmap. M9 covers pick and place. M10 covers mobile manipulation and reverse parking.](assets/showcase/course/roadmap-en.png)](assets/showcase/course/roadmap-en.png)

If you’re new to mobile robotics, start with M1 and follow the solid arrows.

**After M4, you can go straight to the “Find the refrigerator” simulation in M7.** M6 covers navigation and obstacle avoidance. You can take it before M7 or come back to it after the experiment. That’s what the dashed arrow from M6 to M7 means.

## Course Modules

**33 lessons have English and Chinese entry points.** Open a lesson number for its guide. Lesson 1.3 points to the Jetson introductory course for tool installation.

| Module | Outcomes and lessons | Status |
| --- | --- | --- |
| **[M1 · Jetson setup](docs/M01-Platform-and-Dev-Environment/1.1_Hardware_Platform_Overview/README_en_US.md)** | Set up JetPack and run a ROS 2 node. [1.1 Hardware](docs/M01-Platform-and-Dev-Environment/1.1_Hardware_Platform_Overview/README_en_US.md) · [1.2 Flashing](docs/M01-Platform-and-Dev-Environment/1.2_System_Flashing_and_Basic_Configuration/README_en_US.md) · [1.3 Tools](docs/M01-Platform-and-Dev-Environment/1.3_Installation_of_Common_Tools/README_en_US.md) · [1.4 ROS 2 nodes](docs/M01-Platform-and-Dev-Environment/1.4_Getting_Started_with_ROS2_Humble/README_en_US.md) | Ready |
| **[M2 · Camera systems](docs/M02-Fundamentals-of-Vision-Systems/README.md)** | Synchronize cameras and stitch a bird’s-eye view. [2.1 GMSL2](docs/M02-Fundamentals-of-Vision-Systems/2.1_GMSL2_Automotive-Grade_Multi-Camera_Integration/README_en_US.md) · [2.2 Depth](docs/M02-Fundamentals-of-Vision-Systems/2.2_Depth_Cameras_and_3D_Visual_Perception/README_en_US.md) · [2.3 Calibration](docs/M02-Fundamentals-of-Vision-Systems/2.3_Camera_Calibration/README_en_US.md) · [2.4 BEV stitching](docs/M02-Fundamentals-of-Vision-Systems/2.4_Multi-Camera_BEV_Stitching/README_en_US.md) | Ready |
| **[M3 · Sensor fusion](docs/M03-LiDAR-and-Multi-Sensor-Fusion/README.md)** | Combine LiDAR, IMU and wheel data. [3.1 Point clouds](docs/M03-LiDAR-and-Multi-Sensor-Fusion/3.1_LiDAR_Integration_and_Point_Cloud_Preprocessing/README_en_US.md) · [3.2 IMU and CAN-FD](docs/M03-LiDAR-and-Multi-Sensor-Fusion/3.2_IMU_GNSS_and_CAN-FD_Integration/README_en_US.md) · [3.3 Alignment](docs/M03-LiDAR-and-Multi-Sensor-Fusion/3.3_Multi-Sensor_Time_Synchronization_and_Spatial_Alignment/README_en_US.md) · [3.4 EKF](docs/M03-LiDAR-and-Multi-Sensor-Fusion/3.4_EKF_and_State_Estimation/README_en_US.md) | Ready |
| **[M4 · AI vision](docs/M04-AI-Vision-And-Edge-Acceleration/README.md)** | Deploy detection, tracking and segmentation models. [4.1 YOLO and TensorRT](docs/M04-AI-Vision-And-Edge-Acceleration/4.1_YOLO_Object_Detection_and_TensorRT_Deployment/README_en_US.md) · [4.2 Tracking](docs/M04-AI-Vision-And-Edge-Acceleration/4.2_Multi-Object_Tracking/README_en_US.md) · [4.3 Pixel masks](docs/M04-AI-Vision-And-Edge-Acceleration/4.3_Semantic_Segmentation_and_Drivable_Area_Analysis/README_en_US.md) · [4.4 Isaac ROS pose](docs/M04-AI-Vision-And-Edge-Acceleration/4.4_Isaac_ROS_FoundationPose_and_Acceleration/README_en_US.md) · [4.5 Native 6D pose](docs/M04-AI-Vision-And-Edge-Acceleration/4.5_Native_FoundationPose_6D_Pose/README_en_US.md) | Ready |
| **[M5 · 3D mapping and SLAM](docs/M05-3D-Reconstruction-and-SLAM/README.md)** | Correct drift with loop closure and build a 3D map. [5.1 Odometry](docs/M05-3D-Reconstruction-and-SLAM/5.1_Motion_Estimation_VO_VIO_LIO/README_en_US.md) · [5.2 Loop closure](docs/M05-3D-Reconstruction-and-SLAM/5.2_Complete_SLAM_Loop_Closure_and_Optimization/README_en_US.md) · [5.3 3D geometry](docs/M05-3D-Reconstruction-and-SLAM/5.3_3D_Geometric_Mapping_Point_Cloud_to_Dense_Reconstruction/README_en_US.md) · [5.4 Semantic maps](docs/M05-3D-Reconstruction-and-SLAM/5.4_Semantic_Mapping_From_Geometry_to_Scene_Understanding/README_en_US.md) · [5.5 Map reuse](docs/M05-3D-Reconstruction-and-SLAM/5.5_Map_Management_Relocalization_and_Navigation_Interface/README_en_US.md) | Ready |
| **[M6 · Navigation](docs/M06-Localization-Navigation-and-Path-Planning/README.md)** | Map, localize and avoid obstacles with Nav2. [6.1 Nav2 setup](docs/M06-Localization-Navigation-and-Path-Planning/6.1_Nav2_Setup_and_Configuration/README_en_US.md) · [6.2 Path planning](docs/M06-Localization-Navigation-and-Path-Planning/6.2_Global_and_Local_Path_Planning/README_en_US.md) · [6.3 Dynamic obstacles](docs/M06-Localization-Navigation-and-Path-Planning/6.3_Dynamic_Obstacle_Avoidance_and_Pedestrian_Prediction/README_en_US.md) · [6.4 Multi-robot teams](docs/M06-Localization-Navigation-and-Path-Planning/6.4_Multi-Robot_Collaboration_and_Formation_Navigation/README_en_US.md) | Ready |
| **[M7 · Vision-language navigation](docs/M07-Vision-Language-Navigation/README.md)** | Run a LightNav control loop in MuJoCo. [7.1 VLN basics](docs/M07-Vision-Language-Navigation/7.1_VLN_Fundamentals/README_en_US.md) · [7.2 LightNav](docs/M07-Vision-Language-Navigation/7.2_Semantic_Grounding_and_Learned_VLN/README_en_US.md) · [7.3 Closed-loop control](docs/M07-Vision-Language-Navigation/7.3_From_Navigation_Prediction_to_Closed_Loop_Control/README_en_US.md) | Ready |
| **[M8 · Active vision](docs/M08-PTZ-and-Active-Vision/README.md)** | Use image error to steer the gimbal. [8.1 Gimbal tracking](docs/M08-PTZ-and-Active-Vision/8.1_Gimbal_Motor_Control_and_Active_Target_Tracking/README_en_US.md) · 8.2 Gimbal and base control (in progress) | 8.1 ready |
| **[M9 · Robot arms](docs/M09-Robot-Arms/README.md)** | Locate a grasp point from depth and check gripper reach. [9.1 SO-101 pick and place](docs/M09-Robot-Arms/9.1_SO101_Pick_and_Place/README_en_US.md) | 9.1 ready |
| **[M10 · Capstone projects](docs/M10-Integrated-Projects/README.md)** | [10.1 Mobile manipulation](docs/M10-Integrated-Projects/10.1_Mobile_Manipulation/README_en_US.md) · [10.2 Vision-guided reverse parking](docs/M10-Integrated-Projects/10.2_Vision_Based_Parking/README_en_US.md) | Ready |

## Core Hardware

Choose equipment by lab. M6 runs in simulation, lesson 8.1 works without a mobile base, and chassis assembly works without arms.

| Part | Course setup |
| --- | --- |
| Compute | reComputer Robotics J5012 with Jetson AGX Orin, JetPack 6.2 and ROS 2 Humble |
| Vision | Start with one camera. Choose CSI, GMSL2 or RGB-D for the selected lab. |
| Localization | LiDAR, IMU and wheel odometry, with GNSS for outdoor work. |
| Actuation | DM-H65 differential drive and a pan-tilt unit. The two SO-101 arms are optional. |
| Interfaces | CAN-FD, UART or Ethernet for sensors. The chassis driver uses Classic CAN. |
| Power | Chassis battery and suitable power supplies for each device. Check each input rating. |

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

#### Chassis layout

![Chassis CAD with front and side views on the left and top view on the right.](assets/showcase/hardware/chassis-cad.jpg)

The chassis uses 20-series aluminum profiles and corner brackets. A DM-H65 hub motor drives each side. The robot turns by varying the wheel speeds. Four casters support the frame, and a 48 V battery powers the base.

### Robot updates

| Dual-arm simulation model | Side view |
| :---: | :---: |
| ![VLN model with cameras, LiDAR and two SO-101 arms](assets/showcase/hardware/vln-assembly.png) | ![Side view of the upper deck and folded arms](assets/showcase/hardware/vln-side.png) |

**Hardware.** The base moves within reach of the target, then one of the two SO-101 arms places it in the tray. For reversing, the robot uses a stitched view from four fisheye cameras to line up with the bay. [Explore both projects](docs/M10-Integrated-Projects/README.md).

### DM-H65 Chassis Python SDK

The Python SDK uses SocketCAN for differential drive. It includes CLI diagnostics, a WebUI and a ROS 2 velocity bridge. Match the example’s CAN interface to your wiring. WebUI and ROS 2 velocity control are mutually exclusive.

[Installation](hardware/robot_drivers/README_EN.md) · [Read-only example](hardware/robot_drivers/examples/read_status.py) · [Python API](hardware/robot_drivers/docs/PYTHON_API.md) · [ROS 2 bridge](hardware/robot_drivers/docs/ROS2.md)

## Repository Layout

- `docs/`  —  Lessons and lab notes for M01–M10
- [`projects/`](projects/)  —  Source code and offline examples for grasping and parking
- `hardware/bom/`  —  Parts and prices
- `hardware/cad/`  —  Mechanical design and Onshape assembly
- `hardware/robot_drivers/`  —  Chassis SDK, WebUI and examples
- `assets/`  —  Illustrations, animations and roadmap
- `README.md` · `README_CN.md`  —  Course home in both languages
- `LABS.md` · `LABS_CN.md`  —  Index of 18 experiments
- `CONTRIBUTING.md` · `LICENSE`  —  Contribution and licensing notes

## Intended Audience and Prerequisites

The course is for students, instructors, robotics teams and vision engineers building mobile, inspection or service robots. Familiarity with Linux, Python, Git and basic linear algebra helps. The course introduces Jetson, Docker and ROS 2.

## Safety Notes

> Before powering hardware, check power, wiring and the emergency stop. Clear the full range of wheel and arm motion. Test new policies in simulation first, then at low speed under supervision. Keep unverified policies away from crowds.

## Contributing

If a lab fails, include the lesson number, hardware, software versions, steps and logs. Keep both language versions in sync when editing a lesson. Read the [contribution guide](CONTRIBUTING.md) before submitting changes.

## Community

Share a map, a run log or a hardware build with other learners. [Discord](https://discord.gg/9PQnDAHmkK) · [Facebook](https://www.facebook.com/groups/rebotarm)

## Open-Source License

**License terms are pending.** Before redistributing code, text, data or hardware files, check the [repository licensing notes](LICENSE) and applicable subdirectory licenses, along with the [media credits](assets/showcase/credits/NOTES.txt).

## Acknowledgements

Thanks to the ROS 2, Nav2, Gazebo, NVIDIA Jetson, Isaac ROS, OpenCV, PyTorch, Open3D, ORB-SLAM3, FAST-LIO, MuJoCo and LightNav communities, and to everyone who recorded runs, tested labs and improved the bilingual guides.

[Back to top ↑](#mobile-robot-full-stack-development-in-practice) · [Robot Showcase](#robot-showcase) · [Course Modules](#course-modules) · [Labs](LABS.md)
