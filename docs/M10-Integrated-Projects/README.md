# M10 · Capstone projects

**English** | [中文](README_zh_CN.md) · [Back to the curriculum](../../README.md#course-modules)

The camera can see a toy banana beyond the fence long before the gripper can reach it. In the parking bay, the opposite happens. The closer the robot gets, the more of the tape disappears under the chassis.

In the first project you decide how far the base should move before an arm takes over. In the second you decide when there is too little visual evidence to keep reversing.

| [10.1 Mobile manipulation](10.1_Mobile_Manipulation/README_en_US.md) | [10.2 Vision-guided reverse parking](10.2_Vision_Based_Parking/README_en_US.md) |
| :---: | :---: |
| ![The base approaches the fence before the arm reaches out](10.1_Mobile_Manipulation/assets/images/approach.gif) | ![Supervised reversing and a BEV replay from a separate run](../../assets/showcase/08-visual-parking.gif) |
| [Grasping code and example](../../projects/mobile_manipulation/) | [Parking code and example](../../projects/visual_parking/) |

## How to study this module

Choose either project. Start with 10.1 after [9.1 Pick and place](../M09-Robot-Arms/9.1_SO101_Pick_and_Place/README_en_US.md), or 10.2 if you have stitched a four-camera surround view. Both offline exercises run on a computer with Python 3.10.

| Lab | On your computer | On the robot |
| --- | --- | --- |
| 10.1 | Change a target position and see when an arm can reach it | J501, differential drive, Gemini 2 and two SO-101 arms |
| 10.2 | Preview a path from bay corners and investigate a stop | J501, differential drive with wheel feedback and four calibrated fisheye cameras |

Both projects use the existing chassis service. Parking also requires a BEV service. Complete the offline exercise before connecting hardware. Run one project at a time with an operator present.
