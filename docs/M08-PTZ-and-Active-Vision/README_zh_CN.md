# M8 执行层：云台与主动视觉

[English](README.md) | [中文](README_zh_CN.md)

> 不再只接收画面，而是决定看向哪里。

前三章的感知与决策都在回答“环境是什么、该去哪儿”。到执行层，机器人需要真正动起来去获得信息。本章以双轴云台为主线：先理解主动视觉与被动视觉的差别，再建立“图像误差—电机角度”的闭环，最后在 Jetson 上用摄像头与舵机云台实现对一个移动目标的持续跟踪。

![双轴电动云台](8.1_Gimbal_Motor_Control_and_Active_Target_Tracking/assets/images/01-gimbal-hardware.png)

*搭载摄像头模组的双轴电动云台，通过水平与俯仰两个旋转轴主动改变观测方向。*

## 本章怎么学

| 章节 | 核心问题 | 产出 |
| --- | --- | --- |
| [8.1 云台电机控制与主动目标跟踪](8.1_Gimbal_Motor_Control_and_Active_Target_Tracking/README_zh_CN.md) | 怎样把检测框的偏差变成云台的角度指令？ | 一次香蕉跟踪运行记录 |
| 8.2 云台-底盘协同控制与视觉伺服（编写中） | 怎样让底盘跟着目标移动，而不只是转头？ | 目标跟随实验 |

8.1 可以独立完成：只需要一台带 USB 相机的 Jetson、一个带位置反馈的舵机云台和一个可被检测的目标。8.2 会在此基础上引入移动底盘，把能力从目标跟踪升级为目标跟随。

## 目录结构

```text
M08-PTZ-and-Active-Vision/
├── README.md / README_zh_CN.md
└── 8.1_Gimbal_Motor_Control_and_Active_Target_Tracking/
    ├── README_en_US.md / README_zh_CN.md    # 正文与实验步骤
    └── assets/images/                      # 配图
```

中英文版本均已提供；模块级校验清单会在配套代码入库后补齐。

## 前置知识与硬件

阅读 8.1 之前，建议已经了解相机成像与检测框的概念（可参考 M2、M4 的相关章节）；本章不依赖 M6 的建图与导航内容。实验部分需要 Linux 终端与 Python 基础。

| 类别 | 8.1 使用的设备 |
| --- | --- |
| 主控 | reComputer Robotics J5012 |
| 视觉 | Orbbec Gemini 335Lg USB 深度相机 |
| 执行 | WHEELTEC C06 双轴舵机云台 + 12 V 外部电源 |
| 目标 | 一个香蕉（便于检测且形状稳定） |

同类型设备可以替换，但需要相应调整设备节点与云台控制程序。

## 当前进度

**8.1 正文：** 中英文均已完成，包含主动视觉概念、云台结构、图像误差计算、PID 原理、工程问题与完整实验步骤。

**8.2 云台-底盘协同：** 编写中。将引入移动底盘，讨论视觉伺服、目标距离保持与云台限位后的协同处理。

**配套代码：** 尚未随仓库提供。实验命令中的 `~/active-gimbal-lab` 指实验机上的工程目录，包含 `gimbal_move.py` 与 `active_gimbal_tracking.py` 两个入口脚本；代码整理入库后会在此补充入口说明。

## 参考

- [8.1 云台电机控制与主动目标跟踪](8.1_Gimbal_Motor_Control_and_Active_Target_Tracking/README_zh_CN.md)
- [课程总览](../../README_CN.md)
